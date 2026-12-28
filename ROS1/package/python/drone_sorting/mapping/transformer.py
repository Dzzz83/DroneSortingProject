"""Copy of the offline teacher ("history_v1"): a small transformer over the drone's own senses, 1.2-2.0 m/s.

Five times a second it picks one of eight actions, five turns under way and three while waiting, from the present
occupancy window and the last 12.8 s. Movement approval, STOP and clearance rules are unchanged. Training is in
Training/ppo_avoidance/train_student.py, which records and flies through this same planner.
"""
import math
from collections import deque
from importlib import import_module
from types import SimpleNamespace
from typing import Any

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.mapping.occupancy_projection import project_loaded_grid
from drone_sorting.mapping.ppo_move_wait import MoveWaitPlanner
from drone_sorting.mapping.ppo_planner import PpoPlanner
from drone_sorting.mapping.ppo_policy import MAX_TURN_RATE, free_travel, wrap
from drone_sorting.mapping.ppo_traffic import TRAVEL_RANGE, Movers, predictions, without_movers

ACTIONS = [(t, True) for t in (-1., -.5, 0., .5, 1.)] + [(t, False) for t in (-1., 0., 1.)]  # (turn, move)
HOLD = 2              # decisions per action: 5 actions a second
CONTEXT = 64          # steps the transformer sees: 12.8 s
SIDE, GROUPS = 48, 2  # the sensed window's width in cells; velocities kept per picture
VECTOR = 66
SPEEDS = (1.2, 2.)
STUCK = 60.           # seconds in one place before the trip is given up
HOVER = 1.            # seconds in one place before a choice that would keep it there is passed over


def picture(evidence, altitude, envelope):
    """The window at flying height, packed: occupied, too tight for the box, and the two largest moving groups."""
    channels = project_loaded_grid(evidence, altitude, envelope)
    masks, velocities = np.zeros((2 + GROUPS, SIDE, SIDE), bool), np.zeros((GROUPS, 2), np.float32)
    masks[0], masks[1] = channels[0] > 0, channels[1] > 0
    moving = (channels[0] > 0) & ((channels[2] != 0) | (channels[3] != 0))
    if moving.any():
        found, index, count = np.unique(channels[2:4, moving].T, axis=0, return_inverse=True, return_counts=True)
        for k, group in enumerate(np.argsort(-count, kind="stable")[:GROUPS]):
            masks[2 + k][moving] = index.ravel() == group
            velocities[k] = found[group]
    return np.packbits(masks.reshape(2 + GROUPS, -1), axis=1), velocities


def unpack(masks, velocities):
    """The network's picture: occupied, too tight, and velocity X and Y in units of 2.5 m/s."""
    bits = np.unpackbits(masks, axis=-1).reshape(*masks.shape[:-1], SIDE, SIDE).astype(np.float32)
    speed = np.einsum("...gyx,...gc->...cyx", bits[..., 2:, :, :], velocities) / 2.5
    return np.concatenate((bits[..., :2, :, :], speed), axis=-3)


class Policy:
    """Two exported networks: one turns a step into a token, the other turns the tokens so far into action scores."""

    def __init__(self, path):
        try:
            onnxruntime = import_module("onnxruntime")  # Optional outside learned planners.
        except (ImportError, OSError) as error:
            raise ValueError('Transformer needs onnxruntime: pip3 install onnxruntime==1.9.0 "protobuf<4"') from error
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        try:  # native errors are not ValueErrors; the controller needs one to report a hold
            self.step, self.head = (onnxruntime.InferenceSession(f"{path}_{part}.onnx", options,
                                                                 providers=["CPUExecutionProvider"])
                                    for part in ("step", "head"))
        except Exception as error:
            raise ValueError(f"Cannot load transformer model {path}: {error}") from error
        self.context, self.width = self.head.get_inputs()[0].shape[1:]
        self.tokens = deque(maxlen=self.context)

    def __call__(self, view):
        try:
            scores = self.scores(view)
        except Exception as error:
            raise ValueError(f"Transformer inference failed: {error}") from error
        if scores.shape != (len(ACTIONS),) or not np.isfinite(scores).all():
            raise ValueError("Invalid transformer action scores")
        return scores

    def scores(self, view):
        image = unpack(view["masks"], view["velocities"])
        self.tokens.append(self.step.run(None, {"image": image[None], "vector": view["vector"][None]})[0][0])
        tokens = np.zeros((1, self.context, self.width), np.float32)
        tokens[0, -len(self.tokens):] = self.tokens
        seen = np.zeros((1, self.context), np.float32)
        seen[0, -len(self.tokens):] = 1.
        return self.head.run(None, {"tokens": tokens, "seen": seen})[0][0]


class TransformerPlanner(MoveWaitPlanner):
    """Flies the policy's choice as short steering pieces and stopped waits."""

    evidence_age = 0.  # seconds, set by the worker before each call
    policy: Any  # scores every action, unlike PpoPlanner's single turn

    def __init__(self, local_map, envelope, settings, policy=None):
        if not SPEEDS[0] - 1e-6 <= settings["speed"] <= SPEEDS[1] + 1e-6:
            raise ValueError("Transformer was trained for %.1f-%.1f m/s" % SPEEDS)
        if not math.isclose(settings["decision_s"], .1):
            raise ValueError("Transformer requires 10 Hz decisions")
        self.recovery_enabled = False
        self.next_hover_sample = 0.
        self.trip = None
        self.turn_review = None
        self.reversed_at_spot = False
        PpoPlanner.__init__(self, local_map, envelope, settings, policy)

    @staticmethod
    def load_policy(path, inspect_distribution=False) -> Any:
        return Policy(path)

    def reset(self):
        """The worker calls this after every wait and stop. The memory must survive those, so only a new trip clears it."""
        if getattr(self, "decisions", None) is None:
            super().reset()

    def view(self, clearance, start, physical, destination):
        """Everything the network sees, at the tip of the queue."""
        current = self.map.current
        travel = free_travel(clearance, start, self.heading, TRAVEL_RANGE)
        movers = Movers(current, self.envelope, self.map.settings.resolution)
        static = travel
        if movers.groups:
            static = free_travel(without_movers(clearance, current, self.map.settings, self.envelope),
                                 start, self.heading, TRAVEL_RANGE)
        queued = self.queue_seconds
        if queued is None:
            queued = math.dist(start, physical) / self.speed
        lag = max(0., self.evidence_age) + queued
        ahead = predictions(movers, static, start, self.heading, self.speed, lag)
        dx, dy = destination[0] - start[0], destination[1] - start[1]
        distance, bearing = math.hypot(dx, dy), wrap(self.heading - math.atan2(dy, dx))
        self.memory.record(physical, math.dist(physical[:2], destination[:2]))
        centre = [(v - (low + SIDE / 2) * .25) / .25 for v, low in zip(start, current.lower)]
        vector = np.concatenate((
            travel / TRAVEL_RANGE, ahead, self.memory.features(start, self.heading, distance),
            (math.sin(bearing), math.cos(bearing), min(distance / 10., 1.), dx / 25., dy / 100.,
             math.cos(self.heading), math.sin(self.heading), (max(SPEEDS[0], self.speed) - 1.6) / .4, *centre[:2]))).astype(np.float32)
        masks, velocities = picture(current, start[2], self.envelope)
        return dict(vector=vector, masks=masks, velocities=velocities)

    def choose(self, view, start, physical, destination, now):
        scores = self.policy(view)
        if self.spot is None or math.dist(physical, self.spot) > .15:
            self.spot, self.spot_time, self.spin = physical, now, 0.
            self.reversed_at_spot = False
            self.next_hover_sample = now + HOVER
        action = int(scores.argmax())
        if now - self.spot_time >= HOVER:
            mask = self.futile(start)
            preferred = action
            filtered = int(np.where(mask, -np.inf, scores).argmax())
            action = filtered
            turn, moving = ACTIONS[preferred]
            reverse = not moving and turn * self.spin < 0 and ACTIONS[filtered] == (0., False)
            if reverse:
                action = self.recover_turn(start, scores, mask, turn, preferred, filtered)

            # Record the start of a sustained hover and occasional samples even
            # when the network itself chose Wait. Do not log every policy tick.
            if action != filtered or now >= self.next_hover_sample:
                self.turn_review = dict(scores=scores.tolist(), mask=mask.tolist(),
                                        preferred=preferred, filtered=filtered, selected=action,
                                        spin=self.spin, reversed_at_spot=self.reversed_at_spot,
                                        speed=self.speed, heading=self.heading,
                                        grid_sequence=getattr(self.map, 'sequence', None))
                self.next_hover_sample = now + 5.
            if reverse and action == preferred:
                self.reversed_at_spot = True
                self.spin = turn
        # Moving actions allow half steering, but stationary turns use only the sign.
        steering = ACTIONS[action][0]
        if not self.spin and steering:
            self.spin = math.copysign(1., steering)
        return action

    def recover_turn(self, start, scores, mask, turn, preferred, wait):
        """Resolve a wait created by the spin filter, never a policy-requested wait."""
        if not self.reversed_at_spot and not mask[ACTIONS.index((turn, True))]:
            return preferred

        # A blocked reversal rules out only that direction. Other steering
        # steps may be clear, or an exit may take several turns to face.
        moves = [i for i, (_, moving) in enumerate(ACTIONS) if moving and not mask[i]]
        if moves:
            return max(moves, key=lambda i: scores[i])
        increment = -self.spin * MAX_TURN_RATE * self.period * HOLD
        for step in range(1, round(2 * math.pi / abs(increment))):
            end = self.ahead(start, self.heading + step * increment)
            if self.clearance.sweep_free(start, end):
                return ACTIONS.index((self.spin, False))
        return wait

    def futile(self, start):
        """Choices that cannot end a hover: moves into something, and turning back the way it just turned.

        Without this the policy can hover until the trip is given up, turning left and right by turns or asking for the
        same blocked move. Waiting without turning stays allowed, as does any clear move."""
        def blocked(turn):
            headings = (self.heading - turn * MAX_TURN_RATE * self.period * k for k in range(1, HOLD + 1))
            return any(not self.clearance.sweep_free(start, self.ahead(start, h)) for h in headings)
        return np.array([blocked(turn) if move else turn * self.spin < 0 for turn, move in ACTIONS])

    def ahead(self, start, heading):
        return (start[0] + self.segment * math.cos(heading), start[1] + self.segment * math.sin(heading), start[2])

    def plan(self, start, destination, now, evidence, *, physical=None):
        self.turn_review = None
        physical = start if physical is None else physical
        if self.trip != destination:
            super().reset()
            if self.policy is not None:
                self.policy.tokens.clear()
            self.trip = destination
            self.heading = math.atan2(destination[1] - start[1], destination[0] - start[0])
            self.last_decision, self.action, self.spot = None, 0, None  # chosen anew at the first decision
        current = self.map.current
        if current is None or current.velocity_indices is None:
            return PlanResult("HOLD", "candidate_sensing_unavailable")
        clearance = ObservedClearance(SimpleNamespace(settings=self.map.settings, bounds=current.bounds),
                                      self.envelope, current)
        self.clearance = clearance
        near = math.dist(start[:2], destination[:2]) <= self.goal_radius
        if near and clearance.sweep_free(start, (destination[0], destination[1], start[2])):
            self.intentional_wait, self.last_move = False, 1
            return PlanResult("READY", "transformer_final_approach", (start, (destination[0], destination[1], start[2])))
        # Intentional Wait remains a policy decision on each new observation.
        # Only time spent attempting travel counts against the stall budget.
        if self.intentional_wait and self.last_call is not None and self.anchor_time is not None:
            self.anchor_time += max(0., now - self.last_call)
        self.last_call = now
        if self.anchor is None or math.dist(physical, self.anchor) > .5:
            self.anchor, self.anchor_time = physical, now
        if now - self.anchor_time > STUCK:
            return PlanResult("FAILED", "transformer_no_progress")
        if self.decision_due(now):
            if self.decisions % HOLD == 0:
                self.action = self.choose(self.view(clearance, start, physical, destination),
                                          start, physical, destination, now)
            turn, move = ACTIONS[self.action]
            self.heading = wrap(self.heading - turn * MAX_TURN_RATE * self.period)
            self.last_turn, self.last_move = turn, int(move)
            self.intentional_wait = not move
            self.last_decision = now
            self.decisions += 1
        if self.intentional_wait:
            return PlanResult("HOLD", "transformer_wait")
        return PlanResult("READY", "transformer_step", (start, self.ahead(start, self.heading)))
