"""Reactive PPO navigation with worker-owned trip and simulation-time state.

The policy only chooses a heading. Every proposed steering piece still needs
fresh loaded sweep approval by the sole movement owner. Observation encoding and
ONNX Runtime handling live in ppo_policy.
"""
import math
from types import SimpleNamespace

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.mapping.ppo_policy import (
    DIRECTIONS, MAX_TURN_RATE, VALIDATED_ENVELOPE,
    build_visual_payload, wrap,
)


class TrailMemory:
    """Where this trip has been, its closest approach, and the flight since then."""

    SPACING, PROBE_DISTANCE, PROBE_RADIUS, FADE_DISTANCE = .5, 3., 1.5, 100.

    def __init__(self):
        self.points, self.flown_at = [], []
        self.last = None
        self.best = math.inf
        self.flown = self.flown_at_best = 0.

    def record(self, position, goal_distance):
        """Call once per decision with the current position."""
        position = position[:2]
        if self.last is None:
            self.last, self.best = position, goal_distance
        self.flown += math.dist(position, self.last)
        self.last = position
        if not self.points or math.dist(position, self.points[-1]) >= self.SPACING:
            self.points.append(position)
            self.flown_at.append(self.flown)
        if goal_distance <= self.best - .5:
            self.best, self.flown_at_best = goal_distance, self.flown

    def features(self, position, heading, goal_distance):
        """Per direction (heading first, clockwise): 1 = just been there, 0 = never. Then
        how much farther the goal is than at best, and the metres flown since then."""
        angles = heading - np.arange(DIRECTIONS) * 2 * math.pi / DIRECTIONS
        probes = np.asarray(position[:2]) + self.PROBE_DISTANCE * np.stack((np.cos(angles), np.sin(angles)), axis=1)
        fresh = 1. - (self.flown - np.asarray(self.flown_at)) / self.FADE_DISTANCE
        gaps = np.linalg.norm(np.asarray(self.points)[None] - probes[:, None], axis=2)
        visited = np.where(gaps <= self.PROBE_RADIUS, np.maximum(fresh, 0.), 0.).max(axis=1)
        return np.append(visited, (min(max((goal_distance - self.best) / 20., 0.), 1.),
                                   min((self.flown - self.flown_at_best) / 50., 1.))).astype(np.float32)


class PpoPlanner:
    """Turns the policy's turn-rate output into short straight steering pieces."""

    def __init__(self, local_map, envelope, settings, policy=None):
        for name, limit in VALIDATED_ENVELOPE.items():
            # Keep the measured live limit separate from the smaller training box.
            if getattr(envelope, name) > limit + .02:
                raise ValueError('PPO was validated for %s <= %.2f m, live geometry needs %.2f m'
                                 % (name, limit, getattr(envelope, name)))
        self.map = local_map
        self.envelope = envelope
        self.queue_seconds = None
        self.speed = settings['speed']
        self.period = settings['decision_s']
        self.segment = settings['segment_m']
        self.goal_radius = settings['goal_radius_m']
        self.stall_limit = settings['stall_s']
        self.visual = bool(settings.get('visual', False))
        self.policy = policy if policy is not None else self.load_policy(
            settings['model'], inspect_distribution=self.visual)
        self.reset()

    @staticmethod
    def load_policy(path, inspect_distribution=False):
        raise NotImplementedError("Select a concrete PPO policy")

    def cancel(self):
        """The controller discarded a proposal after a stop."""
        self.reset()

    def reset(self):
        self.decisions = 0
        self.last_inputs = None
        self.policy_review = None
        self.last_visual = None
        self.destination = None
        self.heading = None
        self.last_turn = 0.
        self.last_decision = None
        self.memory = TrailMemory()
        self.anchor = None
        self.anchor_time = None
        self.last_call = None

    def stalled(self, position, now):
        """True after stall_s of planning without leaving a 0.5 m circle."""
        paused = self.last_call is None or now - self.last_call > 1.  # held elsewhere, not stuck
        self.last_call = now
        if paused or self.anchor is None or math.dist(position, self.anchor) > .5:
            self.anchor, self.anchor_time = position, now
        return now - self.anchor_time > self.stall_limit

    def decision_due(self, now):
        """Refilling a short route without inference must not postpone the next turn."""
        return self.last_decision is None or now - self.last_decision >= self.period - 1e-6

    def plan(self, start, destination, now, evidence, *, physical=None):
        """Steer from the queue tip, but count only measured travel in Unity time."""
        if physical is None:
            physical = start
        current = self.map.current
        if current is None:
            return PlanResult('HOLD', 'occupancy_unavailable')
        view = SimpleNamespace(settings=self.map.settings, bounds=current.bounds)
        clearance = ObservedClearance(view, self.envelope, current)
        if not clearance.volume_free(start):
            return PlanResult('HOLD', 'start_envelope_not_observed_free')
        if self.destination != destination:
            self.reset()
            self.destination = destination
        if self.stalled(physical, now):
            return PlanResult('FAILED', 'ppo_no_progress')
        dx, dy = destination[0] - start[0], destination[1] - start[1]
        distance = math.hypot(dx, dy)
        if distance <= self.goal_radius:
            # Training ends inside this radius; the last metre is a straight approach.
            end = (destination[0], destination[1], start[2])
            if clearance.sweep_free(start, end):
                self.last_visual = None
                return PlanResult('READY', 'ppo_final_approach', (start, end))
        if self.heading is None:
            self.heading = math.atan2(dy, dx)
        if self.decision_due(now):
            pre_heading = self.heading
            steering_target = self.steering_target(start, destination)
            sx, sy = steering_target[0] - start[0], steering_target[1] - start[1]
            bearing = wrap(math.atan2(sy, sx) - pre_heading)
            self.memory.record(physical, math.dist(physical[:2], destination[:2]))
            trail = self.memory.features(start, pre_heading, distance)
            vector = self.inputs(clearance, current, start, physical, bearing, math.hypot(sx, sy), trail)
            turn, distribution = self._evaluate_policy(vector)
            # Replace the record at inference only. Worker completion snapshots
            # retain the exact input, even after the next decision is evaluated.
            self.policy_review = dict(
                simulation_time=now, input=vector.tolist(),
                pre_heading_rad=pre_heading, action=float(turn),
                anchor=list(start), physical=list(physical), goal=list(destination),
                steering_target=list(steering_target),
                grid_sequence=self.map.sequence, occupancy_stamp=current.stamp,
                speed=self.speed, queue_seconds=self.queue_seconds,
            )
            # Unity turns clockwise for positive actions; ROS heading is counter-clockwise.
            self.heading = wrap(pre_heading - turn * MAX_TURN_RATE * self.period)
            self.last_turn = turn
            self.last_decision = now
            self.decisions += 1
            if self.visual:
                mu, log_sigma = distribution if distribution is not None else (turn * 3., -20.)
                self.last_visual = build_visual_payload(pre_heading, turn, self.period, mu, log_sigma)
        end = (start[0] + self.segment * math.cos(self.heading),
               start[1] + self.segment * math.sin(self.heading), start[2])
        return PlanResult('READY', 'ppo_step', (start, end))

    def steering_target(self, start, destination):
        return destination

    def _evaluate_policy(self, vector):
        if self.visual and hasattr(self.policy, 'predict_distribution'):
            turn, mu, log_sigma = self.policy.predict_distribution(vector)
            return turn, (mu, log_sigma)
        return self.policy(vector), None

    def inputs(self, clearance, current, start, physical, bearing, distance, trail):
        raise NotImplementedError("Select a concrete PPO observation encoder")
