"""Reactive steering from a PPO policy trained in Unity (Unity/Assets/PPO).

The policy sees what the Unity training agent saw: how far the loaded safety box
can travel in 16 directions before this controller would refuse the move, plus the
goal bearing and distance, the commanded speed, its previous turn and a memory of
where this trip has already been. Travel is
read from the fresh /drone/occupancy snapshot with the same full-envelope rule
that approves motion. The policy only chooses a heading; every issued piece is
still approved by the controller's fresh sweep.

Frames: training measured angles clockwise about Unity +Y. ROS measures them
counter-clockwise about +Z, so directions, bearing and turn change sign here.
"""
from importlib import import_module
import math
from types import SimpleNamespace

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult

# Must match SafetyBox.cs, TrailMemory.cs and DroneAvoidanceAgent.cs (round 6).
DIRECTIONS = 16
TRAVEL_RANGE = 2.0
TRAVEL_STEP = .125
# The live loaded box. The shipped round 6 policy trained with a smaller one (1.55 x 1.40 m, .47 m
# above) and was then checked offline and live with this box; new training uses this box.
VALIDATED_ENVELOPE = dict(half_x=1.58, half_y=1.58, below=1.50, above=.772)
MAX_TURN_RATE = math.radians(120.)
TRAINED_SPEEDS = (.3, .6)
GOAL_SCALE = 20.
BASE_INPUTS = DIRECTIONS + 5          # round 5 models stop here
INPUTS = BASE_INPUTS + DIRECTIONS + 2  # plus TrailMemory


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def volumes_free(clearance, points):
    """ObservedClearance.volume_free for an (N, 3) array of positions at once."""
    e, r = clearance.envelope, clearance.resolution
    epsilon = r * 1e-8
    below = np.array((e.half_x, e.half_y, e.below))
    above = np.array((e.half_x, e.half_y, e.above))
    low = np.floor((points - below + epsilon) / r).astype(int) - clearance.lower
    high = np.floor((points + above - epsilon) / r).astype(int) - clearance.lower + 1
    shape = np.array(clearance.prefix.shape) - 1
    inside = np.all((low >= 0) & (high <= shape), axis=1)
    free = np.zeros(len(points), dtype=bool)
    (x, y, z), (X, Y, Z) = low[inside].T, high[inside].T
    p = clearance.prefix
    count = (p[X, Y, Z] - p[x, Y, Z] - p[X, y, Z] - p[X, Y, z]
             + p[x, y, Z] + p[x, Y, z] + p[X, y, z] - p[x, y, z])
    free[inside] = count == (X - x) * (Y - y) * (Z - z)
    return free


def free_travel(clearance, position, heading):
    """Metres the envelope can move in each direction: heading first, then clockwise
    seen from above, in TRAVEL_STEP increments up to TRAVEL_RANGE."""
    angles = heading - np.arange(DIRECTIONS) * 2 * math.pi / DIRECTIONS
    steps = np.arange(1, round(TRAVEL_RANGE / TRAVEL_STEP) + 1) * TRAVEL_STEP
    offsets = np.stack((np.outer(np.cos(angles), steps), np.outer(np.sin(angles), steps),
                        np.zeros((DIRECTIONS, len(steps)))), axis=2)
    free = volumes_free(clearance, (np.asarray(position) + offsets).reshape(-1, 3))
    reached = np.cumprod(free.reshape(DIRECTIONS, -1), axis=1).sum(axis=1)
    return reached * TRAVEL_STEP


def observation(travel, bearing_ros, goal_distance, speed, last_turn):
    """Build the vector exactly as DroneAvoidanceAgent.CollectObservations."""
    bearing_unity = -bearing_ros
    low, high = TRAINED_SPEEDS
    return np.asarray([
        *(travel / TRAVEL_RANGE), math.sin(bearing_unity), math.cos(bearing_unity),
        min(max(goal_distance / GOAL_SCALE, 0.), 1.),
        min(max((speed - low) / (high - low), 0.), 1.), last_turn], dtype=np.float32)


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


class OnnxPolicy:
    """Deterministic action from an ML-Agents ONNX export."""

    def __init__(self, path):
        try:
            onnxruntime = import_module('onnxruntime')  # Optional outside PPO.
        except (ImportError, OSError) as error:
            raise ValueError('PPO needs onnxruntime: pip3 install onnxruntime==1.9.0 "protobuf<4"') from error
        # Native runtime errors do not inherit ValueError. Convert them at the
        # boundary so the controller reports a hold instead of losing its node.
        try:
            self.session = onnxruntime.InferenceSession(path, providers=['CPUExecutionProvider'])
        except Exception as error:
            raise ValueError(f'Cannot load PPO model {path}: {error}') from error
        inputs = self.session.get_inputs()
        if len(inputs) != 1 or len(inputs[0].shape) != 2 or inputs[0].shape[-1] not in (BASE_INPUTS, INPUTS):
            raise ValueError(f'PPO expects one input with {BASE_INPUTS} or {INPUTS} features')
        self.input = inputs[0].name
        self.size = inputs[0].shape[-1]
        self.output = 'deterministic_continuous_actions'
        outputs = {output.name: output.shape for output in self.session.get_outputs()}
        shape = outputs.get(self.output, [])
        if len(shape) != 2 or shape[-1] != 1:
            raise ValueError('PPO expects one deterministic continuous turn action')

    def __call__(self, values):
        try:
            action = self.session.run([self.output], {self.input: values[None, :self.size]})[0]
        except Exception as error:
            raise ValueError(f'PPO inference failed: {error}') from error
        if action.shape != (1, 1) or not math.isfinite(action[0, 0]):
            raise ValueError('Invalid PPO turn action')
        return float(np.clip(action[0, 0], -1., 1.))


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
        self.speed = settings['speed']
        self.period = settings['decision_s']
        self.segment = settings['segment_m']
        self.goal_radius = settings['goal_radius_m']
        self.stall_limit = settings['stall_s']
        self.policy = policy if policy is not None else OnnxPolicy(settings['model'])
        self.reset()

    def reset(self):
        self.decisions = 0
        self.last_inputs = None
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
                return PlanResult('READY', 'ppo_final_approach', (start, end))
        if self.heading is None:
            self.heading = math.atan2(dy, dx)
        if self.decision_due(now):
            travel = free_travel(clearance, start, self.heading)
            bearing = wrap(math.atan2(dy, dx) - self.heading)
            self.memory.record(physical, math.dist(physical[:2], destination[:2]))
            trail = self.memory.features(start, self.heading, distance)
            self.last_inputs = travel, trail
            turn = self.policy(np.concatenate((
                observation(travel, bearing, distance, self.speed, self.last_turn),
                trail)))
            # Unity turns clockwise for positive actions; ROS heading is counter-clockwise.
            self.heading = wrap(self.heading - turn * MAX_TURN_RATE * self.period)
            self.last_turn = turn
            self.last_decision = now
            self.decisions += 1
        end = (start[0] + self.segment * math.cos(self.heading),
               start[1] + self.segment * math.sin(self.heading), start[2])
        return PlanResult('READY', 'ppo_step', (start, end))
