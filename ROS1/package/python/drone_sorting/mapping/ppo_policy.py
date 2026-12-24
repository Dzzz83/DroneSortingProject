"""Round 6 observation encoding and deterministic CPU inference.

Unity bearings and turns are clockwise about +Y; ROS headings are
counter-clockwise about +Z. This module has no navigation or movement authority.
"""
from importlib import import_module
import math

import numpy as np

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


def free_travel(clearance, position, heading, travel_range=TRAVEL_RANGE):
    """Metres the envelope can move in each direction: heading first, then clockwise
    seen from above, in TRAVEL_STEP increments up to travel_range."""
    angles = heading - np.arange(DIRECTIONS) * 2 * math.pi / DIRECTIONS
    steps = np.arange(1, round(travel_range / TRAVEL_STEP) + 1) * TRAVEL_STEP
    offsets = np.stack((np.outer(np.cos(angles), steps), np.outer(np.sin(angles), steps),
                        np.zeros((DIRECTIONS, len(steps)))), axis=2)
    free = volumes_free(clearance, (np.asarray(position) + offsets).reshape(-1, 3))
    reached = np.cumprod(free.reshape(DIRECTIONS, -1), axis=1).sum(axis=1)
    return reached * TRAVEL_STEP


def observation(travel, bearing_ros, goal_distance, speed, last_turn, speeds=TRAINED_SPEEDS, travel_range=TRAVEL_RANGE):
    """Build the vector exactly as DroneAvoidanceAgent.CollectObservations."""
    bearing_unity = -bearing_ros
    low, high = speeds
    return np.asarray([
        *(travel / travel_range), math.sin(bearing_unity), math.cos(bearing_unity),
        min(max(goal_distance / GOAL_SCALE, 0.), 1.),
        min(max((speed - low) / (high - low), 0.), 1.), last_turn], dtype=np.float32)


class OnnxPolicy:
    """Deterministic action from an ML-Agents ONNX export."""

    def __init__(self, path, sizes=(BASE_INPUTS, INPUTS)):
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
        if len(inputs) != 1 or len(inputs[0].shape) != 2 or inputs[0].shape[-1] not in sizes:
            raise ValueError('PPO expects one input with %s features' % ' or '.join(map(str, sizes)))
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
