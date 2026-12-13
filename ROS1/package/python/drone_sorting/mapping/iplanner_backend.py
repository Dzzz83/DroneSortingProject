"""Optional learned local planner: iPlanner proposes, observed clearance approves.

iPlanner (Yang, Wang, Cadena and Hutter, RSS 2023; MIT licence) maps one depth
image and a goal to five waypoints and a collision-risk estimate. It was trained
for ground robots: a camera about 0.7 m above a flat floor, tilted down 0.2 rad,
and a body radius of roughly 0.5 m. This drone flies at a fixed height with a
level camera, so each observation is converted into that geometry first: points
inside the vehicle's vertical envelope become walls standing on a flat floor,
widened by the extra clearance the drone needs, and rendered from the training
camera pose.

The volume scan rotates the camera, so the latest level view in each of eight
compass directions is kept while the map keeps its evidence, and the view that
best faces the goal is used. A proposal is only returned when every swept
envelope along it is observed free,
using the same ObservedClearance checks as the A* planner. A missing or stale
observation, a goal outside the camera view, a predicted collision, a proposal
that does not reach the goal, or any unobserved or occupied voxel hands the
request to the wrapped A* planner unchanged. This module issues no commands and
needs only NumPy and onnxruntime.
"""
import math
from pathlib import Path

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.perception.camera_geometry import transform_point

# ROS1/models/iplanner/plannernet.onnx, created by ROS1/scripts/setup_iplanner.sh.
DEFAULT_MODEL = Path(__file__).resolve().parents[4] / "models" / "iplanner" / "plannernet.onnx"

# Training camera (iPlanner camera_intrinsic/robot_intrinsic.txt, config crop_size).
IMAGE_HEIGHT, IMAGE_WIDTH = 360, 640
FOCAL, CENTRE_X, CENTRE_Y = 205.46963709898583, 320.5, 180.5
MAX_DEPTH = 10.0
VIRTUAL_CAMERA_HEIGHT = 0.7
VIRTUAL_CAMERA_TILT = 0.2
WALL_HEIGHT = 2.0
TRAINING_ROBOT_RADIUS = 0.5
GRID_CELL = 0.1
GRID_RANGE = 12.0
AZIMUTH_BINS = 1441


class IPlannerBackend:
    """Drop-in for LocalPlanner.plan(); everything else is delegated to A*."""

    def __init__(self, fallback, model_path=None, fear_threshold=0.5,
                 maximum_observation_age=None, maximum_bearing=math.radians(50.),
                 maximum_goal_distance=MAX_DEPTH, goal_tolerance=0.75, session=None):
        if not 0 < fear_threshold <= 1:
            raise ValueError("iplanner_fear_threshold must be in (0, 1]")
        if session is None:
            model_path = Path(model_path) if model_path else DEFAULT_MODEL
            if not model_path.is_file():
                raise ValueError(f"iPlanner model {model_path} is missing; "
                                 "run bash ROS1/scripts/setup_iplanner.sh")
            try:
                import onnxruntime  # Optional dependency, only needed for this backend.
            except ImportError as error:
                raise RuntimeError("The iplanner backend needs onnxruntime in Noetic's Python: "
                                   "/usr/bin/python3 -m pip install --user onnxruntime==1.19.2") from error
            session = onnxruntime.InferenceSession(str(model_path),
                                                   providers=["CPUExecutionProvider"])
        self.fallback = fallback
        self.session = session
        self.fear_threshold = fear_threshold
        self.maximum_observation_age = maximum_observation_age
        self.maximum_bearing = maximum_bearing
        self.maximum_goal_distance = maximum_goal_distance
        self.goal_tolerance = goal_tolerance
        self.views = {}
        self._cache = None
        self.last = {"backend": "astar", "reason": "no_observation"}
        rows, columns = np.mgrid[0:IMAGE_HEIGHT, 0:IMAGE_WIDTH]
        self._ray_x = ((columns - CENTRE_X) / FOCAL).astype(np.float32)
        self._ray_y = ((rows - CENTRE_Y) / FOCAL).astype(np.float32)

    # The node and LocalGoalPlanner use these attributes of the planner.
    @property
    def envelope(self):
        return self.fallback.envelope

    @envelope.setter
    def envelope(self, value):
        self.fallback.envelope = value

    @property
    def previous_path(self):
        return self.fallback.previous_path

    @previous_path.setter
    def previous_path(self, value):
        self.fallback.previous_path = value

    @property
    def map(self):
        return self.fallback.map

    @property
    def allow_vertical(self):
        return self.fallback.allow_vertical

    @property
    def max_expansions(self):
        return self.fallback.max_expansions

    def envelope_cells(self, position):
        return self.fallback.envelope_cells(position)

    def clearance_diagnostics(self, *args, **kwargs):
        return self.fallback.clearance_diagnostics(*args, **kwargs)

    @property
    def observation_age_limit(self):
        if self.maximum_observation_age is not None:
            return self.maximum_observation_age
        return self.map.settings.maximum_age

    def observe(self, observation, attached_bounds=None):
        """Keep the latest level view per heading; attached_bounds excludes the package."""
        forward = transform_point((0, 0, 1), (0, 0, 0), observation.quaternion)
        if abs(forward[2]) > 0.3:
            return
        heading = round(math.atan2(forward[1], forward[0]) / (math.pi / 4)) % 8
        self.views[heading] = (observation, attached_bounds)

    def reset(self):
        self.views = {}
        self._cache = None

    def diagnostics(self):
        return dict(self.last)

    def plan(self, start, goal, now, evidence=None, clearance=None):
        if evidence is None:
            evidence = self.map.grid_evidence(now)
        path, reason, fear = self._propose(start, goal, now, evidence, clearance)
        if path is not None:
            # A* must not resume an older route after a learned proposal.
            self.fallback.previous_path = ()
            self.last = {"backend": "iplanner", "reason": "observed_route", "fear": fear}
            return PlanResult("READY", "observed_route", path, 0)
        result = self.fallback.plan(start, goal, now, evidence=evidence, clearance=clearance)
        self.last = {"backend": "astar", "reason": result.reason, "iplanner_rejected": reason}
        if fear is not None:
            self.last["fear"] = fear
        return result

    def _select_view(self, start, goal, now):
        """Freshest level view whose heading best faces the goal."""
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        length = math.hypot(dx, dy)
        best, best_score = None, -math.inf
        for observation, attached_bounds in self.views.values():
            if not 0 <= now - observation.stamp <= self.observation_age_limit:
                continue
            forward = transform_point((0, 0, 1), (0, 0, 0), observation.quaternion)
            horizontal = math.hypot(forward[0], forward[1])
            score = (forward[0] * dx + forward[1] * dy) / (horizontal * length)
            if score > best_score + 1e-9 or (abs(score - best_score) <= 1e-9
                                              and observation.stamp > best[0].stamp):
                best, best_score = (observation, attached_bounds), score
        return best

    def _propose(self, start, goal, now, evidence, clearance):
        if (len(start) != 3 or len(goal) != 3
                or not all(math.isfinite(value) for value in (*start, *goal))):
            return None, "invalid_position_or_goal", None
        if abs(goal[2] - start[2]) > self.map.settings.resolution / 2:
            return None, "altitude_change_not_supported", None
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        if math.hypot(dx, dy) < 0.3:
            return None, "goal_too_close", None
        selected = self._select_view(start, goal, now)
        if selected is None:
            return None, "no_recent_level_view", None
        observation, attached_bounds = selected
        forward = transform_point((0, 0, 1), (0, 0, 0), observation.quaternion)
        horizontal = math.hypot(forward[0], forward[1])
        fwd = (forward[0] / horizontal, forward[1] / horizontal)
        left = (-fwd[1], fwd[0])
        goal_x, goal_y = dx * fwd[0] + dy * fwd[1], dx * left[0] + dy * left[1]
        distance = math.hypot(goal_x, goal_y)
        if distance > self.maximum_goal_distance:
            return None, "goal_beyond_range", None
        if abs(math.atan2(goal_y, goal_x)) > self.maximum_bearing:
            return None, "goal_outside_view", None

        # Inference costs ~0.15 s on two CPU cores: reuse it while the
        # observation, goal and position are unchanged. Approval is still redone.
        key = (observation.stamp, tuple(round(v, 2) for v in (*start, *goal)))
        if self._cache is not None and self._cache[0] == key:
            keypoints, fear = self._cache[1]
        else:
            depth = self.virtual_depth(observation, attached_bounds, start, fwd, left)
            image = np.broadcast_to(depth, (1, 3, IMAGE_HEIGHT, IMAGE_WIDTH)).astype(np.float32)
            keypoints, fear = self.session.run(
                None, {"depth": image, "goal": np.array([[goal_x, goal_y, 0.]], np.float32)})
            fear = float(np.asarray(fear).reshape(-1)[0])
            self._cache = (key, (keypoints, fear))
        if fear > self.fear_threshold:
            return None, "predicted_collision", fear
        points = [tuple(start)]
        for x, y, _z in np.asarray(keypoints).reshape(-1, 3):
            point = (float(start[0] + x * fwd[0] + y * left[0]),
                     float(start[1] + x * fwd[1] + y * left[1]), float(start[2]))
            if math.dist(point, points[-1]) > 0.05:
                points.append(point)
        if math.dist(points[-1], goal) > self.goal_tolerance:
            return None, "proposal_misses_goal", fear
        points[-1] = tuple(float(value) for value in goal)
        if clearance is None:
            clearance = ObservedClearance(self.map, self.envelope, evidence)
        if not clearance.volume_free(tuple(start)) or not clearance.volume_free(tuple(goal)):
            return None, "endpoint_not_observed_free", fear
        if not all(clearance.sweep_free(a, b) for a, b in zip(points, points[1:])):
            return None, "proposal_not_observed_free", fear
        return tuple(points), "observed_route", fear

    def virtual_depth(self, observation, attached_bounds, start, fwd, left):
        """Render the obstacle band as walls on a flat floor from the training camera."""
        world, _depths, hits = observation.sampled_rays(1)
        world = world[hits]
        envelope = self.envelope
        band = ((world[:, 2] > start[2] - envelope.below)
                & (world[:, 2] < start[2] + envelope.above))
        if attached_bounds is not None:
            x0, x1, y0, y1, z0, z1 = attached_bounds
            band &= ~((world[:, 0] >= x0) & (world[:, 0] <= x1) & (world[:, 1] >= y0)
                      & (world[:, 1] <= y1) & (world[:, 2] >= z0) & (world[:, 2] <= z1))
        offset = world[band, :2] - np.array(start[:2])
        x = offset @ np.array(fwd)
        y = offset @ np.array(left)
        own = (np.abs(offset[:, 0]) <= envelope.half_x) & (np.abs(offset[:, 1]) <= envelope.half_y)
        x, y = x[~own], y[~own]

        size = int(round(GRID_RANGE / GRID_CELL))
        grid = np.zeros((size, 2 * size), bool)
        i = np.floor(x / GRID_CELL).astype(int)
        j = np.floor(y / GRID_CELL).astype(int) + size
        inside = (i >= 0) & (i < size) & (j >= 0) & (j < 2 * size)
        grid[i[inside], j[inside]] = True
        grid = self._dilate(grid, max(envelope.half_x, envelope.half_y) - TRAINING_ROBOT_RADIUS)

        # Optical ray (u, v, 1) after tilting the camera down: forward and downward parts.
        tilt_cos, tilt_sin = math.cos(VIRTUAL_CAMERA_TILT), math.sin(VIRTUAL_CAMERA_TILT)
        forward_part = tilt_cos - self._ray_y * tilt_sin
        down_part = tilt_sin + self._ray_y * tilt_cos
        # Horizontal range to the first wall, tabulated by azimuth (left positive).
        azimuths = np.linspace(-math.pi / 2, math.pi / 2, AZIMUTH_BINS)
        ranges = np.arange(GRID_CELL / 2, GRID_RANGE, GRID_CELL / 2)
        ci = np.floor(np.outer(np.cos(azimuths), ranges) / GRID_CELL).astype(int)
        cj = np.floor(np.outer(np.sin(azimuths), ranges) / GRID_CELL).astype(int) + size
        valid = (ci >= 0) & (ci < size) & (cj >= 0) & (cj < 2 * size)
        blocked = np.zeros(ci.shape, bool)
        blocked[valid] = grid[ci[valid], cj[valid]]
        first = np.where(blocked.any(1), ranges[np.argmax(blocked, 1)], np.inf)
        with np.errstate(divide="ignore", invalid="ignore"):
            pixel_azimuth = np.arctan2(-self._ray_x, forward_part)
            bins = np.clip(np.round((pixel_azimuth + math.pi / 2) / math.pi * (AZIMUTH_BINS - 1)),
                           0, AZIMUTH_BINS - 1).astype(int)
            floor = np.where(down_part > 1e-6, VIRTUAL_CAMERA_HEIGHT / down_part, np.inf)
            horizontal = np.hypot(forward_part, self._ray_x)
            wall = np.where(forward_part > 0, first[bins] / horizontal, np.inf)
            height = VIRTUAL_CAMERA_HEIGHT - down_part * wall
        depth = np.where((height >= 0) & (height <= WALL_HEIGHT), np.minimum(wall, floor), floor)
        depth[~np.isfinite(depth) | (depth > MAX_DEPTH)] = 0.
        return depth.astype(np.float32)

    @staticmethod
    def _dilate(grid, radius):
        cells = int(math.ceil(max(radius, 0.) / GRID_CELL))
        if cells == 0:
            return grid
        out = grid.copy()
        rows, columns = grid.shape
        for di in range(-cells, cells + 1):
            for dj in range(-cells, cells + 1):
                if di * di + dj * dj > cells * cells or (di == 0 and dj == 0):
                    continue
                target = out[max(di, 0):rows + min(di, 0), max(dj, 0):columns + min(dj, 0)]
                target |= grid[max(-di, 0):rows - max(di, 0), max(-dj, 0):columns - max(dj, 0)]
        return out
