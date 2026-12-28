"""Conservative grid A* against explicit occupancy.

A route is justified only when every voxel intersecting the entire vehicle
bounding envelope is explicitly free. Unknown and occupied are both non-traversable.
This planner does not publish ROS commands or access Unity geometry.
"""
from dataclasses import dataclass
from typing import Optional
import heapq
import itertools
import math
import time

from drone_sorting.control.axial_motion import axial_direction
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.grid_geometry import (
    axial_connector, level_connector, merge_straight_legs, neighbors, octile, shortcut_path,
)


@dataclass(frozen=True)
class VehicleEnvelope:
    """Axis-aligned extents from drone root in ROS warehouse metres.

    Horizontal half-widths are in ROS X/Y; below/above refer to ROS Z.
    Caller must obtain these from the actual drone and carried package geometry.
    """
    half_x: float
    half_y: float
    below: float
    above: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in vars(self).values()):
            raise ValueError("Vehicle envelope extents must be positive and finite")


@dataclass(frozen=True)
class PlanResult:
    state: str
    reason: str
    path: tuple = ()
    expanded: int = 0
    raw_path: tuple = ()
    smoothing_seconds: float = 0.
    desired_speed: Optional[float] = None


def grid_result(entry, centers, exit_path, expanded, sweep_free):
    """Join exact endpoints to the search nodes without duplicating centers."""
    raw = (*entry[:-1], *centers, *exit_path[1:])
    started = time.perf_counter()
    path = shortcut_path(raw, sweep_free)
    return PlanResult("READY", "observed_route", path, expanded, raw, time.perf_counter()-started)


class LocalPlanner:
    """Eight-neighbor local search; never assumes unseen space is clear."""

    def __init__(self, local_map, envelope, max_expansions=4000, allow_vertical=False, *, axial_only=False):
        if not isinstance(envelope, VehicleEnvelope):
            raise TypeError("Explicit VehicleEnvelope is required")
        if not isinstance(max_expansions, int) or max_expansions < 1:
            raise ValueError("max_expansions must be a positive integer")
        self.map = local_map
        self.envelope = envelope
        self.max_expansions = max_expansions
        self.allow_vertical = allow_vertical
        self.axial_only = axial_only
        self.axial_path = ()

    def connector(self, start, goal, sweep_free):
        if self.axial_only or start[2] != goal[2]:
            return axial_connector(start, goal, sweep_free, self.allow_vertical)
        return level_connector(start, goal, sweep_free)

    def reset(self, reason='explicit_reset'):
        self.axial_path = ()

    def _remaining_axial_path(self, start, goal, sweep_free):
        # Legacy axial callers replan every step. Keep their turns to avoid
        # repeatedly steering back to a grid center between commands.
        path = self.axial_path
        if not path or path[-1] != goal:
            return ()
        for index, (a, b) in enumerate(zip(path, path[1:])):
            if axial_direction(start, b) != axial_direction(a, b) or math.dist(start, b) > math.dist(a, b):
                continue
            remaining = (start, *path[index+1:])
            if all(sweep_free(x, y) for x, y in zip(remaining, remaining[1:])):
                return remaining
        return ()

    def envelope_cells(self, position):
        """Voxels with positive-volume overlap; face-only contact is excluded.

        Use the same boundary tolerance for planning and diagnostics.
        """
        resolution = self.map.settings.resolution
        epsilon = resolution * 1e-8
        x, y, z = position
        e = self.envelope
        limits = ((x-e.half_x, x+e.half_x), (y-e.half_y, y+e.half_y),
                  (z-e.below, z+e.above))
        ranges = [range(math.floor((lo+epsilon)/resolution),
                        math.floor((hi-epsilon)/resolution)+1)
                  for lo, hi in limits]
        return itertools.product(*ranges)

    def plan(self, start, goal, now, evidence=None, clearance=None):
        if (len(start) != 3 or len(goal) != 3
                or not all(math.isfinite(value) for value in (*start, *goal, now))):
            return PlanResult("HOLD", "invalid_position_or_goal")
        resolution = self.map.settings.resolution
        if not self.allow_vertical and goal[2] != start[2]:
            return PlanResult("HOLD", "altitude_change_not_supported")
        if self.map.bounds is None:
            return PlanResult("HOLD", "empty_map")

        # snapshot(now) applies independent free/occupied acquisition ages.
        if evidence is None:
            evidence = {cell: state for cell, state, _age in self.map.snapshot(now)}
        if not evidence:
            return PlanResult("HOLD", "no_current_map_evidence")
        clearance = clearance or ObservedClearance(self.map, self.envelope, evidence)
        volume_free = clearance.volume_free
        sweep_free = clearance.sweep_free

        start = tuple(start)
        goal = tuple(goal)
        if not volume_free(start):
            return PlanResult("HOLD", "start_envelope_not_observed_free")
        if not volume_free(goal):
            return PlanResult("HOLD", "goal_envelope_not_observed_free")

        dimensions = 3 if self.allow_vertical else 2
        origin = self.map.cell_at(start)[:dimensions]
        destination = self.map.cell_at(goal)[:dimensions]
        altitude = start[2]

        def center(cell):
            coordinates = tuple((value+.5)*resolution for value in cell)
            return coordinates if self.allow_vertical else (*coordinates, altitude)

        if self.axial_only:
            self.axial_path = (self._remaining_axial_path(start, goal, sweep_free)
                               or self.connector(start, goal, sweep_free))
            if self.axial_path:
                return PlanResult("READY", "observed_route", self.axial_path)
        entry = self.connector(start, center(origin), sweep_free)
        exit_path = self.connector(center(destination), goal, sweep_free)
        if not entry or not exit_path:
            return PlanResult("HOLD", "endpoint_connector_not_observed_free")

        if origin == destination and start[2] == goal[2] and not self.axial_only:
            direct = level_connector(start, goal, sweep_free)
            if not direct:
                return PlanResult("HOLD", "direct_segment_not_observed_free")
            return PlanResult("READY", "observed_route", direct, raw_path=direct)

        frontier = [(0, 0, origin)]
        gscore = {origin: 0}
        previous = {}
        visited = set()
        expanded = 0
        while frontier:
            _priority, cost, current = heapq.heappop(frontier)
            if current in visited or cost != gscore[current]:
                continue
            visited.add(current)
            expanded += 1
            if current == destination:
                chain = [current]
                while chain[-1] != origin:
                    chain.append(previous[chain[-1]])
                chain.reverse()
                middle = [center(cell) for cell in chain]
                if self.axial_only:
                    self.axial_path = merge_straight_legs((*entry, *middle, *exit_path))
                    return PlanResult("READY", "observed_route", self.axial_path, expanded)
                return grid_result(entry, middle, exit_path, expanded, sweep_free)
            if expanded >= self.max_expansions:
                return PlanResult("HOLD", "search_limit", (), expanded)
            for neighbor in neighbors(current, self.axial_only):
                if neighbor in visited:
                    continue
                if not sweep_free(center(current), center(neighbor)):
                    continue
                score = cost + octile(current, neighbor)
                if score < gscore.get(neighbor, math.inf):
                    gscore[neighbor] = score
                    previous[neighbor] = current
                    heuristic = octile(neighbor, destination)
                    heapq.heappush(frontier, (score+heuristic, score, neighbor))
        return PlanResult("HOLD", "no_observed_clear_route", (), expanded)
