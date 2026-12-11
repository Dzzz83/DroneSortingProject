"""Sparse 3-D evidence map in ROS warehouse metres: X/Y horizontal, Z up.

Only finite depth rays contribute free evidence. NaN, infinity and unsampled
regions remain unknown. A free voxel records a sampled ray, not certified vehicle
clearance; occupied evidence wins until it expires. This module issues no commands.
"""
from dataclasses import dataclass
import importlib
import itertools
import math

import numpy as np

try:
    # The Catkin-built extension is optional in source-only/host environments.
    _drone_sorting_raytrace = importlib.import_module('_drone_sorting_raytrace')
except ImportError:
    _drone_sorting_raytrace = None

from drone_sorting.perception.camera_geometry import transform_point


@dataclass(frozen=True)
class DepthObservation:
    stamp: float
    depth: np.ndarray
    intrinsics: tuple
    position: tuple
    quaternion: tuple
    drone_position: tuple

    def __post_init__(self):
        values = (self.stamp, *self.intrinsics, *self.position, *self.quaternion, *self.drone_position)
        if (len(self.intrinsics) != 9 or len(self.position) != 3 or len(self.quaternion) != 4
                or len(self.drone_position) != 3 or not all(math.isfinite(value) for value in values)):
            raise ValueError("Invalid depth observation metadata")
        k = self.intrinsics
        if (k[0] <= 0 or k[4] <= 0 or any(abs(k[index]) > 1e-9 for index in (1,3,6,7))
                or abs(k[8]-1) > 1e-9):
            raise ValueError("Expected calibrated undistorted pinhole intrinsics")
        transform_point((0,0,0), self.position, self.quaternion)
        depth = np.array(self.depth, dtype=np.float32, copy=True)
        if depth.ndim != 2 or not depth.size:
            raise ValueError("Expected a nonempty two-dimensional depth image")
        finite = depth[np.isfinite(depth)]
        if np.isneginf(depth).any() or (finite < .2).any() or (finite > 15).any():
            raise ValueError("Depth violates the 0.2–15 m forward sensor contract")
        depth.setflags(write=False)
        object.__setattr__(self, "depth", depth)
        for name in ("intrinsics", "position", "quaternion", "drone_position"):
            object.__setattr__(self, name, tuple(getattr(self, name)))

    def surface_points(self, stride):
        points, depths, _hits = self.sampled_rays(stride)
        return points, depths

    def sampled_rays(self, stride, include_clear_range=False):
        """Optional +inf is an explicit no-hit measurement over the 15 m range.

        NaN remains missing/invalid. A no-hit ray has no occupied endpoint.
        The live adapter must verify the sensor's range declaration first.
        """
        rows, columns = np.mgrid[0:self.depth.shape[0]:stride, 0:self.depth.shape[1]:stride]
        depth = self.depth[::stride, ::stride]
        good = np.isfinite(depth)
        if include_clear_range:
            good |= np.isposinf(depth)
        hits = np.isfinite(depth[good])
        z = np.where(hits, depth[good], 15.).astype(float)
        k = self.intrinsics
        optical = np.column_stack(((columns[good]-k[2])*z/k[0], (rows[good]-k[5])*z/k[4], z))
        # Reuse the established quaternion convention instead of swapping components.
        axes = [transform_point(axis, (0,0,0), self.quaternion)
                for axis in ((1,0,0), (0,1,0), (0,0,1))]
        rotation = np.column_stack(axes)
        return optical @ rotation.T + self.position, z, hits


@dataclass(frozen=True)
class MapSettings:
    resolution: float = .25
    radius: float = 8.
    vertical_radius: float = 3.
    maximum_age: float = 2.
    surface_margin: float = .1
    pixel_stride: int = 8
    clear_range_evidence: bool = False
    accelerated_rays: bool = False

    def __post_init__(self):
        dimensions = (self.resolution, self.radius, self.vertical_radius, self.maximum_age, self.surface_margin)
        if not all(math.isfinite(value) and value > 0 for value in dimensions):
            raise ValueError("Map dimensions, age and uncertainty margin must be finite and positive")
        if (not isinstance(self.pixel_stride, int) or self.pixel_stride < 1
                or min(self.radius, self.vertical_radius) < self.resolution):
            raise ValueError("Invalid map sampling or window")
        if not isinstance(self.clear_range_evidence, bool):
            raise ValueError("clear_range_evidence must be boolean")
        if not isinstance(self.accelerated_rays, bool):
            raise ValueError("accelerated_rays must be boolean")


class EvidenceGrid:
    """Immutable bounded evidence at one query time; absent voxels stay unknown.

    Planning can use the free mask directly instead of rebuilding a dictionary
    and then converting that dictionary back into a dense clearance grid.
    """
    def __init__(self, bounds, states, stamp):
        self.bounds = bounds
        self.states = states
        self.stamp = stamp
        self.lower = tuple(low for low, _high in bounds) if bounds else ()
        self.free_mask = states == 1
        self.states.setflags(write=False)
        self.free_mask.setflags(write=False)

    def __bool__(self):
        return bool(np.any(self.states))

    def get(self, cell, default=None):
        if self.bounds is None or any(value < low or value > high
                                      for value, (low, high) in zip(cell, self.bounds)):
            return default
        index = tuple(value-low for value, low in zip(cell, self.lower))
        value = self.states[index]
        return 'free' if value == 1 else 'occupied' if value == 2 else default

    def items(self):
        for index in np.argwhere(self.states):
            cell = tuple(int(value)+low for value, low in zip(index, self.lower))
            yield cell, 'free' if self.states[tuple(index)] == 1 else 'occupied'

    def counts(self):
        return dict(free=int(np.count_nonzero(self.free_mask)),
                    occupied=int(np.count_nonzero(self.states == 2)))


class LocalDepthMap:
    def __init__(self, settings=None):
        self.settings = settings or MapSettings()
        if self.settings.accelerated_rays and _drone_sorting_raytrace is None:
            raise ValueError("Native ray traversal requested but unavailable; build the Catkin workspace first")
        # Each cell retains independent free/occupied acquisition times.
        self.cells = {}
        self.bounds = None
        self.last_stamp = None
        self.last_prune = None
        self.source_stamps = {}

    def reset(self):
        """Drop all evidence on a new trial or acquisition-clock reset."""
        self.cells.clear()
        self.bounds = None
        self.last_stamp = None
        self.last_prune = None
        self.source_stamps.clear()

    def cell_at(self, point):
        return tuple(math.floor(value/self.settings.resolution) for value in point)

    def _inside(self, cell):
        if self.bounds is None:
            return False
        x, y, z = cell
        (x0, x1), (y0, y1), (z0, z1) = self.bounds
        return x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1

    def _ray_cells(self, start, end):
        """Voxel traversal, stepping tied axes together at an edge/corner."""
        resolution = self.settings.resolution
        cell = list(self.cell_at(start))
        final = self.cell_at(end)
        direction = [b-a for a,b in zip(start,end)]
        step = [1 if value > 0 else -1 if value < 0 else 0 for value in direction]
        crossing, increment = [], []
        for axis in range(3):
            if step[axis] == 0:
                crossing.append(math.inf); increment.append(math.inf)
            else:
                boundary = (cell[axis] + (step[axis] > 0))*resolution
                crossing.append((boundary-start[axis])/direction[axis])
                increment.append(resolution/abs(direction[axis]))
        maximum_steps = 1 + sum(abs(a-b) for a,b in zip(cell,final))
        for _ in range(maximum_steps):
            exit_time = min(crossing)
            if exit_time > 0:
                yield tuple(cell)
            if tuple(cell) == final or exit_time >= 1:
                return
            for axis in range(3):
                if abs(crossing[axis]-exit_time) < 1e-12:
                    cell[axis] += step[axis]
                    crossing[axis] += increment[axis]

    def _mark(self, cell, stamp, occupied):
        if not self._inside(cell):
            return
        times = self.cells.setdefault(cell, [-math.inf, -math.inf])
        slot = 1 if occupied else 0
        times[slot] = max(times[slot], stamp)

    def _free_ray_cells(self, start, endpoints):
        """Batch the same DDA traversal as _ray_cells, without per-ray Python loops."""
        if not len(endpoints):
            return []
        if (self.settings.accelerated_rays and _drone_sorting_raytrace is not None
                and self.bounds is not None and self._inside(self.cell_at(start))):
            points = np.require(endpoints, dtype=np.float64, requirements=['C', 'A'])
            bounds = tuple(value for pair in self.bounds for value in pair)
            mask = _drone_sorting_raytrace.free_mask(points, start, self.settings.resolution, bounds)
            lower, upper = np.asarray(self.bounds).T
            visited = np.frombuffer(mask, dtype=np.uint8).reshape(tuple(upper-lower+1))
            unique = np.argwhere(visited)+lower
            return list(zip(*unique.T.tolist()))
        resolution = self.settings.resolution
        direction = endpoints - np.asarray(start)
        step = np.sign(direction).astype(np.int64)
        current = np.tile(self.cell_at(start), (len(endpoints), 1))
        final = np.floor(endpoints/resolution).astype(np.int64)
        boundary = (current + (step > 0))*resolution
        with np.errstate(divide='ignore', invalid='ignore'):
            crossing = np.where(step != 0, (boundary-start)/direction, np.inf)
            increment = np.where(step != 0, resolution/np.abs(direction), np.inf)
        lower, upper = np.asarray(self.bounds).T
        # No cell after the ray leaves this convex window can contribute map
        # evidence. Stop at that exit instead of walking to a distant 15 m hit.
        exit_boundary = np.where(step > 0, (upper+1)*resolution, lower*resolution)
        with np.errstate(divide='ignore', invalid='ignore'):
            window_exit = np.min(np.where(step != 0, (exit_boundary-start)/direction, np.inf), axis=1)
        # Mark each visited voxel once in the bounded window. Dense depth rays
        # overlap heavily; retaining and sorting every visit wastes worker time.
        shape = upper-lower+1
        visited = np.zeros(tuple(shape), dtype=bool)
        maximum_steps = 1 + int(np.max(np.abs(current-final).sum(axis=1)))
        for _ in range(maximum_steps):
            # Explicit XYZ operations avoid row-wise reductions over temporary
            # arrays on every traversal step; the same three axes are checked.
            exit_time = np.minimum(np.minimum(crossing[:, 0], crossing[:, 1]), crossing[:, 2])
            inside = ((current[:, 0] >= lower[0]) & (current[:, 0] <= upper[0])
                      & (current[:, 1] >= lower[1]) & (current[:, 1] <= upper[1])
                      & (current[:, 2] >= lower[2]) & (current[:, 2] <= upper[2]))
            visible = inside & (exit_time > 0)
            if visible.any():
                offsets = current[visible]-lower
                visited[tuple(offsets.T)] = True
            unfinished = ((current[:, 0] != final[:, 0]) | (current[:, 1] != final[:, 1])
                          | (current[:, 2] != final[:, 2]))
            active = unfinished & (exit_time < 1) & (exit_time < window_exit)
            if not active.any():
                break
            # Compact only after enough rays finish to justify copying all
            # traversal arrays. Retained finished rays stay fixed; marking their
            # cells again is idempotent in the voxel mask.
            if np.count_nonzero(active) < .8 * len(active):
                current, final, step = current[active], final[active], step[active]
                crossing, increment = crossing[active], increment[active]
                window_exit, exit_time = window_exit[active], exit_time[active]
                active = np.ones(len(current), dtype=bool)
            with np.errstate(invalid='ignore'):
                tied = np.abs(crossing-exit_time[:, None]) < 1e-12
            tied &= active[:, None]
            current += tied*step
            crossing = np.where(tied, crossing+increment, crossing)
        unique = np.argwhere(visited)+lower
        # Three column lists avoid allocating a temporary Python list per voxel.
        return list(zip(*unique.T.tolist()))

    def _occupied_cells(self, points, attached_bounds):
        """Batch surface uncertainty boxes, retaining the same inclusive voxel faces."""
        if not len(points):
            return []
        if attached_bounds is not None:
            low = np.asarray(attached_bounds[::2])-.001
            high = np.asarray(attached_bounds[1::2])+.001
            points = points[~np.all((points >= low) & (points <= high), axis=1)]
        if not len(points):
            return []
        s = self.settings
        bound_low, bound_high = np.asarray(self.bounds).T
        low = np.maximum(np.floor((points-s.surface_margin)/s.resolution).astype(np.int64), bound_low)
        high = np.minimum(np.floor((points+s.surface_margin)/s.resolution).astype(np.int64), bound_high)
        valid = np.all(low <= high, axis=1)
        low, high = low[valid], high[valid]
        if not len(low):
            return []
        # Nearby rays often hit the same surface voxels. Union their inclusive
        # uncertainty boxes in the bounded window, avoiding a large duplicate
        # coordinate array and sort. The output retains XYZ lexicographic order.
        widths = np.max(high-low+1, axis=0)
        # A sparse near-field head should not scan the whole mapping window.
        union_low = low.min(axis=0)
        shape = high.max(axis=0)-union_low+1
        occupied = np.zeros(tuple(shape), dtype=bool)
        for offset in itertools.product(*(range(int(width)) for width in widths)):
            cells = low+offset
            cells = cells[np.all(cells <= high, axis=1)]-union_low
            occupied[tuple(cells.T)] = True
        unique = np.argwhere(occupied)+union_low
        return list(zip(*unique.T.tolist()))

    def _refresh_cells(self, cells, stamp, occupied):
        """Refresh already bounded, distinct cells without allocating unused defaults."""
        slot = 1 if occupied else 0
        for cell in cells:
            times = self.cells.get(cell)
            if times is None:
                times = [-math.inf, -math.inf]
                self.cells[cell] = times
            if stamp > times[slot]:
                times[slot] = stamp

    def integrate(self, observation, now, attached_bounds=None, source=None):
        """Integrate a capture; attached bounds are absolute ROS XYZ min/max pairs."""
        s = self.settings
        if not math.isfinite(now) or not 0 <= now-observation.stamp <= s.maximum_age:
            raise ValueError("Stale or future observation cannot update the map")
        previous = self.last_stamp if source is None else self.source_stamps.get(source)
        if previous is not None and observation.stamp <= previous:
            raise ValueError("Acquisitions must increase; receipt time cannot refresh a replay")
        radii = (s.radius, s.radius, s.vertical_radius)
        bounds = tuple((math.floor((value-radius)/s.resolution), math.floor((value+radius)/s.resolution))
                       for value,radius in zip(observation.drone_position,radii))
        moved_window = bounds != self.bounds
        self.bounds = bounds
        # Queries always apply evidence ages. While stationary, pruning storage
        # need not repeat on every image; a changed window still prunes at once.
        if moved_window or self.last_prune is None or now-self.last_prune >= .5:
            # Inline the fixed three-axis window test in this large storage pass.
            # Avoid a Python generator and function call for every retained voxel.
            (x0, x1), (y0, y1), (z0, z1) = bounds
            maximum_age = s.maximum_age
            self.cells = {cell: times for cell, times in self.cells.items()
                          if x0 <= cell[0] <= x1 and y0 <= cell[1] <= y1
                          and z0 <= cell[2] <= z1
                          and 0 <= now - (times[0] if times[0] > times[1] else times[1]) <= maximum_age}
            self.last_prune = now
        points, depths, hits = observation.sampled_rays(s.pixel_stride, s.clear_range_evidence)
        camera = np.asarray(observation.position)
        valid_free = depths > .2 + s.surface_margin
        fractions = (depths[valid_free]-s.surface_margin)/depths[valid_free]
        endpoints = camera + (points[valid_free]-camera)*fractions[:, None]
        self._refresh_cells(self._free_ray_cells(camera, endpoints), observation.stamp, occupied=False)
        # Filtering a self return never extends its free ray behind the load.
        self._refresh_cells(self._occupied_cells(points[hits], attached_bounds), observation.stamp, occupied=True)
        if attached_bounds is not None:
            # The measured solid's own voxels are known vehicle volume, rather
            # than unseen external space. Never erase occupied obstacle evidence.
            lower = self.cell_at(attached_bounds[::2])
            upper = self.cell_at(attached_bounds[1::2])
            for cell in itertools.product(*(range(a,b+1) for a,b in zip(lower,upper))):
                self._mark(cell, observation.stamp, occupied=False)
        if source is not None:
            self.source_stamps[source] = observation.stamp
        self.last_stamp = (observation.stamp if self.last_stamp is None
                           else max(self.last_stamp, observation.stamp))

    def state_at(self, point, now):
        return self.cell_state(self.cell_at(point), now)

    def cell_state(self, cell, now):
        times = self.cells.get(cell)
        if times is None:
            return "unknown"
        free, occupied = times
        if 0 <= now-occupied <= self.settings.maximum_age:
            return "occupied"
        if 0 <= now-free <= self.settings.maximum_age:
            return "free"
        return "unknown"

    def snapshot(self, now):
        records = []
        for cell, (free, occupied) in sorted(self.cells.items()):
            state = self.cell_state(cell, now)
            if state != "unknown":
                stamp = occupied if state == "occupied" else free
                records.append((cell, state, now-stamp))
        return records

    def evidence(self, now):
        """Current cell states for planning, without sorting/visualization records.

        Same independent acquisition ages and occupied priority as snapshot().
        The mapping worker owns the map while constructing this dictionary.
        """
        maximum_age = self.settings.maximum_age
        states = {}
        for cell, (free, occupied) in self.cells.items():
            if 0 <= now-occupied <= maximum_age:
                states[cell] = "occupied"
            elif 0 <= now-free <= maximum_age:
                states[cell] = "free"
        return states

    def grid_evidence(self, now):
        """Evaluate independent ages once into a fresh immutable planning grid."""
        if self.bounds is None:
            return EvidenceGrid(None, np.zeros((0,0,0), dtype=np.uint8), now)
        lower, upper = np.asarray(self.bounds).T
        shape = upper-lower+1
        states = np.zeros(tuple(shape), dtype=np.uint8)
        count = len(self.cells)
        if count:
            cells = np.fromiter(itertools.chain.from_iterable(self.cells), dtype=np.int64,
                                count=count*3).reshape(-1,3)-lower
            times = np.fromiter(itertools.chain.from_iterable(self.cells.values()), dtype=np.float64,
                                count=count*2).reshape(-1,2)
            ages = now-times
            active = (ages >= 0) & (ages <= self.settings.maximum_age)
            inside = np.all((cells >= 0) & (cells < shape), axis=1)
            known = np.any(active, axis=1) & inside
            # Occupied wins even when the same cell has a newer free ray.
            states[tuple(cells[known].T)] = np.where(active[known,1], 2, 1)
        return EvidenceGrid(self.bounds, states, now)
