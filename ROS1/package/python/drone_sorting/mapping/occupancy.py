"""Validated local occupancy snapshots in ROS warehouse metres (Z up).

The rolling snapshot authorizes immediate motion. Session memory is for
route search only; it never extends acquisition freshness.
"""
import base64
from dataclasses import dataclass
import math
import numpy as np

class EvidenceGrid:
    """Immutable bounded evidence at one query time; absent voxels stay unknown.

    Planning can use the free mask directly instead of rebuilding a dictionary
    and then converting that dictionary back into a dense clearance grid.
    """

    def __init__(self, bounds, states, stamp, velocity_indices=None, velocities=None, velocity_valid=None,
                 observed_at=None):
        self.observed_at = observed_at
        self.velocity_indices = velocity_indices
        self.velocities = velocities
        self.velocity_valid = velocity_valid
        for values in (velocity_indices, velocities, velocity_valid, observed_at):
            if values is not None:
                values.setflags(write=False)
        self.bounds = bounds
        self.states = states
        self.stamp = stamp
        self.lower = tuple((low for low, _high in bounds)) if bounds else ()
        self.free_mask = states == 1
        self.states.setflags(write=False)
        self.free_mask.setflags(write=False)

    def __bool__(self):
        return bool(np.any(self.states))

    def get(self, cell, default=None):
        if (
            self.bounds is None
            or any((value < low
            or value > high for value, (low, high) in zip(cell, self.bounds)))
        ):
            return default
        index = tuple((value - low for value, low in zip(cell, self.lower)))
        value = self.states[index]
        return 'free' if value == 1 else 'occupied' if value == 2 else default

    def items(self):
        for index in np.argwhere(self.states):
            cell = tuple((int(value) + low for value, low in zip(index, self.lower)))
            yield (cell, 'free' if self.states[tuple(index)] == 1 else 'occupied')

    def counts(self):
        return dict(free=int(np.count_nonzero(self.free_mask)), occupied=int(np.count_nonzero(self.states == 2)))

@dataclass(frozen=True)
class GridSettings:
    resolution: float = 0.25
    maximum_age: float = 0.5

class OccupancyMap:

    def __init__(self, mover_memory_s=0.6, *, keep_search_memory=True):
        if type(mover_memory_s) not in (float, int) or not math.isfinite(mover_memory_s) or mover_memory_s <= 0:
            raise ValueError('mover_memory_s must be finite and positive')
        self._keep_search_memory = keep_search_memory
        self.mover_memory_s = mover_memory_s
        self._movers = None
        self.settings = GridSettings()
        self.bounds = None
        self._memory_grid = None
        self.session = None
        self.reset_sequence = None
        self.sequence = -1
        self.stamp = None
        self.current = None
        self._recent = ()
        self._hazard_cache = None
        self.boxes = ()
        self.loaded = False

    def cell_at(self, point):
        return tuple((math.floor(v / self.settings.resolution) for v in point))

    def ingest(self, data, now):
        if not isinstance(data, dict):
            raise ValueError('occupancy must be an object')
        if data.get('frame') != 'warehouse' or data.get('resolution') != 0.25:
            raise ValueError('unsupported occupancy frame or resolution')
        version = data.get('version', 1)
        if type(version) is not int or version not in (1, 2):
            raise ValueError('unsupported occupancy version')
        shape = data['shape']
        origin = data['origin']
        if (
            not isinstance(shape, list)
            or any(type(value) is not int for value in shape)
            or shape not in ([[32, 32, 24]] if version == 1 else
                             [[32, 32, 24], [48, 48, 24], [64, 64, 24]])
            or len(origin) != 3
            or any((type(v) is not int
            or abs(v) > 1000000 for v in origin))
        ):
            raise ValueError('invalid grid dimensions/origin')
        sequence, reset = (data['sequence'], data['reset_sequence'])
        stamp, session = (data['stamp'], data['session'])
        if (
            type(sequence) is not int
            or sequence < 0
            or type(reset) is not int
            or (reset < 0)
            or (not isinstance(session, str))
            or (not session)
            or (type(stamp) not in (int, float))
            or (not math.isfinite(stamp))
            or (not 0 <= now - stamp <= 0.5)
            or (type(data['loaded']) is not bool)
        ):
            raise ValueError('invalid occupancy identity or age')
        same_run = session == self.session and reset == self.reset_sequence
        if same_run and (sequence <= self.sequence or stamp < self.stamp):
            raise ValueError('out-of-order occupancy')
        count = math.prod(shape)
        if not isinstance(data['states'], str) or len(data['states']) != 4 * ((count + 2) // 3):
            raise ValueError('invalid occupancy payload length')
        raw = base64.b64decode(data['states'], validate=True)
        states = np.frombuffer(raw, dtype=np.uint8)
        if states.size != count or np.any(states > 2) or (version == 1 and np.any(states == 0)):
            raise ValueError('incomplete occupancy')
        velocity_indices, velocities, velocity_valid = (None, None, None)
        if version == 2:
            velocity_indices, velocities, velocity_valid = self._decode_velocities(data, shape, states)
        boxes = tuple((tuple(box['bounds']) for box in data['geometry']))
        if (
            not boxes
            or len(boxes) > 64
            or any((len(box) != 6
            or not all((type(v) in (int, float) and math.isfinite(v) for v in box))
            or any((box[i] >= box[i + 3] for i in range(3))) for box in boxes))
        ):
            raise ValueError('invalid assembly geometry')
        bounds = tuple(((v, v + n - 1) for v, n in zip(origin, shape)))
        if same_run and self.bounds is not None:
            union = tuple(((min(a, c), max(b, d)) for (a, b), (c, d) in zip(self.bounds, bounds)))
            if math.prod((hi - lo + 1 for lo, hi in union)) > 8000000:
                raise ValueError('occupancy memory bounds exceeded')
        grid = EvidenceGrid(bounds, states.reshape(shape).copy(), stamp,
                            velocity_indices, velocities, velocity_valid)
        if not same_run or self.boxes != boxes or self.loaded != data['loaded']:
            self._memory_grid = None
            self.bounds = None
            self._recent = ()
        self.session, self.reset_sequence = (session, reset)
        self.sequence, self.stamp = (sequence, stamp)
        self.boxes, self.loaded, self.current = (boxes, data['loaded'], grid)
        self._recent = tuple(snap for snap in self._recent if stamp - snap.stamp <= 0.6) + (grid,)
        self._hazard_cache = None
        if self.bounds is None:
            self.bounds = bounds
        else:
            self.bounds = tuple(((min(a, c), max(b, d)) for (a, b), (c, d) in zip(self.bounds, bounds)))

        if self._keep_search_memory:
            self._update_memory(grid, self.bounds)

    def _update_memory(self, grid, memory_bounds):
        # Keep the dense remembered view ready for search. Rebuilding it from
        # Python cell keys in the command loop costs ~95 ms on a course-sized map.
        # Publish a new immutable grid so readers retain a coherent old snapshot.
        memory_shape = tuple(hi - lo + 1 for lo, hi in memory_bounds)
        memory_states = np.zeros(memory_shape, dtype=np.uint8)
        observed_at = np.full(memory_shape, -np.inf)
        movers = np.zeros(memory_shape, dtype=np.bool_)

        def region(source_bounds):
            return tuple(slice(lo - base, hi - base + 1)
                         for (lo, hi), (base, _end) in zip(source_bounds, memory_bounds))

        if self._memory_grid is not None:
            old = region(self._memory_grid.bounds)
            memory_states[old] = self._memory_grid.states
            observed_at[old] = self._memory_grid.observed_at
            movers[old] = self._movers

        current = region(grid.bounds)
        seen = grid.states != 0
        np.copyto(memory_states[current], grid.states, where=seen)
        np.copyto(observed_at[current], grid.stamp, where=seen)

        # The wire carries velocities, not identities. Keep a known moving cell
        # transient through a pause until it is observed free or expires.
        movers[current][grid.states == 1] = False
        if grid.velocity_indices is not None:
            moving = np.any(grid.velocities != 0, axis=1)
            movers[current] |= moving[grid.velocity_indices]
        expired = movers & (observed_at <= grid.stamp - self.mover_memory_s)
        memory_states[expired] = 0
        movers[expired] = False
        self._movers = movers
        self._memory_grid = EvidenceGrid(memory_bounds, memory_states, grid.stamp, observed_at=observed_at)

    @staticmethod
    def _decode_velocities(data, shape, states):
        payload = data['velocity_indices']
        count = math.prod(shape)
        if not isinstance(payload, str) or len(payload) != 4 * ((2 * count + 2) // 3):
            raise ValueError('invalid velocity index payload length')
        indices = np.frombuffer(base64.b64decode(payload, validate=True), dtype='<u2')
        samples = data['velocities']
        if not isinstance(samples, list) or not 2 <= len(samples) <= 65535:
            raise ValueError('invalid velocity table')
        vectors, valid = [], []
        for sample in samples:
            if (not isinstance(sample, dict) or type(sample.get('valid')) is not bool
                    or any(type(sample.get(axis)) not in (int, float)
                           or not math.isfinite(sample[axis]) or abs(sample[axis]) > 1000
                           for axis in ('x', 'y', 'z'))):
                raise ValueError('invalid obstacle velocity')
            vector = [sample[axis] for axis in ('x', 'y', 'z')]
            if not sample['valid'] and any(vector):
                raise ValueError('unknown velocity must be zero')
            vectors.append(vector)
            valid.append(sample['valid'])
        if vectors[0] != [0, 0, 0] or not valid[0] or valid[1] or any(vectors[1]):
            raise ValueError('invalid reserved velocity entries')
        if indices.size != count or np.any(indices >= len(samples)):
            raise ValueError('invalid velocity reference')
        if np.any(indices[states != 2] != 0):
            raise ValueError('only occupied cells may reference velocity')
        if np.any(states == 0) and np.any(np.bincount(indices, minlength=len(samples))[2:] == 0):
            raise ValueError('occluded grid contains unused velocity samples')
        return (indices.reshape(shape).copy(), np.array(vectors, dtype=np.float32),
                np.array(valid, dtype=np.bool_))

    def fresh(self, now):
        return self.current is not None and 0 <= now - self.stamp <= self.settings.maximum_age

    @property
    def cells(self):
        """Materialize legacy dictionary access only when explicitly requested.

        Navigation uses immutable dense evidence. Avoid allocating 24,576 Python
        keys on every capture, which can stall command supply during collection.
        """
        return dict(self._memory_grid.items()) if self._memory_grid is not None else {}

    def snapshot(self, now):
        return [(cell, state, 0.0) for cell, state in self.cells.items()]

    def memory(self):
        return self._memory_grid

    def motion_hazard(self, z_low, z_high, sweep_cells=28):
        current = self.current
        if current is None or len(self._recent) < 2:
            return None
        key = (current, round(z_low, 3), round(z_high, 3), sweep_cells)
        cache = self._hazard_cache
        if cache is not None and cache[0] == key:
            return cache[1]
        result = None
        r = self.settings.resolution
        for prev in reversed(self._recent[:-1]):
            dt = current.stamp - prev.stamp
            if dt < 0.08:
                continue
            if dt > 0.35:
                break
            overlap = tuple((max(a[0], b[0]), min(a[1], b[1])) for a, b in zip(prev.bounds, current.bounds))
            lo_z = max(overlap[2][0], math.floor(z_low / r))
            hi_z = min(overlap[2][1], math.floor(z_high / r))
            overlap = (overlap[0], overlap[1], (lo_z, hi_z))
            if any(lo > hi for lo, hi in overlap):
                continue
            ps = tuple(slice(lo - p0, hi - p0 + 1) for (lo, hi), p0 in zip(overlap, prev.lower))
            cs = tuple(slice(lo - c0, hi - c0 + 1) for (lo, hi), c0 in zip(overlap, current.lower))
            p_st = prev.states[ps]
            c_st = current.states[cs]
            appeared = (p_st == 1) & (c_st == 2)
            if not np.any(appeared):
                continue
            still = (p_st == 2) & (c_st == 2)
            app_xy = np.any(appeared, axis=2)
            still_xy = np.any(still, axis=2)
            sp = np.pad(still_xy, 1, mode='constant', constant_values=False)
            nx_pos = int(np.count_nonzero(app_xy & sp[2:, 1:-1]))
            nx_neg = int(np.count_nonzero(app_xy & sp[:-2, 1:-1]))
            ny_pos = int(np.count_nonzero(app_xy & sp[1:-1, 2:]))
            ny_neg = int(np.count_nonzero(app_xy & sp[1:-1, :-2]))
            vx = nx_neg - nx_pos
            vy = ny_neg - ny_pos
            if vx != 0 or vy != 0:
                mag = math.hypot(vx, vy)
                app_coords = np.argwhere(app_xy) + np.array([overlap[0][0], overlap[1][0]], dtype=np.int32)
                result = (app_coords, vx / mag, vy / mag, sweep_cells)
                break
        self._hazard_cache = (key, result)
        return result


def apply_motion_hazard(grid, hazard, keep_clear=None, envelope=None, resolution=0.25):
    if grid is None or hazard is None:
        return grid
    app_coords, dx, dy, sweep_cells = hazard
    states = grid.states.copy()
    lo_x, lo_y = grid.lower[0], grid.lower[1]
    sx, sy = states.shape[0], states.shape[1]
    for k in range(1, sweep_cells + 1):
        px = np.rint(app_coords[:, 0] + dx * k).astype(np.int32) - lo_x
        py = np.rint(app_coords[:, 1] + dy * k).astype(np.int32) - lo_y
        ok = (px >= 0) & (px < sx) & (py >= 0) & (py < sy)
        if np.any(ok):
            states[px[ok], py[ok], :] = 2
    if keep_clear is not None and envelope is not None:
        eps = resolution * 1e-8
        x0 = max(0, math.floor((keep_clear[0] - envelope.half_x + eps) / resolution) - lo_x)
        x1 = min(sx, math.floor((keep_clear[0] + envelope.half_x - eps) / resolution) - lo_x + 1)
        y0 = max(0, math.floor((keep_clear[1] - envelope.half_y + eps) / resolution) - lo_y)
        y1 = min(sy, math.floor((keep_clear[1] + envelope.half_y - eps) / resolution) - lo_y + 1)
        if x0 < x1 and y0 < y1:
            states[x0:x1, y0:y1, :] = grid.states[x0:x1, y0:y1, :]
    return EvidenceGrid(grid.bounds, states, grid.stamp)
