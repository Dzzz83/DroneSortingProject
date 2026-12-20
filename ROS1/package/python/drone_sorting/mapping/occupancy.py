"""Validated ideal occupancy snapshots in ROS warehouse metres (Z up).

The rolling snapshot authorizes immediate motion. Static session memory is for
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

    def __init__(self, bounds, states, stamp, velocity_indices=None, velocities=None, velocity_valid=None):
        self.velocity_indices = velocity_indices
        self.velocities = velocities
        self.velocity_valid = velocity_valid
        for values in (velocity_indices, velocities, velocity_valid):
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

    def __init__(self):
        self.settings = GridSettings()
        self.bounds = None
        self._memory_grid = None
        self.session = None
        self.reset_sequence = None
        self.sequence = -1
        self.stamp = None
        self.current = None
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
        if states.size != count or not np.all((states == 1) | (states == 2)):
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
        self.session, self.reset_sequence = (session, reset)
        self.sequence, self.stamp = (sequence, stamp)
        self.boxes, self.loaded, self.current = (boxes, data['loaded'], grid)
        if self.bounds is None:
            self.bounds = bounds
        else:
            self.bounds = tuple(((min(a, c), max(b, d)) for (a, b), (c, d) in zip(self.bounds, bounds)))

        # Keep the dense remembered view ready for search. Rebuilding it from
        # Python cell keys in the command loop costs ~95 ms on a course-sized map.
        # Publish a new immutable grid so readers retain a coherent old snapshot.
        memory_bounds = self.bounds
        memory_shape = tuple(hi - lo + 1 for lo, hi in memory_bounds)
        memory_states = np.zeros(memory_shape, dtype=np.uint8)
        def region(source_bounds):
            return tuple(slice(lo - base, hi - base + 1)
                         for (lo, hi), (base, _end) in zip(source_bounds, memory_bounds))
        if self._memory_grid is not None:
            memory_states[region(self._memory_grid.bounds)] = self._memory_grid.states
        memory_states[region(bounds)] = grid.states
        self._memory_grid = EvidenceGrid(self.bounds, memory_states, stamp)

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
        if np.any(indices[states == 1] != 0):
            raise ValueError('free cells must have zero velocity')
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
