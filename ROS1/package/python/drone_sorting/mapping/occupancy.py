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

    def __init__(self, bounds, states, stamp):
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
        shape = data['shape']
        origin = data['origin']
        if (
            shape != [32, 32, 24]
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
        if not isinstance(data['states'], str) or len(data['states']) != 32768:
            raise ValueError('invalid occupancy payload length')
        raw = base64.b64decode(data['states'], validate=True)
        states = np.frombuffer(raw, dtype=np.uint8)
        if states.size != 32 * 32 * 24 or not np.all((states == 1) | (states == 2)):
            raise ValueError('incomplete occupancy')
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
        grid = EvidenceGrid(bounds, states.reshape(shape).copy(), stamp)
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
