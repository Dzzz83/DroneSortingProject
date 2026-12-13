"""Fixed-heading warehouse sweeps. Positions use ROS X/Y horizontal, Z up."""
import itertools
import math

import numpy as np

from drone_sorting.control.axial_motion import axial_direction
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.mapping.observations import rotate


def expanded_boxes(shape, rotation):
    expected = {'aircraft', 'gripper', 'package'} if shape.loaded else {'aircraft', 'gripper'}
    if {box.name for box in shape.boxes} != expected or len(shape.boxes) != len(expected):
        raise ValueError('Incomplete warehouse geometry')
    axes = rotate(np.eye(3), rotation)
    if not np.allclose(axes[2], [0, 0, 1], atol=1e-6):
        raise ValueError('Kinematic flight requires a level aircraft')
    boxes = []
    for box in shape.boxes:
        corners = box.corners @ axes
        boxes.append((corners.min(axis=0)-.25, corners.max(axis=0)+.25))
    return boxes


class KinematicClearance:
    """One snapshot and one verified current pose. Discard after any displacement."""

    def __init__(self, local, evidence, shape, position, rotation):
        self.boxes = expanded_boxes(shape, rotation)
        low = np.min([box[0] for box in self.boxes], axis=0)
        high = np.max([box[1] for box in self.boxes], axis=0)
        self.envelope = VehicleEnvelope(max(-low[0], high[0]), max(-low[1], high[1]), -low[2], high[2])
        # The query mask may skip unknown cells fully inside a checked current
        # box. Never modify map evidence or skip an occupied return.
        cells = list(LocalPlanner(local, self.envelope).envelope_cells(position))
        interior = shape.interior_cells(cells, position, rotation, local.settings.resolution)
        self.interior = interior
        self.grid = ObservedClearance(local, self.envelope, evidence, reserved=interior)

    def blockers(self, position, evidence):
        """Return exposed unknown or occupied cells at the current pose for diagnostics."""
        cells = set()
        r = self.grid.resolution
        for low, high in self.boxes:
            axes = [range(math.floor((p+lo)/r), math.ceil((p+hi)/r))
                    for p, lo, hi in zip(position, low, high)]
            cells.update(itertools.product(*axes))
        unknown, occupied = [], []
        for cell in sorted(cells):
            state = evidence.get(cell)
            if state == 'occupied':
                occupied.append(cell)
            elif state is None and cell not in self.interior:
                unknown.append(cell)
        return dict(unknown=len(unknown), occupied=len(occupied),
                    unknown_sample=unknown[:10], occupied_sample=occupied[:10])

    def volume_free(self, position):
        return self.sweep_free(position, position)

    def sweep_free(self, start, end):
        # The enclosing prism is exact on axial legs and conservative on diagonals.
        for low, high in self.boxes:
            limits = tuple((min(a, b)+lo, max(a, b)+hi)
                           for a, b, lo, hi in zip(start, end, low, high))
            if not self.grid.box_free(limits):
                return False
        return True


def screen_first_step(local, evidence, shape, position, rotation, goal, origin=None):
    """Screen the first 10 cm toward the live mission goal without issuing an approval."""
    if goal is None or not all(math.isfinite(v) for v in goal):
        return {'reason': 'waiting_for_goal'}
    origin = position if origin is None else origin
    distance = math.dist(origin, goal)
    fraction = .1/max(.1, distance)
    end = tuple(a+(b-a)*fraction for a, b in zip(origin, goal))
    clearance = KinematicClearance(local, evidence, shape, position, rotation)
    planner = LocalPlanner(local, clearance.envelope, allow_vertical=True)
    result = planner.plan(origin, end, evidence.stamp, evidence, clearance)
    screen: dict = dict(reason=result.reason, goal=end, direct_clear=clearance.sweep_free(origin, end))
    if not clearance.volume_free(position):
        screen['blockers'] = clearance.blockers(position, evidence)
    return screen


def subtract_box(volume, covered):
    """Peel disjoint slabs off the intersection, before any voxel rounding."""
    core = list(volume)
    for axis, (left, right) in enumerate(covered):
        low, high = core[axis]
        if high <= left or low >= right:
            yield tuple(core)
            return
        if low < left:
            slab = core.copy()
            slab[axis] = (low, left)
            yield tuple(slab)
        if high > right:
            slab = core.copy()
            slab[axis] = (right, high)
            yield tuple(slab)
        core[axis] = (max(low, left), min(high, right))


def uncovered(volume, validated):
    pieces = [volume]
    for box in validated:
        pieces = [part for piece in pieces for part in subtract_box(piece, box)]
    return pieces


def _limits(box, start, end):
    low, high = box
    return tuple((min(a, b)+lo, max(a, b)+hi)
                 for a, b, lo, hi in zip(start, end, low, high))


def _blocking_cells(evidence, resolution, volume, occupied_only):
    """Slice the immutable snapshot. Out-of-map portions have no free evidence."""
    ranges = [(math.floor(low/resolution), math.ceil(high/resolution))
              for low, high in volume]
    if evidence.bounds is None:
        return [] if occupied_only else [tuple(low for low, _ in ranges)]
    slices = []
    origin = []
    for (low, high), (first, last) in zip(ranges, evidence.bounds):
        if not occupied_only and (low < first or high > last+1):
            return [tuple(b-1 if b > limit+1 else a
                          for (a, b), (_, limit) in zip(ranges, evidence.bounds))]
        if low > last or high <= first:
            return []
        origin.append(max(low, first))
        slices.append(slice(max(0, low-first), min(high, last+1)-first))
    states = evidence.states[tuple(slices)]
    blocked = states == 2 if occupied_only else states != 1
    return (np.argwhere(blocked)[:10] + origin).tolist()


class DirectionalClearance:
    """Query a single stopping sweep. Callers own pose and feedback validation."""

    def __init__(self, local, evidence, shape, position, rotation):
        self.position = tuple(position)
        self.evidence = evidence
        self.resolution = local.settings.resolution
        self.names = [box.name for box in shape.boxes]
        self.boxes = expanded_boxes(shape, rotation)
        self.current = [_limits(box, position, position) for box in self.boxes]
        # Only a cardinal attitude makes the world bounds exact physical solids.
        axes = rotate(np.eye(3), rotation)
        if not np.allclose(axes, np.rint(axes), atol=1e-6, rtol=0):
            raise ValueError('Surround course requires the saved cardinal heading')
        self.solids = []
        for part in shape.boxes:
            corners = part.corners @ np.rint(axes)
            self.solids.append(_limits((corners.min(0), corners.max(0)), position, position))

    def check(self, end, *, validated=False) -> dict:
        """Use validated=True only for the complete confirmed current envelope."""
        axis = axial_direction(self.position, end)
        if axis is None:
            return dict(reason='invalid_axis', direct_clear=False)
        sweep = [_limits(box, self.position, end) for box in self.boxes]
        result: dict = dict(axis=axis, goal=tuple(end), direct_clear=False)
        for name, volume in zip(self.names, sweep):
            cells = _blocking_cells(self.evidence, self.resolution, volume, True)
            if cells:
                return dict(result, reason='occupied', box=name, interval=volume, cells=cells)
        if not validated:
            for name, volume in zip(self.names, self.current):
                for piece in uncovered(volume, self.solids):
                    cells = _blocking_cells(self.evidence, self.resolution, piece, False)
                    if cells:
                        return dict(result, reason='initial_unknown', box=name, interval=piece, cells=cells)
        for name, volume in zip(self.names, sweep):
            for piece in uncovered(volume, self.current):
                cells = _blocking_cells(self.evidence, self.resolution, piece, False)
                if cells:
                    return dict(result, reason='leading_unknown', box=name, interval=piece, cells=cells)
        result.update(reason='observed_route', direct_clear=True)
        return result

    def access_step(self, end):
        """Shorten an unknown leading slab without crossing its first voxel face."""
        result = self.check(end, validated=True)
        if result['reason'] != 'leading_unknown':
            return result
        axis = abs(result['axis']) - 1
        clear = list(self.position)
        blocked = end[axis]
        # Binary search on representable Unity poses. An axial sweep only grows
        # with distance, so the accepted prefix is contiguous.
        while abs(blocked - clear[axis]) > .0001:
            candidate = clear.copy()
            candidate[axis] = float(np.float32((clear[axis]+blocked)/2))
            if candidate[axis] in (clear[axis], blocked):
                break
            if self.check(candidate, validated=True)['direct_clear']:
                clear = candidate
            else:
                blocked = candidate[axis]
        if math.dist(self.position, clear) < .0001:
            return result
        return dict(self.check(clear, validated=True), shortened_for=result['cells'])


class FirstStopClearance:
    """One immutable setup. Only Unity feedback advances coverage on the trial line."""

    def __init__(self, session, reset, shape, origin, *, second_stop=False, access=False):
        self.session = session
        self.reset = reset
        self.shape = shape
        self.origin = origin
        self.rotation = None
        self.target = None
        self.second_stop = second_stop
        self.access = access
        self.limit = 5. if access else .1
        self.invalidate()

    def invalidate(self):
        self.confirmed = None
        self.authorized_end = None
        self.last_stamp = None
        self.sequence = -1
        self.stopped_since = None

    def _feedback(self, status, now):
        if (status['session'] != self.session or status['reset_sequence'] != self.reset
                or status['sequence'] < self.sequence or status['stop_reason'] not in
                ('initial', 'requested_stop', '', 'segment_expired', 'sequence_or_connector_mismatch',
                 'invalid_segment', 'surround_queue_limit')):
            raise ValueError('untrusted_feedback')
        stamp = status['stamp_ms']/1000.
        if not 0 <= now-stamp <= .5:
            raise ValueError('stale_feedback')
        if self.last_stamp is not None and not 0 <= stamp-self.last_stamp <= .5:
            raise ValueError('feedback_gap')
        position = tuple(status['position'][key] for key in 'xyz')
        displacement = math.dist(self.origin, position)
        if (not math.isclose(displacement, status['applied_distance'], abs_tol=1e-5)
                or displacement > self.limit + .00001):
            raise ValueError('inconsistent_displacement')
        if self.confirmed is None:
            if (status['stopped'] is not True or status['queued_segments'] != 0
                    or status['stop_reason'] not in ('initial', 'requested_stop')):
                raise ValueError('waiting_for_stop')
        elif position != self.confirmed:
            if self.authorized_end is None or not all(
                    min(a, b) <= p <= max(a, b)
                    for p, a, b in zip(position, self.confirmed, self.authorized_end)):
                raise ValueError('unapproved_displacement')
        self.last_stamp = stamp
        self.sequence = status['sequence']
        return position

    def screen(self, local, evidence, rotation, goal, feedback, now, sources_ready):
        try:
            position = self._feedback(feedback, now)
            if self.rotation is None:
                self.rotation = tuple(rotation)
            if self.rotation != tuple(rotation):
                raise ValueError('heading_changed')
            query = DirectionalClearance(local, evidence, self.shape, position, rotation)
        except (ValueError, TypeError, KeyError, OverflowError):
            self.invalidate()
            return dict(reason='invalid_feedback_or_geometry', direct_clear=False)

        # A checked axial sweep contains the entire envelope at every intermediate
        # pose. Retain only the envelope at the actually reported position.
        current = query.check(position, validated=self.confirmed is not None)
        if not current['direct_clear']:
            self.invalidate()
            return current
        if not sources_ready:
            if self.authorized_end is not None and query.check(self.authorized_end, validated=True)['reason'] == 'occupied':
                self.invalidate()
            return dict(reason='stale_sources', direct_clear=False)
        self.confirmed = position
        if goal is None:
            return dict(reason='waiting_for_goal', direct_clear=False)
        axis = axial_direction(self.origin, goal)
        if not axis:
            return dict(reason='invalid_axis', direct_clear=False)
        if self.target is None:
            self.target = tuple(goal)
        if tuple(goal) != self.target:
            return dict(reason='changed_leg', direct_clear=False)
        if self.second_stop and self.limit == .1:
            at_stop = (feedback['stopped'] is True and feedback['queued_segments'] == 0
                       and feedback['stop_reason'] == 'requested_stop'
                       and abs(math.dist(self.origin, position)-.1) < .0001)
            if not at_stop:
                self.stopped_since = None
            elif self.stopped_since is None:
                self.stopped_since = self.last_stamp
            elif self.last_stamp - self.stopped_since >= 7.:
                self.limit = .2
        # A rolling access approval covers the queue and braking through the
        # next 10 cm, never the unobserved remainder of the mission goal.
        distance = self.limit
        if self.access:
            distance = min(distance, math.dist(self.origin, position)+.1)
        scale = distance/max(distance, math.dist(self.origin, goal))
        end = tuple(float(np.float32(a+(b-a)*scale)) for a, b in zip(self.origin, goal))
        if axial_direction(position, end) not in (axis, 0):
            return dict(reason='changed_leg', direct_clear=False)
        result = query.access_step(end) if self.access else query.check(end, validated=True)
        if result['reason'] == 'occupied':
            self.invalidate()
        elif result['direct_clear']:
            self.authorized_end = result['goal']
        return result
