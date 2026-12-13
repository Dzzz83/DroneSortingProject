"""Validated offline study observations; never movement admission or production input."""
from dataclasses import dataclass
import math
import re

import numpy as np

from drone_sorting.mapping.observations import RayObservation, rotate, vector


def _integer(value, minimum, maximum):
    return type(value) is int and minimum <= value <= maximum


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _identifier(value):
    return isinstance(value, str) and re.fullmatch(r'[a-z0-9_-]{1,64}', value) is not None


def _pose_vector(data, names='xyz'):
    values = vector(data, names)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('nonfinite_study_pose')
    if names == 'xyzw' and abs(np.linalg.norm(values)-1) > .001:
        raise ValueError('invalid_study_quaternion')
    return values


def validate_configuration(configuration):
    """Freeze the declared identities and ideal calibration, not device capabilities."""
    if configuration.get('schema_version') != 1 or not _identifier(configuration.get('id')):
        raise ValueError('invalid_study_configuration')
    sources = configuration.get('sources')
    if not isinstance(sources, list) or not 1 <= len(sources) <= 16:
        raise ValueError('invalid_study_sources')
    heads = {}
    for head in sources:
        name, kind = head.get('id'), head.get('kind')
        if (not _identifier(name) or name in heads or kind not in ('camera', 'lidar', 'tof')
                or type(head.get('required')) is not bool):
            raise ValueError('invalid_study_source_identity')
        housing = head.get('housing_model')
        if (housing not in (None, '', 'rear_box_v1', 'below_aperture_box_v1')
                or (housing == 'below_aperture_box_v1' and kind != 'lidar')):
            raise ValueError('invalid_study_housing_model')
        width, height = head.get('width'), head.get('height')
        if (not _integer(width, 1, 1000000) or not _integer(height, 1, 1000000)
                or width*height > 1000000):
            raise ValueError('invalid_study_dimensions')
        fields = ('horizontal_fov_degrees', 'vertical_fov_degrees', 'minimum_range',
                  'maximum_range', 'interval_seconds')
        if any(not _finite(head.get(key)) for key in fields):
            raise ValueError('invalid_study_calibration')
        mass = head.get('mass_kg', 0)
        if not _finite(mass) or mass < 0:
            raise ValueError('invalid_study_sensor_mass')
        horizontal, vertical = head['horizontal_fov_degrees'], head['vertical_fov_degrees']
        if (not 0 < horizontal <= (360 if kind == 'lidar' else 170)
                or not 0 < vertical < 170 or not 0 < head['minimum_range'] < head['maximum_range']
                or head['interval_seconds'] < .02):
            raise ValueError('invalid_study_calibration')
        _pose_vector(head['mount_position'])
        _pose_vector(head['mount_rotation'], 'xyzw')
        if kind == 'camera':
            expected = math.degrees(2*math.atan(math.tan(math.radians(horizontal/2))*height/width))
            if abs(expected-vertical) > .001:
                raise ValueError('inconsistent_study_camera_fov')
        heads[name] = head
    if not any(head['required'] for head in heads.values()):
        raise ValueError('no_required_study_sources')
    return heads


def beam_directions(head):
    """Optical-frame zone centres; no angular support or filled cones."""
    x = ((np.arange(head['width'])+.5)/head['width']*2-1)[None, :]
    y = ((np.arange(head['height'])+.5)/head['height']*2-1)[:, None]
    horizontal = math.radians(head['horizontal_fov_degrees']/2)
    vertical = math.radians(head['vertical_fov_degrees']/2)
    if head['kind'] == 'lidar':
        azimuth, elevation = x*horizontal, -y*vertical
        components = np.broadcast_arrays(np.sin(azimuth)*np.cos(elevation),
                                         -np.sin(elevation), np.cos(azimuth)*np.cos(elevation))
    else:
        components = np.broadcast_arrays(x*math.tan(horizontal), y*math.tan(vertical), np.ones_like(x+y))
    directions = np.stack(components, axis=-1).reshape(-1, 3)
    return directions/np.linalg.norm(directions, axis=1)[:, None]


def _self_bounds(record):
    geometry = record['self_geometry']
    stamp = geometry['seconds'] + geometry['nanoseconds']/1e9
    if (geometry['session'] != record['session'] or geometry['reset_sequence'] != record['reset_sequence']
            or abs(stamp-record['acquired_utc_s']) > 1e-6):
        raise ValueError('study_self_geometry_identity')
    low = np.array([_pose_vector(box) for box in geometry['self_min']])
    high = np.array([_pose_vector(box) for box in geometry['self_max']])
    if low.shape != high.shape or low.ndim != 2 or low.shape[1] != 3 or not 1 <= len(low) <= 512 or (low > high).any():
        raise ValueError('invalid_study_self_geometry')
    return low, high


def decode_capture(configuration, record, samples, states, now, maximum_age, session, reset_sequence, stride=4):
    """Reject wrong pose/calibration/run/age before returning measured world-space rays."""
    heads = validate_configuration(configuration)
    name = record.get('source')
    if name not in heads:
        raise ValueError('undeclared_study_source')
    head = heads[name]
    stamp = record.get('acquired_utc_s')
    if (not _finite(now) or not _finite(maximum_age) or maximum_age <= 0 or not _finite(stamp)
            or not 0 <= now-stamp <= maximum_age):
        raise ValueError('stale_or_future_study_capture')
    if (record.get('schema_version') != 1 or record.get('configuration') != configuration['id']
            or record.get('session') != session or record.get('reset_sequence') != reset_sequence
            or not isinstance(session, str) or not session or not _integer(reset_sequence, 0, 2147483647)
            or record.get('frame') != 'study_'+name+'_optical' or record.get('kind') != head['kind']
            or record.get('health') != 'ok' or type(record.get('loaded')) is not bool
            or not _integer(record.get('sequence'), 0, 2147483647)
            or (record.get('width'), record.get('height')) != (head['width'], head['height'])
            or not _finite(record.get('simulation_time_s')) or record['simulation_time_s'] < 0
            or not _finite(record.get('capture_ms')) or record['capture_ms'] < 0):
        raise ValueError('invalid_study_capture_identity')
    position, root = _pose_vector(record['position']), _pose_vector(record['root'])
    rotation = _pose_vector(record['rotation'], 'xyzw')
    body = _pose_vector(record['body_rotation'], 'xyzw')
    # Unity root-local -> body FLU (-z,x,y); optical -> Unity sensor-local (x,-y,z).
    unity_to_body = np.array(((0, 0, -1), (1, 0, 0), (0, 1, 0)))
    local_position = unity_to_body @ np.array(_pose_vector(head['mount_position']))
    expected_position = np.asarray(root)+rotate([local_position], body)[0]
    mount = _pose_vector(head['mount_rotation'], 'xyzw')
    local_axes = rotate(np.diag((1, -1, 1)), mount) @ unity_to_body.T
    expected_axes = rotate(local_axes, body)
    if (not np.allclose(position, expected_position, atol=.002, rtol=0)
            or not np.allclose(rotate(np.eye(3), rotation), expected_axes, atol=.001, rtol=0)):
        raise ValueError('study_mount_mismatch')
    low, high = _self_bounds(record)
    values = np.asarray(samples, dtype=float).reshape(-1)
    if len(values) != head['width']*head['height']:
        raise ValueError('study_sample_count')
    if head['kind'] == 'camera':
        if states is not None or not _integer(stride, 1, max(head['width'], head['height'])):
            raise ValueError('invalid_study_camera_sampling')
        focal = head['height']/(2*math.tan(math.radians(head['vertical_fov_degrees']/2)))
        intrinsics = (focal, 0, (head['width']-1)/2, 0, focal, (head['height']-1)/2, 0, 0, 1)
        if not np.allclose(record['intrinsics'], intrinsics, atol=.001, rtol=0):
            raise ValueError('study_lens_mismatch')
        finite = values[np.isfinite(values)]
        if np.isinf(values).any() or (finite < head['minimum_range']-1e-5).any() or (finite > head['maximum_range']+1e-5).any():
            raise ValueError('invalid_study_camera_depth')
        # The production DepthObservation enforces its fixed 0.2–15 m sensor
        # contract. Study heads use their own validated range and original lens.
        rows, columns = np.mgrid[0:head['height']:stride, 0:head['width']:stride]
        depth = values.reshape(head['height'], head['width'])[::stride, ::stride]
        valid = np.isfinite(depth)
        z = depth[valid]
        optical = np.column_stack(((columns[valid]-intrinsics[2])*z/focal,
                                   (rows[valid]-intrinsics[5])*z/focal, z))
        points = rotate(optical, rotation)+position
        hits = np.ones(len(points), dtype=bool)
        ranges = np.linalg.norm(points-position, axis=1)
        clear = np.zeros(len(points), dtype=bool)
        # Distant floor/wall endpoints cannot be self returns. Test the same
        # inclusive boxes only within their enclosing region; keep every ray.
        candidates = np.flatnonzero(((points >= low.min(axis=0)-.002)
                                     & (points <= high.max(axis=0)+.002)).all(axis=1))
        candidate_points = points[candidates]
        self_returns = np.zeros(len(candidates), dtype=bool)
        for minimum, maximum in zip(low, high):
            self_returns |= ((candidate_points >= minimum-.002) & (candidate_points <= maximum+.002)).all(axis=1)
        hits[candidates] &= ~self_returns
    else:
        status = np.asarray(states)
        if (status.shape != values.shape or not np.isin(status, (0, 1, 2, 3)).all()
                or not np.isfinite(values).all() or ((status == 0) & (values != 0)).any()):
            raise ValueError('invalid_study_range_states')
        valid = status != 0
        ranges, status = values[valid], status[valid]
        if ((ranges < head['minimum_range']-1e-5).any() or (ranges > head['maximum_range']+1e-5).any()
                or ((status == 2) & (np.abs(ranges-head['maximum_range']) > .001)).any()):
            raise ValueError('invalid_study_range')
        points = rotate(beam_directions(head)[valid]*ranges[:, None], rotation)+position
        hits, clear = status == 1, status == 2
    return RayObservation(stamp, position, rotation, root, points, ranges, hits, clear)


@dataclass(frozen=True)
class SourceState:
    sequence: int
    stamp: float
    loaded: bool


class CaptureReadiness:
    """Per-run source ordering/age only. No map, swept clearance or motion permission."""
    def __init__(self, configuration, session, reset_sequence):
        self.heads = validate_configuration(configuration)
        self.configuration = configuration
        self.session = session
        self.reset_sequence = reset_sequence
        self.latest = {}
        self.unhealthy = set()

    def accept(self, record, samples, states, now, maximum_age, *, camera_stride=4):
        name = record.get('source')
        # Keep a failed required source unhealthy until a newer valid capture repairs it.
        try:
            observation = decode_capture(self.configuration, record, samples, states, now,
                                         maximum_age, self.session, self.reset_sequence, stride=camera_stride)
            previous = self.latest.get(name)
            if previous and (record['sequence'] <= previous.sequence or observation.stamp <= previous.stamp):
                raise ValueError('reordered_study_capture')
        except (ValueError, KeyError, TypeError):
            if name in self.heads:
                self.unhealthy.add(name)
            raise
        self.latest[name] = SourceState(record['sequence'], observation.stamp, record['loaded'])
        self.unhealthy.discard(name)
        return observation

    def oldest_required_stamp(self, now, maximum_age, loaded):
        if not _finite(now) or not _finite(maximum_age) or maximum_age <= 0:
            return None
        required = [name for name, head in self.heads.items() if head['required']]
        if any(name not in self.latest or name in self.unhealthy for name in required):
            return None
        sources = [self.latest[name] for name in required]
        if any(source.loaded != loaded or not 0 <= now-source.stamp <= maximum_age for source in sources):
            return None
        return min(source.stamp for source in sources)
