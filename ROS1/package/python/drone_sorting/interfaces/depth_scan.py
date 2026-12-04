"""Explicit view requests for coordinated depth scans; no movement authority."""
from dataclasses import asdict, dataclass
import json
import math

import numpy as np
import rospy
from std_msgs.msg import Header

DIRECTIONS = ((0., 1., 0.), (1., 0., 0.), (0., -1., 0.),
              (-1., 0., 0.), (0., 0., 1.), (0., 0., -1.))
VIEW_COUNT = 24


def _integer(value, lower=0, upper=2147483647):
    if type(value) is not int or not lower <= value <= upper:
        raise ValueError('invalid_scan_identity')
    return value


@dataclass(frozen=True)
class DepthViewRequest:
    session: str
    session_started_ms: int
    reset_sequence: int
    request_number: int
    view_index: int

    def __post_init__(self):
        if (not isinstance(self.session, str) or len(self.session) != 32
                or any(c not in '0123456789abcdef' for c in self.session)):
            raise ValueError('invalid_scan_session')
        _integer(self.session_started_ms, 1, 2**63-1)
        _integer(self.reset_sequence)
        _integer(self.request_number)
        _integer(self.view_index, 0, VIEW_COUNT-1)

    @classmethod
    def from_dict(cls, data):
        try:
            return cls(**data)
        except (TypeError, KeyError) as error:
            raise ValueError('invalid_view_request') from error

    def encode(self):
        return json.dumps(asdict(self), separators=(',', ':'))

    @property
    def direction(self):
        return DIRECTIONS[self.view_index % 6]

    @property
    def pixel_offset(self):
        return (self.view_index // 12) * 4

    def validate_observation(self, observation):
        from drone_sorting.perception.camera_geometry import transform_point
        forward = transform_point((0, 0, 1), (0, 0, 0), observation.quaternion)
        if math.dist(forward, self.direction) > .001:
            raise ValueError('scan_direction_mismatch')
        x, y, z = self.direction
        offset = ((1.25, 0., 0.) if abs(z) > .99 else
                  (-1.25*(y+x), 1.25*(x-y), -1.25*z))
        corner = (self.view_index // 6) % 2 != 0
        mount = tuple(root + shift for root, shift in zip(
            observation.drone_position, (0., 0., -.5)))
        if corner:
            mount = tuple(a+b for a, b in zip(mount, offset))
        if math.dist(observation.position, mount) > .001:
            raise ValueError('scan_mount_mismatch')
        # No metadata claim may turn another ray grid into this requested view.
        measured = ~np.isnan(observation.depth)
        measured[self.pixel_offset::8, self.pixel_offset::8] = False
        if measured.any():
            raise ValueError('scan_pixel_grid_mismatch')


@dataclass(frozen=True)
class DepthViewCapture:
    header: Header
    request: DepthViewRequest

    @classmethod
    def decode(cls, payload):
        try:
            data = json.loads(payload)
            request = DepthViewRequest.from_dict(data['request'])
            sequence = _integer(data['capture_sequence'], 0, 2**32-1)
            seconds = _integer(data['seconds'], 0, 2**32-1)
            nanoseconds = _integer(data['nanoseconds'], 0, 999999999)
            header = Header(seq=sequence, stamp=rospy.Time(seconds, nanoseconds),
                            frame_id='forward_camera_optical')
            return cls(header, request)
        except (KeyError, TypeError, OverflowError) as error:
            raise ValueError('invalid_view_capture') from error
