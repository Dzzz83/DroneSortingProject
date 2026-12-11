"""Fixed LiDAR and package-camera acquisition adapters; no movement authority."""
from dataclasses import dataclass
from typing import Optional, Union
from collections import OrderedDict
from functools import lru_cache
import json
import math
import threading
import time

import message_filters
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Bool, Header, String

from drone_sorting.interfaces import ros_topics as topics
from drone_sorting.mapping.depth_map import DepthObservation
from drone_sorting.mapping.observations import RayObservation, rotate, vector


@dataclass(frozen=True)
class CaptureMetadata:
    header: Header
    data: dict


@lru_cache(maxsize=4)
def lidar_directions(sector):
    """Immutable calibration for one of the four declared beam sectors."""
    elevations = np.linspace(-math.pi/4, math.pi/4, 32)[:, None]
    azimuths = (sector*128+np.arange(128))[None, :]*2*math.pi/512
    directions = np.stack(np.broadcast_arrays(np.cos(elevations)*np.cos(azimuths),
        np.cos(elevations)*np.sin(azimuths), np.sin(elevations)), axis=-1).reshape(-1, 3)
    directions.setflags(write=False)
    return directions

def decode_lidar(cloud, metadata, now, maximum_age, session, reset_sequence):
    stamp = cloud.header.stamp.to_sec()
    if not 0 <= now-stamp <= maximum_age:
        raise ValueError('stale_or_future_lidar')
    if (metadata['session'] != session or metadata['reset_sequence'] != reset_sequence
            or metadata['source'] != 'fixed_lidar'):
        raise ValueError('lidar_run_mismatch')
    if (metadata['seconds'], metadata['nanoseconds']) != (cloud.header.stamp.secs, cloud.header.stamp.nsecs):
        raise ValueError('lidar_stamp_mismatch')
    expected_fields = [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1), ('return_state', 12, 2, 1)]
    if (cloud.header.frame_id != 'lidar_link' or cloud.height != 32 or cloud.width != 128
            or cloud.point_step != 16 or cloud.row_step != 2048 or len(cloud.data) != 65536
            or [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields] != expected_fields
            or metadata['channels'] != 32 or metadata['columns'] != 512
            or not math.isclose(metadata['minimum_range'], .3, abs_tol=1e-6)
            or metadata['maximum_range'] != 15
            or type(metadata['sector']) is not int or not 0 <= metadata['sector'] < 4):
        raise ValueError('invalid_lidar_layout_or_profile')
    position, root = vector(metadata['position']), vector(metadata['root'])
    rotation = vector(metadata['rotation'], 'xyzw')
    body = vector(metadata['body_rotation'], 'xyzw')
    expected = np.asarray(root)+rotate([(0, 0, .85)], body)[0]
    if (not all(math.isfinite(v) for v in (*position, *root))
            or np.linalg.norm(np.asarray(position)-expected) > .001
            or not np.allclose(rotate(np.eye(3), rotation), rotate(np.eye(3), body), atol=.001)):
        raise ValueError('lidar_mount_mismatch')
    endian = '>' if cloud.is_bigendian else '<'
    records = np.frombuffer(bytes(cloud.data), dtype=np.dtype({
        'names': ['point', 'state'], 'formats': [(endian+'f4', 3), 'u1'],
        'offsets': [0, 12], 'itemsize': 16}))
    points, states = records['point'].astype(float), records['state']
    if (states > 3).any():
        raise ValueError('invalid_lidar_return_state')
    valid = states != 0
    points, states = points[valid], states[valid]
    ranges = np.linalg.norm(points, axis=1)
    if (not np.isfinite(points).all() or (ranges < .2999).any() or (ranges > 15.001).any()
            or ((states == 2) & (np.abs(ranges-15) > .001)).any()):
        raise ValueError('invalid_lidar_range')
    directions = lidar_directions(metadata['sector'])
    if not np.allclose(points, directions[valid]*ranges[:, None], atol=.002):
        raise ValueError('lidar_beam_mismatch')
    return RayObservation(stamp, position, rotation, root,
        rotate(points, rotation)+position, ranges, states == 1, states == 2)


def decode_package_depth(depth, info, camera, drone, now, maximum_age, self_geometry=None, timings=None):
    if (any(message.header.stamp != depth.header.stamp for message in (info, camera, drone))
            or depth.header.frame_id != 'package_camera_optical'
            or info.header.frame_id != depth.header.frame_id
            or camera.header.frame_id != 'warehouse' or drone.header.frame_id != 'warehouse'
            or not 0 <= now-depth.header.stamp.to_sec() <= maximum_age):
        raise ValueError('invalid_package_depth_identity_or_age')
    sampling = 1 if (depth.width, depth.height) == (800, 600) else 4
    if (depth.encoding != '32FC1' or (depth.width, depth.height) not in ((800, 600), (200, 150))
            or depth.is_bigendian not in (0, 1) or depth.step != depth.width*4
            or len(depth.data) != depth.step*depth.height
            or (info.width, info.height) != (depth.width, depth.height)
            or info.distortion_model != 'plumb_bob' or any(info.D)):
        raise ValueError('invalid_package_depth_layout')
    p, q = camera.pose.position, camera.pose.orientation
    b, r = drone.pose.position, drone.pose.orientation
    root, body = (b.x, b.y, b.z), (r.x, r.y, r.z, r.w)
    position = (p.x, p.y, p.z)
    # Body FLU axes correspond to Unity -Z, +X, +Y.
    expected = np.asarray(root)+rotate([(.60, 0, -.55)], body)[0]
    if np.linalg.norm(np.asarray(position)-expected) > .001:
        raise ValueError('package_mount_mismatch')
    tilt = math.radians(55)
    expected_axes = rotate([(0, 1, 0), (math.sin(tilt), 0, -math.cos(tilt)),
                            (-math.cos(tilt), 0, -math.sin(tilt))], body)
    if not np.allclose(rotate(np.eye(3), (q.x, q.y, q.z, q.w)), expected_axes, atol=.001):
        raise ValueError('package_mount_rotation_mismatch')
    focal = 600/(2*math.tan(tilt))
    if not np.allclose(info.K, (focal/sampling, 0, 399.5/sampling, 0, focal/sampling, 299.5/sampling, 0, 0, 1), atol=.001):
        raise ValueError('package_lens_mismatch')
    image = np.frombuffer(bytes(depth.data), dtype=('>' if depth.is_bigendian else '<')+'f4')
    # Package stream has no declared clear-range returns; infinities are invalid.
    if np.isinf(image).any():
        raise ValueError('undeclared_package_clear_range')
    observation = DepthObservation(depth.header.stamp.to_sec(), image.reshape(depth.height, depth.width),
        tuple(info.K), position, (q.x, q.y, q.z, q.w), root)
    if self_geometry is None and sampling == 1:
        return observation
    decode_finished = time.perf_counter()
    points, _, hits = observation.sampled_rays(4//sampling, False)
    ranges = np.linalg.norm(points-np.asarray(position), axis=1)
    if self_geometry is None:
        return RayObservation(observation.stamp, position, observation.quaternion, root,
                              points, ranges, hits, np.zeros(len(points), dtype=bool))
    if (self_geometry['seconds'], self_geometry['nanoseconds']) != (depth.header.stamp.secs, depth.header.stamp.nsecs):
        raise ValueError('self_geometry_stamp_mismatch')
    minimum = np.array([vector(box) for box in self_geometry['self_min']])
    maximum = np.array([vector(box) for box in self_geometry['self_max']])
    if (minimum.shape != maximum.shape or minimum.ndim != 2 or minimum.shape[1] != 3
            or len(minimum) > 512 or not np.isfinite(minimum).all()
            or not np.isfinite(maximum).all() or (minimum > maximum).any()):
        raise ValueError('invalid_self_geometry')
    # Most endpoints are on distant floor/walls. Restrict exact per-box tests to
    # the enclosing self region first; this changes no endpoint classification.
    candidates = np.flatnonzero(((points >= minimum.min(axis=0)-.002)
                                 & (points <= maximum.max(axis=0)+.002)).all(axis=1))
    candidate_points = points[candidates]
    self_returns = np.zeros(len(candidates), dtype=bool)
    for low, high in zip(minimum-.002, maximum+.002):
        # Union the same inclusive boxes without repeatedly copying candidate
        # points and indexing hits. Only endpoints are suppressed; no ray is
        # extended behind the assembly, so shadows remain unknown.
        self_returns |= ((candidate_points[:, 0] >= low[0]) & (candidate_points[:, 0] <= high[0])
                         & (candidate_points[:, 1] >= low[1]) & (candidate_points[:, 1] <= high[1])
                         & (candidate_points[:, 2] >= low[2]) & (candidate_points[:, 2] <= high[2]))
    hits[candidates] &= ~self_returns
    if timings is not None:
        timings['deprojection_self_filter_ms'] = (time.perf_counter()-decode_finished)*1000
    return RayObservation(observation.stamp, position, observation.quaternion, root, points, ranges,
                          hits, np.zeros(len(points), dtype=bool))


@dataclass(frozen=True)
class DecodedCapture:
    source: str
    observation: Union[DepthObservation, RayObservation]
    sequence: Optional[int]
    timing: dict


class FixedSensorInput:
    """Bounded per-source inbox; mapping worker alone integrates observations."""
    def __init__(self, pending_ready):
        self.pending_ready = pending_ready
        self.reset_sequence = None
        self.lock = threading.Lock()
        self.pending = {}
        self.stamps = {}
        self.sequences = {}
        self.session = None
        self.last_error = None
        self.source_timings = {}
        self.last_processed_source = None
        self.received_parts = {}
        self.first_part_receipts = OrderedDict()
        self.incomplete_bundles = 0
        self.invalid_metadata = 0
        self.completed_bundles = {}
        self.superseded_by_source = {}
        self.enabled = rospy.Publisher(topics.LIDAR_ENABLED, Bool, queue_size=1, latch=True)
        self.camera_enabled = rospy.Publisher(topics.PACKAGE_CLEARANCE_ENABLED, Bool, queue_size=1, latch=True)
        self.cloud_filter = message_filters.SimpleFilter()
        self.metadata_filter = message_filters.SimpleFilter()
        self.cloud_subscriber = rospy.Subscriber(topics.LIDAR_POINTS, PointCloud2,
            self.cloud_filter.signalMessage, queue_size=1, buff_size=1024*1024)
        self.metadata_subscriber = rospy.Subscriber(topics.LIDAR_CAPTURE, String, self.receive_metadata, queue_size=5)
        self.lidar_sync = message_filters.TimeSynchronizer([self.cloud_filter, self.metadata_filter], 5)
        self.lidar_sync.registerCallback(lambda *messages: self.enqueue('lidar', messages))
        self.camera_subscribers = [message_filters.Subscriber(topic, kind, queue_size=1, buff_size=4*1024*1024)
            for topic, kind in ((topics.CLEARANCE_DEPTH, Image), (topics.CLEARANCE_INFO, CameraInfo),
                               (topics.CLEARANCE_POSE, PoseStamped), (topics.CLEARANCE_DRONE_POSE, PoseStamped))]
        self.camera_metadata_filter = message_filters.SimpleFilter()
        self.camera_metadata_subscriber = rospy.Subscriber(topics.PACKAGE_CLEARANCE_CAPTURE, String,
            lambda message: self.receive_metadata(message, self.camera_metadata_filter), queue_size=5)
        # Count arrivals independently of successful joins. Differences indicate
        # incomplete transport bundles, not invalid geometric measurements.
        for index, subscriber in enumerate(self.camera_subscribers):
            subscriber.registerCallback(lambda message, part=index: self.receive_part(part, message))
        self.camera_sync = message_filters.TimeSynchronizer(
            self.camera_subscribers+[self.camera_metadata_filter], 5)
        self.camera_sync.registerCallback(lambda *messages: self.enqueue('package', messages))

    def receive_part(self, part, message):
        with self.lock:
            self.received_parts[part] = self.received_parts.get(part, 0)+1
            key = (message.header.stamp.secs, message.header.stamp.nsecs)
            self.first_part_receipts.setdefault(key, rospy.get_time())
            if len(self.first_part_receipts) > 16:
                self.first_part_receipts.popitem(last=False)
                self.incomplete_bundles += 1

    def receive_metadata(self, message, target=None):
        try:
            data = json.loads(message.data)
            if (not isinstance(data['session'], str) or len(data['session']) != 32
                    or any(c not in '0123456789abcdef' for c in data['session'])
                    or type(data['reset_sequence']) is not int or data['reset_sequence'] < 0
                    or type(data['seconds']) is not int or not 0 <= data['seconds'] < 2**32
                    or type(data['nanoseconds']) is not int or not 0 <= data['nanoseconds'] < 10**9):
                raise ValueError('invalid_metadata_identity')
            if target is None and (type(data['sector']) is not int or not 0 <= data['sector'] < 4
                    or type(data['capture_sequence']) is not int or not 0 <= data['capture_sequence'] < 2**32):
                raise ValueError('invalid_metadata_sequence')
            stamp = rospy.Time(data['seconds'], data['nanoseconds'])
            receiver = self.metadata_filter if target is None else target
            capture = CaptureMetadata(Header(stamp=stamp), data)
            if target is not None:
                self.receive_part('metadata', capture)
            receiver.signalMessage(capture)
        except (ValueError, KeyError, TypeError, OverflowError):
            with self.lock:
                self.invalid_metadata += 1
            return

    def update_run(self, session, reset_sequence):
        """Called under the mapping lock; return whether acquisition history changed."""
        if not isinstance(session, str) or len(session) != 32:
            return False
        if self.session == session and self.reset_sequence == reset_sequence:
            return False
        self.reset()
        self.session = session
        self.reset_sequence = reset_sequence
        return True

    def enqueue(self, source, messages):
        # Keep at most one fresh acquisition per LiDAR sector and one camera
        # frame. A slower worker must not systematically discard three directions.
        key = (source, messages[1].data['sector'] if source == 'lidar' else 0)
        received_at = rospy.get_time()
        with self.lock:
            first_receipt = received_at
            if source == 'package':
                stamp = messages[0].header.stamp
                first_receipt = self.first_part_receipts.pop((stamp.secs, stamp.nsecs), received_at)
            self.completed_bundles[source] = self.completed_bundles.get(source, 0)+1
            old = self.pending.get(key)
            if old is None or messages[0].header.stamp > old[0][0].header.stamp:
                if old is not None:
                    self.superseded_by_source[source] = self.superseded_by_source.get(source, 0)+1
                self.pending[key] = (messages, received_at, first_receipt)
                self.pending_ready.set()

    def request(self, enabled=True):
        self.enabled.publish(Bool(enabled))
        self.camera_enabled.publish(Bool(enabled))

    def reset(self):
        with self.lock:
            self.pending.clear()
            self.first_part_receipts.clear()
        self.stamps.clear()
        self.sequences.clear()
        self.source_timings.clear()
        self.last_processed_source = None
        self.last_error = None

    def take_next(self):
        """Select one live slot, alternating sources and ordering LiDAR captures."""
        with self.lock:
            if not self.pending:
                self.pending_ready.clear()
                return None
            key = min(self.pending, key=lambda key: (
                key[0] == self.last_processed_source,
                self.pending[key][0][0].header.stamp.to_sec()))
            self.last_processed_source = key[0]
            messages, received_at, first_receipt = self.pending.pop(key)
            if not self.pending:
                self.pending_ready.clear()
        return key[0], messages, received_at, first_receipt

    def decode(self, capture, now, maximum_age, reset_sequence, reset_barrier):
        """Validate a selected capture without advancing successfully integrated history."""
        source, messages, received_at, first_receipt = capture
        decode_started = time.perf_counter()
        timing = dict(bundle_receipt_age_ms=(received_at-messages[0].header.stamp.to_sec())*1000,
                      synchronization_wait_ms=((received_at-first_receipt)*1000
                                               if source == 'package' else None),
                      worker_wait_ms=(now-received_at)*1000)
        if source == 'lidar':
            observation = decode_lidar(messages[0], messages[1].data, now, maximum_age,
                                       self.session, reset_sequence)
            sequence = messages[1].data['capture_sequence']
            if sequence <= self.sequences.get(source, -1):
                raise ValueError('replayed_lidar_capture')
        else:
            geometry = messages[4].data
            if geometry['session'] != self.session or geometry['reset_sequence'] != reset_sequence:
                raise ValueError('package_run_mismatch')
            observation = decode_package_depth(messages[0], messages[1], messages[2],
                                               messages[3], now, maximum_age, geometry, timing)
            sequence = None
        if reset_sequence is None or observation.stamp <= reset_barrier:
            raise ValueError('observation_precedes_reset')
        timing['decode_ms'] = (time.perf_counter()-decode_started)*1000
        return DecodedCapture(source, observation, sequence, timing)

    def record_integration(self, capture, integration_ms, now):
        """Commit ordering only after the mapping owner successfully integrates."""
        source, observation = capture.source, capture.observation
        timing = capture.timing
        timing['integration_ms'] = integration_ms
        previous = self.stamps.get(source)
        timing['acquisition_interval_ms'] = None if previous is None else (observation.stamp-previous)*1000
        timing['age_after_integration_ms'] = (now-observation.stamp)*1000
        self.source_timings[source] = timing
        self.stamps[source] = observation.stamp
        if capture.sequence is not None:
            self.sequences[source] = capture.sequence
        self.last_error = None

    def record_rejection(self, error):
        self.last_error = str(error)

    def oldest_source_stamp(self):
        return min(self.stamps.values()) if len(self.stamps) == 2 else None

    def superseded_count(self):
        with self.lock:
            return sum(self.superseded_by_source.values())

    def diagnostics(self):
        # Worker-owned history is read under the caller's mapping lock. Only
        # inbox counters require the acquisition lock; no heavy work holds it.
        with self.lock:
            return dict(source_stamps=dict(self.stamps), sensor_error=self.last_error,
                        source_timing_ms={source: dict(values) for source, values in self.source_timings.items()},
                        camera_part_arrivals=dict(self.received_parts),
                        completed_bundles=dict(self.completed_bundles),
                        superseded_by_source=dict(self.superseded_by_source),
                        incomplete_camera_bundles_evicted=self.incomplete_bundles,
                        invalid_capture_metadata=self.invalid_metadata)
