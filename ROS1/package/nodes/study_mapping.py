#!/usr/bin/env python3
"""Passive study transport/mapping workload. Publishes diagnostics, never motion."""
import hashlib
import json
from pathlib import Path
import threading
import time

import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from drone_sorting.interfaces import ros_topics
from drone_sorting.interfaces.parameters import read_bool, read_float
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.study_capture import validate_configuration
from drone_sorting.mapping.study_geometry import AssemblyShape
from drone_sorting.mapping.study_transport import StudyImage, StudyTransport


class StudyMappingNode:
    def __init__(self):
        configuration_path = rospy.get_param('~configuration')
        if not isinstance(configuration_path, str) or not configuration_path:
            raise ValueError('configuration must be a file path')
        self.configuration_bytes = Path(configuration_path).read_bytes()
        configuration = json.loads(self.configuration_bytes)
        validate_configuration(configuration)
        self.configuration_id = configuration['id']
        self.loaded = rospy.get_param('~loaded', False)
        if type(self.loaded) is not bool:
            raise ValueError('loaded must be a boolean')
        accelerated_rays = read_bool('accelerated_rays', False)
        self.receiver = None
        self.setup_payload = None
        self.setup_fault = False
        self.lock = threading.Lock()
        self.local = LocalDepthMap(MapSettings(resolution=.1, radius=read_float('map_radius', 8.), maximum_age=6,
                                               accelerated_rays=accelerated_rays,
                                               pixel_stride=4, clear_range_evidence=True))
        self.integrated = {}
        self.metadata_received = 0
        self.images_received = 0
        self.rejected = 0
        self.last_error = ''
        self.status = rospy.Publisher(ros_topics.STUDY_STATUS, String, queue_size=1)
        # One shared topic carries all heads; preserve a whole maximum-size burst.
        rospy.Subscriber(ros_topics.STUDY_SETUP, String, self.setup, queue_size=1)
        rospy.Subscriber(ros_topics.STUDY_CAPTURE, String, self.metadata, queue_size=16)
        rospy.Subscriber(ros_topics.STUDY_SAMPLES, Image, self.image, queue_size=16, buff_size=16*1024*1024)

    def reject(self, error):
        self.rejected += 1
        self.last_error = str(error)

    def setup(self, message):
        with self.lock:
            try:
                setup = json.loads(message.data)
                canonical = json.dumps(setup, sort_keys=True, allow_nan=False)
                if self.setup_payload is not None:
                    if canonical != self.setup_payload:
                        raise ValueError('study_setup_changed_restart_required')
                    return
                if (setup.get('schema_version') != 1 or setup.get('configuration') != self.configuration_id
                        or setup.get('configuration_sha256') != hashlib.sha256(self.configuration_bytes).hexdigest()
                        or setup.get('loaded') is not self.loaded):
                    raise ValueError('study_setup_identity')
                receiver = StudyTransport(self.configuration_bytes, setup['session'], setup['reset_sequence'], self.loaded)
                AssemblyShape.from_capture(setup['assembly'], setup['session'], setup['reset_sequence'], self.loaded)
                self.receiver = receiver
                self.setup_payload = canonical
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.setup_fault = True
                self.reject(error)

    def metadata(self, message):
        with self.lock:
            if self.receiver is None or self.setup_fault:
                return
            self.metadata_received += 1
            try:
                self.receiver.metadata(json.loads(message.data), time.time())
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.reject(error)

    def image(self, message):
        with self.lock:
            if self.receiver is None or self.setup_fault:
                return
            self.images_received += 1
            try:
                header = message.header
                image = StudyImage(header.frame_id, header.seq, header.stamp.secs, header.stamp.nsecs,
                                   message.width, message.height, message.encoding, message.is_bigendian,
                                   message.step, bytes(message.data))
                self.receiver.image(image, time.time())
            except (ValueError, KeyError, TypeError) as error:
                self.reject(error)

    def process(self):
        # Each source gets one turn per sweep; a busy camera cannot starve ranging.
        sweep_started = time.monotonic()
        with self.lock:
            receiver = self.receiver
            names = tuple(receiver.heads) if receiver is not None else ()
        for name in names:
            try:
                decode_started = time.monotonic()
                with self.lock:
                    pair = receiver.take(name, time.time()) if receiver is not None and not self.setup_fault else None
                if pair is None:
                    continue
                decode_ms = (time.monotonic()-decode_started)*1000
                record, observation = pair
                started = time.monotonic()
                self.local.integrate(observation, time.time(), source=name)
                self.integrated[name] = dict(sequence=record['sequence'], acquired_utc_s=observation.stamp,
                                             decode_ms=decode_ms,
                                             integration_ms=(time.monotonic()-started)*1000)
            except (ValueError, KeyError, TypeError) as error:
                with self.lock:
                    if receiver is not None:
                        receiver.readiness.unhealthy.add(name)
                    self.reject(error)
        now = time.time()
        # Exercise the same finite evidence snapshot used by maneuver screening.
        snapshot_started = time.monotonic()
        evidence = self.local.grid_evidence(now)
        counts = evidence.counts()
        snapshot_ms = (time.monotonic()-snapshot_started)*1000
        now = time.time()
        with self.lock:
            stamp = receiver.oldest_required_stamp(now) if receiver is not None and not self.setup_fault else None
            payload = dict(schema_version=1, published_utc_s=now, capture_ready=stamp is not None,
                           oldest_required_acquired_utc_s=stamp,
                           maximum_required_age_s=None if stamp is None else now-stamp,
                           integrated=self.integrated, evidence_counts=counts, rejected=self.rejected,
                           setup_fault=self.setup_fault, last_error=self.last_error, motion_admitted=False,
                           snapshot_ms=snapshot_ms, processing_sweep_ms=(time.monotonic()-sweep_started)*1000)
            payload.update(metadata_received=self.metadata_received, images_received=self.images_received,
                           map_settings=dict(resolution_m=self.local.settings.resolution,
                                             radius_m=self.local.settings.radius,
                                             vertical_radius_m=self.local.settings.vertical_radius,
                                             ray_traversal='native' if self.local.settings.accelerated_rays else 'numpy'),
                           session=None if receiver is None else receiver.readiness.session,
                           pending_pairs={} if receiver is None else
                           {name: len(pairs) for name, pairs in receiver.pending.items()})
        self.status.publish(String(data=json.dumps(payload, allow_nan=False)))


def main():
    rospy.init_node('study_mapping')
    node = StudyMappingNode()
    while not rospy.is_shutdown():
        node.process()
        time.sleep(.02)


if __name__ == '__main__':
    main()
