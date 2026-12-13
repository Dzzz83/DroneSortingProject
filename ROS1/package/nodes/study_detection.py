#!/usr/bin/env python3
"""Study RGB inference with opt-in course localization from the joined depth."""
import hashlib
import http.client
import json
from pathlib import Path
import threading
import time

import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from drone_sorting.interfaces import ros_topics
from drone_sorting.interfaces.parameters import read_bool, read_int
from drone_sorting.mapping.study_capture import validate_configuration
from drone_sorting.mapping.study_geometry import AssemblyShape
from drone_sorting.mapping.study_transport import StudyImage, StudyRgbTransport
from drone_sorting.perception.study_detection import detect_rgb, localize_sampled


class StudyDetectionNode:
    def __init__(self):
        configuration_path = rospy.get_param('~configuration')
        if not isinstance(configuration_path, str) or not configuration_path:
            raise ValueError('configuration must be a file path')
        self.configuration_bytes = Path(configuration_path).read_bytes()
        configuration = json.loads(self.configuration_bytes)
        heads = validate_configuration(configuration)
        self.configuration_id = configuration['id']
        self.source = rospy.get_param('~source')
        if not isinstance(self.source, str) or self.source not in heads or heads[self.source]['kind'] != 'camera':
            raise ValueError('Study detection requires one configured camera source')
        self.frame = 'study_'+self.source+'_optical'
        self.loaded = read_bool('loaded', False)
        self.port = read_int('detector_port', 10001, positive=True)
        if self.port > 65535:
            raise ValueError('detector_port exceeds TCP range')
        self.receiver = None
        self.candidates = None
        if read_bool('surround_course', False):
            self.area = rospy.get_param('~pickup_bounds')
            self.heights = rospy.get_param('~surface_height_range')
            self.candidates = rospy.Publisher(ros_topics.PACKAGE_CANDIDATES, String, queue_size=1)
        self.setup_payload = None
        self.setup_fault = False
        self.rejected = 0
        self.last_error = ''
        self.rgb_received = self.depth_received = self.metadata_received = 0
        self.last_processed_acquisition = None
        self.lock = threading.Lock()
        self.publication_lock = threading.Lock()
        self.publisher = rospy.Publisher(ros_topics.STUDY_DETECTIONS, String, queue_size=1)
        rospy.Subscriber(ros_topics.STUDY_SETUP, String, self.setup, queue_size=1)
        rospy.Subscriber(ros_topics.STUDY_CAPTURE, String, self.metadata, queue_size=16)
        rospy.Subscriber(ros_topics.STUDY_SAMPLES, Image, self.depth, queue_size=16, buff_size=16*1024*1024)
        rospy.Subscriber(ros_topics.STUDY_RGB, Image, self.rgb, queue_size=1, buff_size=8*1024*1024)
        self.health_timer = rospy.Timer(rospy.Duration.from_sec(.25), self.health)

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
                        raise ValueError('Study RGB setup changed; restart required')
                    return
                if (setup.get('schema_version') != 1 or setup.get('configuration') != self.configuration_id
                        or setup.get('configuration_sha256') != hashlib.sha256(self.configuration_bytes).hexdigest()
                        or setup.get('loaded') is not self.loaded or setup.get('rgb_source') != self.source):
                    raise ValueError('Study RGB setup identity mismatch')
                AssemblyShape.from_capture(setup['assembly'], setup['session'], setup['reset_sequence'], self.loaded)
                self.receiver = StudyRgbTransport(self.configuration_bytes, setup['session'],
                                                  setup['reset_sequence'], self.loaded, self.source)
                self.setup_payload = canonical
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.setup_fault = True
                self.reject(error)

    def metadata(self, message):
        with self.lock:
            if self.receiver is None or self.setup_fault:
                return
            try:
                record = json.loads(message.data)
                if record.get('source') == self.source:
                    self.receiver.metadata(record, time.time())
                    self.metadata_received += 1
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.reject(error)

    def receive_image(self, message, rgb):
        if message.header.frame_id != self.frame:
            return
        with self.lock:
            if self.receiver is None or self.setup_fault:
                return
            try:
                header = message.header
                image = StudyImage(header.frame_id, header.seq, header.stamp.secs, header.stamp.nsecs,
                                   message.width, message.height, message.encoding, message.is_bigendian,
                                   message.step, bytes(message.data))
                if rgb:
                    self.receiver.rgb(image, time.time())
                    self.rgb_received += 1
                else:
                    self.receiver.image(image, time.time())
                    self.depth_received += 1
            except (ValueError, KeyError, TypeError) as error:
                self.reject(error)

    def depth(self, message):
        self.receive_image(message, False)

    def rgb(self, message):
        self.receive_image(message, True)

    def publish(self, state, record=None, **fields):
        # Timer and inference publish through one ordered timestamp boundary.
        with self.publication_lock:
            now = time.time()
            payload = dict(schema_version=1, state=state, published_utc_s=now, source=self.source,
                           configuration=self.configuration_id, detections=[], rejected=self.rejected,
                           session=None if self.receiver is None else self.receiver.depth.readiness.session,
                           reset_sequence=None if self.receiver is None else self.receiver.depth.readiness.reset_sequence,
                           loaded=self.loaded,
                           rgb_received=self.rgb_received, depth_received=self.depth_received,
                           metadata_received=self.metadata_received,
                           setup_fault=self.setup_fault, last_error=self.last_error, motion_admitted=False,
                           scope='Pixel detections only; no 3D localization, grasp, mission or movement')
            payload.update(fields)
            if record is not None:
                payload.update(session=record['session'], reset_sequence=record['reset_sequence'],
                               sequence=record['sequence'], acquired_utc_s=record['acquired_utc_s'],
                               observation_age_s=now-record['acquired_utc_s'], loaded=record['loaded'])
                if state == 'PROCESSED' and not 0 <= now-record['acquired_utc_s'] <= .5:
                    payload.update(state='STALE', detections=[])
            if self.setup_fault:
                payload.update(state='UNAVAILABLE', detections=[])
            self.publisher.publish(String(data=json.dumps(payload, allow_nan=False)))

    def health(self, _event):
        with self.lock:
            acquired = self.last_processed_acquisition
            healthy = not self.setup_fault and acquired is not None and 0 <= time.time()-acquired <= .5
        if not healthy:
            self.publish('UNAVAILABLE', reason='No fresh processed study RGB acquisition')

    def process(self):
        started = time.monotonic()
        record = None
        try:
            with self.lock:
                pair = self.receiver.take_rgbd(time.time()) if self.receiver is not None and not self.setup_fault else None
            if pair is None:
                return
            record, rgb, depth = pair
            detections = detect_rgb(rgb, record['sequence'], self.port)
            result = None
            if self.candidates is not None:
                result = localize_sampled(record, depth, detections, self.area, self.heights)
            now = time.time()
            if not 0 <= now-record['acquired_utc_s'] <= .5:
                self.publish('STALE', record, processing_ms=(time.monotonic()-started)*1000)
                return
            with self.lock:
                if self.setup_fault:
                    return
                if self.candidates is not None and result is not None:
                    result.update(schema_version=1, frame_id='warehouse', sequence=record['sequence'],
                                  stamp=dict(secs=record['seconds'], nsecs=record['nanoseconds']),
                                  session=record['session'], reset_sequence=record['reset_sequence'],
                                  loaded=record['loaded'])
                    self.candidates.publish(String(data=json.dumps(result, allow_nan=False)))
                self.last_processed_acquisition = record['acquired_utc_s']
            self.publish('PROCESSED', record, detections=detections,
                         processing_ms=(time.monotonic()-started)*1000)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            with self.lock:
                self.reject(error)
            self.publish('UNRELIABLE', record)
        except (OSError, http.client.HTTPException) as error:
            self.publish('UNAVAILABLE', record, reason='Detector unavailable: '+str(error))


def main():
    rospy.init_node('study_detection')
    node = StudyDetectionNode()
    while not rospy.is_shutdown():
        node.process()
        time.sleep(.02)


if __name__ == '__main__':
    main()
