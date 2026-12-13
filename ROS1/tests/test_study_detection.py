"""RGB identity, bounded pending work and inference age never become motion intent."""
from dataclasses import replace
import importlib.util
import itertools
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from drone_sorting.mapping.study_transport import StudyImage, StudyRgbTransport
from drone_sorting.perception.study_detection import detect_rgb, validate_detections
from test_study_capture import xyz, quaternion


class StudyRgbTests(unittest.TestCase):
    def setUp(self):
        head = dict(id='front', kind='camera', required=True, mount_position=xyz(0, 0, -1.4),
                    mount_rotation=quaternion(0, 1, 0, 0), width=8, height=4,
                    horizontal_fov_degrees=90, vertical_fov_degrees=math.degrees(2*math.atan(.5)),
                    minimum_range=.2, maximum_range=15, interval_seconds=.2)
        self.configuration = dict(schema_version=1, id='rgb-test', sources=[head])
        self.original = json.dumps(self.configuration).encode()
        self.receiver = self.new_receiver()
        self.record = dict(schema_version=1, configuration='rgb-test', source='front', kind='camera',
            configuration_sha256=self.receiver.depth.configuration_sha256, sample_stride=4, rgb_encoding='rgb8',
            seconds=10, nanoseconds=123456700, sequence=1, frame='study_front_optical', session='run', reset_sequence=0,
            acquired_utc_s=10.1234567, simulation_time_s=1., capture_ms=2., health='ok', loaded=False, width=8, height=4,
            position=xyz(1.4), root=xyz(), body_rotation=quaternion(), rotation=quaternion(-.5, .5, -.5, .5),
            intrinsics=[4., 0, 3.5, 0, 4., 1.5, 0, 0, 1],
            self_geometry=dict(session='run', reset_sequence=0, seconds=10, nanoseconds=123456700,
                               self_min=[xyz(-.1, -.1, -.1)], self_max=[xyz(.1, .1, .1)]))
        self.depth = StudyImage('study_front_optical', 99, 10, 123456700, 2, 1, '32FC1', 0, 8,
                                np.array([2, float('nan')], dtype='<f4').tobytes())
        self.rgb = StudyImage('study_front_optical', 532, 10, 123456700, 8, 4, 'rgb8', 0, 24, bytes(range(96)))

    def new_receiver(self):
        return StudyRgbTransport(self.original, 'run', 0, False, 'front')

    def populate(self, receiver):
        receiver.metadata(self.record, 10.2)
        receiver.image(self.depth, 10.2)
        receiver.rgb(self.rgb, 10.2)

    def test_all_arrival_orders_join_same_capture_ignoring_transport_counters(self):
        for order in itertools.permutations(('metadata', 'image', 'rgb')):
            receiver = self.new_receiver()
            values = dict(metadata=self.record, image=self.depth, rgb=self.rgb)
            for name in order:
                getattr(receiver, name)(values[name], 10.2)
            record, rgb = receiver.take(10.3)
            self.assertEqual(record['sequence'], 1)
            self.assertEqual(rgb.transport_sequence, 532)
            self.assertEqual(rgb.data, bytes(range(96)))
            self.assertIsNone(receiver.take(10.3))

    def test_rgbd_returns_the_joined_depth_buffer_once(self):
        self.populate(self.receiver)
        record, rgb, depth = self.receiver.take_rgbd(10.3)
        self.assertEqual(record['sequence'], 1)
        self.assertEqual((rgb, depth), (self.rgb, self.depth))
        self.assertIsNone(self.receiver.take_rgbd(10.3))

    def test_wrong_stamp_missing_part_and_stale_work_never_infer(self):
        self.receiver.metadata(self.record, 10.2)
        self.receiver.image(self.depth, 10.2)
        self.receiver.rgb(replace(self.rgb, nanoseconds=123456701), 10.2)
        self.assertIsNone(self.receiver.take(10.3))
        self.populate(self.new_receiver())
        receiver = self.new_receiver()
        self.populate(receiver)
        with self.assertRaisesRegex(ValueError, 'stale'):
            receiver.take(10.7)

    def test_rgb_layout_duplicates_and_pending_capacity_are_bounded(self):
        for change in [dict(width=2), dict(encoding='bgr8'), dict(data=b'x'), dict(step=1),
                       dict(bigendian=True), dict(frame='other')]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.new_receiver().rgb(replace(self.rgb, **change), 10.2)
        for index in range(20):
            self.receiver.rgb(replace(self.rgb, nanoseconds=123456700+index), 10.2)
        self.assertEqual(len(self.receiver.pending_rgb), 4)
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            self.receiver.rgb(replace(self.rgb, nanoseconds=123456719), 10.2)
        with self.assertRaises(ValueError):
            self.receiver.metadata(dict(self.record, rgb_encoding=''), 10.2)

    def node(self):
        try:
            import rospy
        except ImportError:
            self.skipTest('Requires sourced Noetic')
        path = Path(__file__).resolve().parents[1]/'package/nodes/study_detection.py'
        spec = importlib.util.spec_from_file_location('study_detection_under_test', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        parameters = {'~configuration': 'selected.json', '~source': 'front', '~loaded': False}
        publisher = Mock()
        with patch.object(rospy, 'get_param', side_effect=lambda name, default=None: parameters.get(name, default)), \
                patch.object(rospy, 'Publisher', return_value=publisher) as factory, \
                patch.object(rospy, 'Subscriber'), patch.object(rospy, 'Timer'), \
                patch.object(Path, 'read_bytes', return_value=self.original):
            node = module.StudyDetectionNode()
        self.assertEqual(factory.call_args[0][0], '/drone/study/detections')
        part = dict(name='body', payload=False, minimum_unity_body=xyz(-.1, -.1, -.1),
                    maximum_unity_body=xyz(.1, .1, .1))
        setup = dict(schema_version=1, configuration='rgb-test', configuration_sha256=self.receiver.depth.configuration_sha256,
                     session='run', reset_sequence=0, loaded=False, rgb_source='front',
                     assembly=dict(session='run', reset_sequence=0, loaded=False,
                                   enclosing_radius_m=math.sqrt(.03), components=[part]))
        node.setup(SimpleNamespace(data=json.dumps(setup)))
        self.populate(node.receiver)
        return module, node, publisher, setup

    def test_node_rechecks_age_at_publication_and_never_publishes_commands(self):
        module, node, publisher, _ = self.node()
        boxes = [dict(xyxy=[0, 0, 2, 2], confidence=.8)]
        with patch.object(module, 'detect_rgb', return_value=boxes), \
                patch.object(module.time, 'time', side_effect=[10.2, 10.2, 10.7]):
            node.process()
        payload = json.loads(publisher.publish.call_args[0][0].data)
        self.assertEqual(payload['state'], 'STALE')
        self.assertEqual(payload['detections'], [])
        self.assertFalse(payload['motion_admitted'])
        self.assertEqual(payload['acquired_utc_s'], self.record['acquired_utc_s'])

    def test_setup_change_latches_unavailable_instead_of_adopting_run(self):
        module, node, publisher, setup = self.node()
        node.setup(SimpleNamespace(data=json.dumps(dict(setup, session='other'))))
        with patch.object(module.time, 'time', return_value=10.2):
            node.health(None)
        payload = json.loads(publisher.publish.call_args[0][0].data)
        self.assertTrue(payload['setup_fault'])
        self.assertEqual(payload['state'], 'UNAVAILABLE')
        self.assertEqual(node.receiver.depth.readiness.session, 'run')


class StudyDetectorResponseTests(unittest.TestCase):
    def test_box_identity_finiteness_and_image_bounds_are_validated(self):
        box = dict(xyxy=[0, 0, 7, 3], confidence=.8)
        self.assertEqual(validate_detections(dict(sequence='1', detections=[box]), 1, 8, 4), [box])
        for payload in [[], dict(sequence='2', detections=[box]),
                        dict(sequence='1', detections=[dict(box, confidence=float('nan'))]),
                        dict(sequence='1', detections=[dict(box, xyxy=[0, 0, 9, 3])]),
                        dict(sequence='1', detections=[box]*1001)]:
            with self.subTest(payload=str(payload)[:100]), self.assertRaises(ValueError):
                validate_detections(payload, 1, 8, 4)

    def test_existing_http_protocol_is_bounded_and_connection_always_closes(self):
        image = StudyImage('study_front_optical', 9, 10, 0, 8, 4, 'rgb8', 0, 24, bytes(96))
        connection = Mock()
        response = connection.getresponse.return_value
        response.status = 200
        response.read.return_value = b'{"sequence":"1","detections":[]}'
        with patch('drone_sorting.perception.study_detection.http.client.HTTPConnection', return_value=connection):
            self.assertEqual(detect_rgb(image, 1, 10001), [])
        self.assertEqual(connection.request.call_args.kwargs['headers']['X-Sequence'], '1')
        connection.close.assert_called_once()
        response.read.return_value = bytes(1024*1024+1)
        with patch('drone_sorting.perception.study_detection.http.client.HTTPConnection', return_value=connection), \
                self.assertRaisesRegex(ValueError, 'bounded'):
            detect_rgb(image, 1, 10001)
        self.assertEqual(connection.close.call_count, 2)
