"""Binary join rejects mixed identities, old captures and invented depth pixels."""
from dataclasses import replace
import importlib.util
import io
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from drone_sorting.mapping.study_transport import StudyImage, StudyTransport
from test_study_capture import xyz, quaternion


class StudyTransportTests(unittest.TestCase):
    def setUp(self):
        self.head = dict(id='front', kind='tof', required=True,
                         mount_position=xyz(0, 0, -1.4), mount_rotation=quaternion(0, 1, 0, 0),
                         width=3, height=1, horizontal_fov_degrees=60, vertical_fov_degrees=45,
                         minimum_range=.1, maximum_range=4, interval_seconds=.1)
        self.configure()

    def configure(self):
        self.configuration = dict(schema_version=1, id='wire-test', sources=[self.head])
        self.receiver = StudyTransport(json.dumps(self.configuration).encode(), 'run', 0, False)
        self.record = dict(schema_version=1, configuration='wire-test', source='front', kind=self.head['kind'],
                           configuration_sha256=self.receiver.configuration_sha256,
                           sample_stride=4 if self.head['kind'] == 'camera' else 1,
                           seconds=10, nanoseconds=123456700, sequence=1,
                           frame='study_front_optical', session='run', reset_sequence=0,
                           acquired_utc_s=10.1234567, simulation_time_s=1., capture_ms=2.,
                           health='ok', loaded=False, width=self.head['width'], height=self.head['height'],
                           position=xyz(1.4), root=xyz(), body_rotation=quaternion(),
                           rotation=quaternion(-.5, .5, -.5, .5), intrinsics=[],
                           self_geometry=dict(session='run', reset_sequence=0, seconds=10,
                                              nanoseconds=123456700, self_min=[xyz(-.1, -.1, -.1)],
                                              self_max=[xyz(.1, .1, .1)]))
        self.image = StudyImage('study_front_optical', 1, 10, 123456700, 3, 1, '32FC2', 0, 24,
                                np.array([2, 1, 4, 2, 1, 3], dtype='<f4').tobytes())

    def test_reversed_arrival_and_exact_nanoseconds(self):
        self.assertFalse(self.receiver.image(self.image, 10.2))
        self.assertTrue(self.receiver.metadata(self.record, 10.21))
        record, observation = self.receiver.take('front', 10.3)
        self.assertEqual(record['acquired_utc_s'], observation.stamp)
        self.assertEqual(observation.clear_range.tolist(), [False, True, False])
        self.assertEqual(self.receiver.oldest_required_stamp(10.4), 10.1234567)
        self.assertIsNone(self.receiver.oldest_required_stamp(10.7))

    def test_mismatched_identity_never_joins(self):
        self.receiver.metadata(self.record, 10.2)
        self.assertFalse(self.receiver.image(replace(self.image, nanoseconds=123456701), 10.2))
        with self.assertRaises(ValueError):
            self.receiver.image(replace(self.image, frame='other'), 10.2)
        self.assertIsNone(self.receiver.take('front', 10.2))

    def test_ros_topic_sequence_rewrite_does_not_change_capture_identity(self):
        try:
            from rospy.msg import serialize_message
            from sensor_msgs.msg import Image
        except ImportError:
            self.skipTest('Requires sourced ROS Noetic')
        message = Image()
        message.header.seq = self.image.transport_sequence
        message.header.frame_id = self.image.frame
        message.header.stamp.secs = self.image.seconds
        message.header.stamp.nsecs = self.image.nanoseconds
        message.width, message.height = self.image.width, self.image.height
        message.encoding, message.step = self.image.encoding, self.image.step
        message.data = self.image.data
        stream = io.BytesIO()
        serialize_message(stream, 532, message)
        received = Image().deserialize(stream.getvalue()[4:])
        self.assertEqual(received.header.seq, 532)
        self.assertEqual(received.header.stamp.nsecs, self.image.nanoseconds)
        self.receiver.metadata(self.record, 10.2)
        self.assertTrue(self.receiver.image(replace(self.image, transport_sequence=received.header.seq), 10.2))
        record, observation = self.receiver.take('front', 10.2)
        self.assertEqual(record['sequence'], 1)
        self.assertEqual(observation.stamp, 10.1234567)

    def test_wrong_run_hash_loaded_stride_and_stamp_are_rejected(self):
        for change in [dict(session='other'), dict(reset_sequence=True), dict(loaded=True),
                       dict(configuration_sha256='0'*64), dict(sample_stride=2),
                       dict(acquired_utc_s=10.1234568)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.receiver.metadata(dict(self.record, **change), 10.2)
        self.assertIsNone(self.receiver.oldest_required_stamp(10.2))

    def test_bad_layout_and_fractional_range_states_never_refresh_health(self):
        for change in [dict(data=b''), dict(encoding='32FC1'), dict(step=28), dict(width=2), dict(bigendian=2)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.receiver.image(replace(self.image, **change), 10.2)
        self.receiver.metadata(self.record, 10.2)
        self.receiver.image(replace(self.image, data=np.array([2, 1.5, 4, 2, 1, 3], dtype='<f4').tobytes()), 10.2)
        with self.assertRaises(ValueError):
            self.receiver.take('front', 10.2)
        self.assertIsNone(self.receiver.oldest_required_stamp(10.2))

    def test_bounded_incomplete_pairs_and_latest_complete_slot(self):
        for sequence in range(1, 20):
            self.receiver.metadata(dict(self.record, sequence=sequence, nanoseconds=123456700+sequence,
                                        acquired_utc_s=10+(123456700+sequence)/1e9), 10.2)
        self.assertEqual(len(self.receiver.pending['front']), 4)
        self.receiver.image(replace(self.image, transport_sequence=19, nanoseconds=123456719), 10.2)
        # Newer sequence must also have a newer acquisition time.
        record = dict(self.record, sequence=20, nanoseconds=223456700, acquired_utc_s=10.2234567,
                      self_geometry=dict(self.record['self_geometry'], nanoseconds=223456700))
        self.receiver.metadata(record, 10.3)
        self.receiver.image(replace(self.image, transport_sequence=20, nanoseconds=223456700), 10.3)
        self.assertEqual(len(self.receiver.completed), 1)
        accepted, _ = self.receiver.take('front', 10.4)
        self.assertEqual(accepted['sequence'], 20)
        self.receiver.metadata(self.record, 10.4)
        with self.assertRaises(ValueError):
            self.receiver.image(self.image, 10.4)

    def test_processing_delay_is_not_hidden_by_recent_arrival(self):
        self.receiver.metadata(self.record, 10.2)
        self.receiver.image(self.image, 10.2)
        with self.assertRaisesRegex(ValueError, 'stale'):
            self.receiver.take('front', 10.7)
        self.assertIsNone(self.receiver.oldest_required_stamp(10.7))

    def test_big_endian_range_data(self):
        data = np.array([2, 1, 4, 2, 1, 3], dtype='>f4').tobytes()
        self.receiver.metadata(self.record, 10.2)
        self.receiver.image(replace(self.image, bigendian=1, data=data), 10.2)
        _, observation = self.receiver.take('front', 10.2)
        np.testing.assert_allclose(observation.ranges, [2, 4, 1])

    def test_camera_reconstructs_only_original_stride_four_pixels(self):
        self.head.update(kind='camera', width=8, height=4, horizontal_fov_degrees=90,
                         vertical_fov_degrees=math.degrees(2*math.atan(.5)))
        self.configure()
        focal = 4.
        self.record['intrinsics'] = [focal, 0, 3.5, 0, focal, 1.5, 0, 0, 1]
        image = replace(self.image, width=2, height=1, encoding='32FC1', step=8,
                        data=np.array([2, float('nan')], dtype='<f4').tobytes())
        self.receiver.metadata(self.record, 10.2)
        self.receiver.image(image, 10.2)
        _, observation = self.receiver.take('front', 10.2)
        self.assertEqual(len(observation.points), 1)
        # Original pixel (0,0), not a re-centred two-pixel lens.
        np.testing.assert_allclose(observation.points[0], [3.4, 1.75, .75], atol=1e-6)

    def test_stride_two_preserves_pixel_coordinates_and_rejects_other_layouts(self):
        self.head.update(kind='camera', width=8, height=4, horizontal_fov_degrees=90,
                         vertical_fov_degrees=math.degrees(2*math.atan(.5)), depth_stride=2)
        self.configure()
        self.record['intrinsics'] = [4., 0, 3.5, 0, 4., 1.5, 0, 0, 1]
        with self.assertRaises(ValueError):
            self.receiver.metadata(self.record, 10.2)
        self.record['sample_stride'] = 2
        pixels = np.full((2, 4), np.nan, dtype='<f4')
        pixels[1, 1] = 2
        image = replace(self.image, width=4, height=2, encoding='32FC1', step=16, data=pixels.tobytes())
        self.receiver.metadata(self.record, 10.2)
        self.receiver.image(image, 10.2)
        _, observation = self.receiver.take('front', 10.2)
        np.testing.assert_allclose(observation.points, [[3.4, .75, -.25]], atol=1e-6)
        self.head['depth_stride'] = 3
        with self.assertRaises(ValueError):
            self.configure()

    def test_hash_is_of_original_file_bytes(self):
        other = StudyTransport(json.dumps(self.configuration, indent=2).encode(), 'run', 0, False)
        self.assertNotEqual(self.receiver.configuration_sha256, other.configuration_sha256)

    def mapping_node(self, **overrides):
        try:
            import rospy
        except ImportError:
            self.skipTest('Requires sourced ROS Noetic')
        path = Path(__file__).resolve().parents[1]/'package/nodes/study_mapping.py'
        spec = importlib.util.spec_from_file_location('study_mapping_under_test', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        parameters = {'~configuration': 'selected.json', '~loaded': False}
        parameters.update({'~'+key: value for key, value in overrides.items()})
        publisher = Mock()
        with patch.object(rospy, 'get_param', side_effect=lambda name, default=None: parameters.get(name, default)), \
                patch.object(rospy, 'Publisher', return_value=publisher) as factory, \
                patch.object(rospy, 'Subscriber'), \
                patch.object(Path, 'read_bytes', return_value=json.dumps(self.configuration).encode()):
            node = module.StudyMappingNode()
        self.assertEqual(factory.call_args[0][0], '/drone/study/status')
        return module, node, publisher

    def test_passive_resolution_range_and_status(self):
        for resolution in (.1, .15, .25):
            _, node, publisher = self.mapping_node(map_resolution=resolution)
            node.process()
            status = json.loads(publisher.publish.call_args[0][0].data)
            self.assertEqual(status['map_settings']['resolution_m'], resolution)
            self.assertFalse(status['motion_admitted'])
        for invalid in (.09, .26, True, float('nan')):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.mapping_node(map_resolution=invalid)

    def setup_message(self):
        part = dict(name='body', payload=False, minimum_unity_body=xyz(-.1, -.1, -.1),
                    maximum_unity_body=xyz(.1, .1, .1))
        assembly = dict(session='run', reset_sequence=0, loaded=False,
                        enclosing_radius_m=math.sqrt(.03), components=[part])
        return dict(schema_version=1, configuration='wire-test',
                    configuration_sha256=self.receiver.configuration_sha256,
                    session='run', reset_sequence=0, loaded=False, assembly=assembly)

    def test_mapping_setup_change_latches_unready_and_never_adopts_new_run(self):
        _, node, publisher = self.mapping_node()
        setup = self.setup_message()
        node.setup(SimpleNamespace(data=json.dumps(setup)))
        node.setup(SimpleNamespace(data=json.dumps(setup)))
        self.assertFalse(node.setup_fault)
        node.setup(SimpleNamespace(data=json.dumps(dict(setup, session='new-run'))))
        node.process()
        status = json.loads(publisher.publish.call_args[0][0].data)
        self.assertTrue(status['setup_fault'])
        self.assertFalse(status['capture_ready'])
        self.assertFalse(status['motion_admitted'])
        self.assertEqual(node.receiver.readiness.session, 'run')

    def test_mapping_real_evidence_and_required_source_expiry(self):
        module, node, publisher = self.mapping_node()
        node.setup(SimpleNamespace(data=json.dumps(self.setup_message())))
        node.receiver.metadata(self.record, 10.2)
        node.receiver.image(self.image, 10.2)
        with patch.object(module.time, 'time', return_value=10.2):
            node.process()
        status = json.loads(publisher.publish.call_args[0][0].data)
        self.assertTrue(status['capture_ready'])
        self.assertGreater(status['evidence_counts']['free'], 0)
        self.assertGreater(status['evidence_counts']['occupied'], 0)
        self.assertEqual(status['integrated']['front']['acquired_utc_s'], 10.1234567)
        with patch.object(module.time, 'time', return_value=10.7):
            node.process()
        self.assertFalse(json.loads(publisher.publish.call_args[0][0].data)['capture_ready'])

    def test_mapping_rejects_hash_and_missing_payload_shape(self):
        for change in [dict(configuration_sha256='0'*64), dict(loaded=True), dict(assembly={})]:
            with self.subTest(change=change):
                _, node, _ = self.mapping_node()
                node.setup(SimpleNamespace(data=json.dumps(dict(self.setup_message(), **change))))
                self.assertTrue(node.setup_fault)
                self.assertIsNone(node.receiver)


if __name__ == '__main__':
    unittest.main()
