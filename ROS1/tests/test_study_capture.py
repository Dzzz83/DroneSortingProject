"""Study capture contract: pose, semantics, source ordering and loss boundaries."""
import copy
import math
import unittest

import numpy as np

from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.study_capture import (
    CaptureReadiness, beam_directions, decode_capture, validate_configuration,
)


def xyz(x=0, y=0, z=0):
    return dict(x=x, y=y, z=z)


def quaternion(x=0, y=0, z=0, w=1):
    return dict(x=x, y=y, z=z, w=w)


class StudyCaptureTests(unittest.TestCase):
    def setUp(self):
        self.head = dict(id='front', kind='tof', required=True,
                         mount_position=xyz(0, 0, -1.4), mount_rotation=quaternion(0, 1, 0, 0),
                         width=3, height=1, horizontal_fov_degrees=60, vertical_fov_degrees=45,
                         minimum_range=.1, maximum_range=4, interval_seconds=.1)
        self.configuration = dict(schema_version=1, id='test', sources=[self.head])
        self.record = dict(schema_version=1, configuration='test', source='front', kind='tof',
                           frame='study_front_optical', session='run', reset_sequence=0,
                           sequence=0, acquired_utc_s=10., simulation_time_s=1., capture_ms=2.,
                           health='ok', loaded=False, width=3, height=1,
                           position=xyz(1.4), root=xyz(), body_rotation=quaternion(),
                           rotation=quaternion(-.5, .5, -.5, .5), intrinsics=[],
                           self_geometry=dict(session='run', reset_sequence=0, seconds=10,
                                              nanoseconds=0, self_min=[xyz(-.1, -.1, -.1)],
                                              self_max=[xyz(.1, .1, .1)]))
        self.samples = [2., 4., 1.]
        self.states = [1, 2, 3]

    def decode(self, record=None, samples=None, states=None, now=10.2):
        return decode_capture(self.configuration, record or self.record,
                              self.samples if samples is None else samples,
                              self.states if states is None else states,
                              now, .5, 'run', 0, stride=1)

    def test_actual_mount_optical_axes_and_sparse_ray_semantics(self):
        observation = self.decode()
        # Body FLU identity, front optical Z is +ROS X; optical X points -ROS Y.
        np.testing.assert_allclose(observation.points[1], (5.4, 0, 0), atol=1e-6)
        self.assertGreater(observation.points[0, 1], 0)
        self.assertLess(observation.points[2, 1], 0)
        self.assertEqual(observation.hits.tolist(), [True, False, False])
        self.assertEqual(observation.clear_range.tolist(), [False, True, False])
        self.assertEqual(len(observation.points), 3)  # No cone interpolation.

    def test_invalid_zone_does_not_emit_free_ray(self):
        observation = self.decode(samples=[0, 4, 1], states=[0, 2, 3])
        self.assertEqual(len(observation.points), 2)

    def test_body_yaw_pitch_and_roll_preserve_actual_sensor_alignment(self):
        root_half = math.sqrt(.5)
        cases = [
            (quaternion(z=root_half, w=root_half), xyz(0, 1.4, 0),
             quaternion(-root_half, 0, 0, root_half), (0, 5.4, 0)),
            (quaternion(y=root_half, w=root_half), xyz(0, 0, -1.4),
             quaternion(-root_half, root_half, 0, 0), (0, 0, -5.4)),
            (quaternion(x=root_half, w=root_half), xyz(1.4),
             quaternion(0, root_half, 0, root_half), (5.4, 0, 0)),
        ]
        for body, position, optical, endpoint in cases:
            record = dict(self.record, body_rotation=body, position=position, rotation=optical)
            with self.subTest(body=body):
                observation = self.decode(record)
                np.testing.assert_allclose(observation.points[1], endpoint, atol=1e-6)

    def test_positive_downward_mount_tilt_points_below_body_horizontal(self):
        sine, cosine = math.sin(math.pi/12), math.cos(math.pi/12)
        self.head['mount_rotation'] = quaternion(0, cosine, -sine, 0)
        # Front optical orientation followed by -30 deg about optical X.
        self.record['rotation'] = quaternion(
            -.5*(cosine+sine), .5*(cosine+sine), .5*(sine-cosine), .5*(cosine-sine))
        observation = self.decode()
        np.testing.assert_allclose(observation.points[1], (1.4+4*math.cos(math.pi/6), 0, -2), atol=1e-6)

    def test_self_return_stops_at_load_and_does_not_reveal_background(self):
        observation = self.decode(samples=[0, 1, 0], states=[0, 3, 0])
        local = LocalDepthMap(MapSettings(resolution=.1, maximum_age=6))
        local.integrate(observation, 10)
        evidence = local.grid_evidence(10)
        self.assertIsNone(evidence.get((30, 0, 0)))  # Behind the 2.4 m self endpoint.
        self.assertFalse(observation.hits.any())

    def test_stale_future_wrong_reset_frame_mount_and_health_fail(self):
        changes = [dict(acquired_utc_s=9.69), dict(acquired_utc_s=10.21),
                   dict(reset_sequence=1), dict(frame='other'), dict(source='undeclared'),
                   dict(position=xyz(1.5)), dict(rotation=quaternion()),
                   dict(body_rotation=quaternion(w=2)), dict(health='lost')]
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.decode(dict(self.record, **change))

    def test_range_state_and_calibration_failures(self):
        for samples, states in [([2, 3, 1], [1, 2, 3]), ([2, 4, 1], [4, 2, 3]),
                                ([float('nan'), 4, 1], [1, 2, 3]),
                                ([2, 4, 1], [0, 2, 3]), ([.01, 4, 1], [1, 2, 3])]:
            with self.subTest(samples=samples, states=states), self.assertRaises(ValueError):
                self.decode(samples=samples, states=states)

    def test_configuration_rejects_duplicate_unknown_and_invalid_lens(self):
        for change in [dict(id='../../bad'), dict(kind='radar'), dict(width=0),
                       dict(mount_rotation=quaternion(w=0)), dict(interval_seconds=float('nan')),
                       dict(mass_kg=-1), dict(mass_kg=float('inf')),
                       dict(kind='camera')]:
            configuration = dict(self.configuration, sources=[dict(self.head, **change)])
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_configuration(configuration)
        with self.assertRaises(ValueError):
            validate_configuration(dict(self.configuration, sources=[self.head, self.head]))

    def test_housing_selection_preserves_legacy_rays_and_rejects_unsupported_models(self):
        legacy = self.decode()
        for model in (None, '', 'rear_box_v1'):
            with self.subTest(model=model):
                self.head['housing_model'] = model
                np.testing.assert_allclose(self.decode().points, legacy.points)
        self.head['kind'] = self.record['kind'] = 'lidar'
        legacy_lidar = self.decode()
        self.head['housing_model'] = 'below_aperture_box_v1'
        np.testing.assert_allclose(self.decode().points, legacy_lidar.points)
        for kind, model in (('lidar', 'unknown'), ('lidar', 0), ('lidar', False),
                            ('camera', 'below_aperture_box_v1'), ('tof', 'below_aperture_box_v1')):
            with self.subTest(kind=kind, model=model), self.assertRaisesRegex(ValueError, 'housing'):
                validate_configuration(dict(self.configuration, sources=[dict(self.head, kind=kind, housing_model=model)]))

    def test_required_source_loss_and_async_age_are_not_hidden(self):
        other = dict(self.head, id='near')
        configuration = dict(self.configuration, sources=[self.head, other])
        readiness = CaptureReadiness(configuration, 'run', 0)
        readiness.accept(self.record, self.samples, self.states, 10.1, .5)
        self.assertIsNone(readiness.oldest_required_stamp(10.1, .5, False))
        record = copy.deepcopy(dict(self.record, source='near', frame='study_near_optical', acquired_utc_s=10.1))
        record['self_geometry']['nanoseconds'] = 100000000
        readiness.accept(record, self.samples, self.states, 10.2, .5)
        self.assertEqual(readiness.oldest_required_stamp(10.2, .5, False), 10.)
        self.assertIsNone(readiness.oldest_required_stamp(10.51, .5, False))
        self.assertIsNone(readiness.oldest_required_stamp(10.2, .5, True))

    def test_reorder_marks_source_unhealthy_until_new_valid_acquisition(self):
        readiness = CaptureReadiness(self.configuration, 'run', 0)
        readiness.accept(self.record, self.samples, self.states, 10.1, .5)
        with self.assertRaises(ValueError):
            readiness.accept(self.record, self.samples, self.states, 10.1, .5)
        self.assertIsNone(readiness.oldest_required_stamp(10.1, .5, False))
        record = copy.deepcopy(dict(self.record, sequence=1, acquired_utc_s=10.2))
        record['self_geometry']['nanoseconds'] = 200000000
        readiness.accept(record, self.samples, self.states, 10.3, .5)
        self.assertEqual(readiness.oldest_required_stamp(10.3, .5, False), 10.2)

    def test_camera_invalid_is_unknown_and_never_a_range_clear_return(self):
        self.head.update(kind='camera', horizontal_fov_degrees=60,
                         vertical_fov_degrees=math.degrees(2*math.atan(math.tan(math.pi/6)/3)))
        focal = 3/(2*math.tan(math.pi/6))
        self.record.update(kind='camera', intrinsics=[focal, 0, 1, 0, focal, 0, 0, 0, 1])
        observation = decode_capture(self.configuration, self.record, [2, float('nan'), 1], None,
                                     10.1, .5, 'run', 0, stride=1)
        self.assertEqual(len(observation.points), 2)
        self.assertFalse(observation.clear_range.any())
        with self.assertRaises(ValueError):
            decode_capture(self.configuration, self.record, [2, float('inf'), 1], None,
                           10.1, .5, 'run', 0, stride=1)

    def test_lidar_rotation_grid_contains_backward_beams(self):
        directions = beam_directions(dict(self.head, kind='lidar', width=4, horizontal_fov_degrees=360))
        self.assertTrue((directions[:, 2] < 0).any())
        np.testing.assert_allclose(np.linalg.norm(directions, axis=1), 1)

    def test_study_camera_uses_declared_range_instead_of_legacy_camera_limits(self):
        self.head.update(kind='camera', minimum_range=.05, maximum_range=20,
                         horizontal_fov_degrees=60,
                         vertical_fov_degrees=math.degrees(2*math.atan(math.tan(math.pi/6)/3)))
        focal = 3/(2*math.tan(math.pi/6))
        self.record.update(kind='camera', intrinsics=[focal, 0, 1, 0, focal, 0, 0, 0, 1])
        observation = decode_capture(self.configuration, self.record, [.1, 19, float('nan')], None,
                                     10.1, .5, 'run', 0, stride=1)
        self.assertEqual(len(observation.points), 2)
        np.testing.assert_allclose(observation.points[1], (20.4, 0, 0), atol=1e-6)
        for values in ([.01, 19, float('nan')], [.1, 21, float('nan')]):
            with self.assertRaises(ValueError):
                decode_capture(self.configuration, self.record, values, None, 10.1, .5, 'run', 0, stride=1)

    def test_camera_self_filter_preserves_gaps_and_ray_endpoints(self):
        self.head.update(kind='camera', horizontal_fov_degrees=60,
                         vertical_fov_degrees=math.degrees(2*math.atan(math.tan(math.pi/6)/3)))
        focal = 3/(2*math.tan(math.pi/6))
        self.record.update(kind='camera', intrinsics=[focal, 0, 1, 0, focal, 0, 0, 0, 1])
        original = decode_capture(self.configuration, self.record, [2, 2, 2], None,
                                  10.1, .5, 'run', 0, stride=1)
        geometry = self.record['self_geometry']
        geometry['self_min'] = [dict(zip('xyz', point-.001)) for point in original.points[::2]]
        geometry['self_max'] = [dict(zip('xyz', point+.001)) for point in original.points[::2]]
        filtered = decode_capture(self.configuration, self.record, [2, 2, 2], None,
                                  10.1, .5, 'run', 0, stride=1)
        self.assertEqual(filtered.hits.tolist(), [False, True, False])
        np.testing.assert_array_equal(filtered.points, original.points)
        np.testing.assert_array_equal(filtered.ranges, original.ranges)
