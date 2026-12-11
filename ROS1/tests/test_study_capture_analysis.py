"""Independent fixture-plane comparison must detect errors without penalizing occlusion."""
import unittest
import json
import math
import itertools
from pathlib import Path
import tempfile

import numpy as np

from analyze_study_capture import calibration_errors, maneuver_screen, read_records, verify_response
from drone_sorting.mapping.observations import RayObservation
from drone_sorting.mapping.study_geometry import AssemblyShape, BodyBox


class StudyCalibrationTests(unittest.TestCase):
    def test_current_envelope_diagnostic_never_promotes_unknown_to_free(self):
        shape = AssemblyShape([BodyBox('body', np.array(list(itertools.product((-.1, .1), repeat=3))))], False)
        record = dict(root=dict(x=0, y=0, z=2), body_rotation=dict(x=0, y=0, z=0, w=1))
        checks = maneuver_screen(shape, record, {}, .25, None)
        for check in checks.values():
            sensor = check['sensor_only']
            self.assertFalse(sensor['clear'])
            self.assertGreater(sensor['unknown_in_current_envelope'], 0)
            self.assertGreater(sensor['unknown_outside_current_envelope'], 0)
            self.assertEqual(sensor['unknown'], sensor['unknown_in_current_envelope']+sensor['unknown_outside_current_envelope'])

    def response_fixture(self):
        physical = []
        for index, distance in enumerate((0., 1., .4)):
            physical.append(dict(flight=dict(reason='study_response', stopped=index == 2,
                position=dict(x=distance, y=0, z=0),
                linear_velocity=dict(x=.5 if index == 0 else 0, y=0, z=0),
                angular_velocity=dict(x=0, y=0, z=0), simulation_time_s=float(index), stamp_utc_s=10.+index)))
            physical[-1]['flight']['orientation'] = dict(x=0, y=0, z=0, w=1)
        response = dict(brake_start_ros=dict(x=0, y=0, z=0), stop_displacement_m=1.,
                        requested_speed_m_s=.5, actual_brake_speed_m_s=.5, stop_simulation_s=2., stop_wall_s=2.)
        return response, physical

    def test_braking_verification_uses_peak_excursion_not_final_displacement(self):
        response, physical = self.response_fixture()
        self.assertEqual(verify_response(response, physical)['independent_stop_displacement_m'], 1.)
        with self.assertRaises(ValueError):
            verify_response(dict(response, stop_displacement_m=.4), physical)

    def test_braking_report_cannot_claim_unobserved_stop_or_timing(self):
        response, physical = self.response_fixture()
        for change in [dict(stop_simulation_s=.1), dict(stop_wall_s=.1), dict(actual_brake_speed_m_s=.1),
                       dict(stop_wall_s=float('nan'))]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_response(dict(response, **change), physical)
        physical[-1]['flight']['stopped'] = False
        with self.assertRaises(ValueError):
            verify_response(response, physical)

    def test_braking_envelope_reports_tilt_cross_track_and_height_without_becoming_a_bound(self):
        response, physical = self.response_fixture()
        physical[1]['flight']['position'].update(y=.2, z=.1)
        physical[1]['flight']['orientation'] = dict(x=math.sin(math.radians(10)), y=0, z=0,
                                                   w=math.cos(math.radians(10)))
        response['stop_displacement_m'] = math.sqrt(1.05)
        result = verify_response(response, physical)
        self.assertAlmostEqual(result['maximum_braking_tilt_degrees'], 20.)
        self.assertAlmostEqual(result['maximum_braking_cross_track_m'], .2)
        self.assertAlmostEqual(result['maximum_braking_height_deviation_m'], .1)
        physical[1]['flight']['orientation']['x'] = float('nan')
        with self.assertRaisesRegex(ValueError, 'orientation'):
            verify_response(response, physical)

    def test_source_prefixes_do_not_duplicate_or_misclassify_records(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for name in ('front', 'front-left'):
                (folder/(name+'-000000.json')).write_text(json.dumps(dict(
                    source=name, sequence=0, acquired_utc_s=10)))
            records = read_records(folder, {'front': {}, 'front-left': {}})
            self.assertEqual(len(records), 2)
            self.assertEqual({record['source'] for _, record in records}, {'front', 'front-left'})

    def observation(self, origin, point):
        return RayObservation(10, tuple(origin), (0, 0, 0, 1), tuple(origin),
                              np.array([point]), np.array([np.linalg.norm(np.array(point)-origin)]),
                              np.array([True]), np.array([False]))

    def test_independent_wall_plane_detects_range_error(self):
        correct = calibration_errors(self.observation((-200, -200, 3), (-200, -204.9, 3)))
        self.assertEqual(correct['wall']['samples'], 1)
        self.assertAlmostEqual(correct['wall']['maximum_error_m'], 0)
        wrong = calibration_errors(self.observation((-200, -200, 3), (-200, -204.8, 3)))
        self.assertAlmostEqual(wrong['wall']['maximum_error_m'], .1)

    def test_floor_surface_and_intervening_support_are_distinguished(self):
        floor = calibration_errors(self.observation((-200, -200, 3), (-202, -200, 0)))
        self.assertEqual(floor['floor']['samples'], 1)
        self.assertAlmostEqual(floor['floor']['maximum_error_m'], 0)
        self.assertEqual(floor['wall']['samples'], 0)  # Parallel rays never intersect the wall.
        support = calibration_errors(self.observation((-200, -200, 3), (-194, -200, .5)))
        self.assertEqual(support['floor']['samples'], 0)
