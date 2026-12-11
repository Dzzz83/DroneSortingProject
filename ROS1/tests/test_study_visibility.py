"""Phase diagnostics cannot invent rays, free space or frame-aligned target poses."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from analyze_study_capture import verify_physical_trace
from analyze_study_visibility import analyze, sampled_visibility, region_evidence, targets_for_capture
from drone_sorting.mapping.observations import RayObservation


def target(low=(2, -.1, -.1), high=(3, .1, .1), kind='external_surface'):
    return dict(name='target', kind=kind, minimum_ros=dict(zip('xyz', low)), maximum_ros=dict(zip('xyz', high)))


class StudyVisibilityTests(unittest.TestCase):
    def test_challenge_metadata_rejects_unsupported_case_phase_and_offsets(self):
        setup = dict(schema_version=1, phase='LoadedLift', challenge='ThinPost', challenge_lateral_offset_m=0.)
        changes = [dict(challenge='unmodeled'), dict(phase='PickupApproach')]
        changes += [dict(challenge_lateral_offset_m=value) for value in (.21, float('nan'), True, '0.1')]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for change in changes:
                (folder/'visibility-fixture.json').write_text(json.dumps(dict(setup, **change)))
                with self.subTest(change=change), self.assertRaises(ValueError):
                    analyze(folder)
            for offset in (-.20000000298023224, .20000000298023224):
                (folder/'visibility-fixture.json').write_text(json.dumps(dict(setup, challenge_lateral_offset_m=offset)))
                # Valid float32 boundary passes metadata checks and reaches the
                # intentionally absent capture files in this metadata-only fixture.
                with self.subTest(offset=offset), self.assertRaises(FileNotFoundError):
                    analyze(folder)

    def observation(self, points, hits, clear):
        points = np.array(points, dtype=float).reshape(-1, 3)
        return RayObservation(10., (0, 0, 0), (0, 0, 0, 1), (0, 0, 0), points,
                              np.linalg.norm(points, axis=1), np.array(hits, dtype=bool), np.array(clear, dtype=bool))

    def test_endpoints_and_segment_crossings_preserve_self_and_clear_semantics(self):
        observation = self.observation([(1, 0, 0), (2.5, 0, 0), (2.5, 0, 0), (4, 0, 0), (4, 1, 0)],
                                       [True, True, False, False, True], [False, False, False, True, False])
        result = sampled_visibility(observation, target())
        self.assertEqual(result, dict(sampled_segments_crossing=3, external_surface_endpoints=1,
                                      self_surface_endpoints=1))

    def test_parallel_rays_do_not_fill_a_cone_and_empty_capture_stays_empty(self):
        observation = self.observation([(4, 0, 0)], [False], [True])
        result = sampled_visibility(observation, target((2, 1, 0), (3, 1.1, .1)))
        self.assertEqual(result['sampled_segments_crossing'], 0)
        empty = sampled_visibility(self.observation([], [], []), target())
        self.assertEqual(sum(empty.values()), 0)

    def test_surface_endpoint_and_segment_use_same_diagnostic_tolerance(self):
        result = sampled_visibility(self.observation([(1.99, 0, 0)], [True], [False]), target())
        self.assertEqual(result['external_surface_endpoints'], 1)
        self.assertEqual(result['sampled_segments_crossing'], 1)

    def test_known_target_geometry_never_turns_unknown_voxels_free(self):
        counts = region_evidence(target((0, 0, 0), (.19, .09, .09), kind='volume'),
                                 {(0, 0, 0): 'occupied'}, .1)
        self.assertEqual(counts, dict(free=0, occupied=1, unknown=1))
        with self.assertRaises(ValueError):
            region_evidence(target((0, 0, 0), (100, 100, 100)), {}, .1)

    def test_wrong_target_bounds_and_nonfinite_targets_fail(self):
        for bad in [target((0, 0, 0), (0, 1, 1)), target((float('nan'), 0, 0)), target(kind='free_space')]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                sampled_visibility(self.observation([], [], []), bad)

    def test_target_pose_must_come_from_same_capture_frame(self):
        physical = [dict(flight=dict(stamp_utc_s=10., simulation_time_s=1.), visibility_targets=[target()]),
                    dict(flight=dict(stamp_utc_s=11., simulation_time_s=2.), visibility_targets=[target()])]
        record = dict(acquired_utc_s=10.5, simulation_time_s=1.)
        self.assertEqual(targets_for_capture(physical, [10., 11.], record), [target()])
        with self.assertRaisesRegex(ValueError, 'Missing evaluator challenge'):
            targets_for_capture(physical, [10., 11.], record, required_target='challenge_obstacle')
        for change in [dict(acquired_utc_s=9.), dict(simulation_time_s=2.)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                targets_for_capture(physical, [10., 11.], dict(record, **change))
        physical[0]['visibility_targets'] = [target(), target()]
        with self.assertRaises(ValueError):
            targets_for_capture(physical, [10., 11.], record)
        physical[0]['visibility_targets'] = [target()]
        physical[0]['flight']['simulation_time_s'] = float('nan')
        with self.assertRaises(ValueError):
            targets_for_capture(physical, [10., 11.], record)

    def test_shared_physical_validation_rejects_fault_attachment_and_joint_changes(self):
        first = dict(session='run', reset_sequence=0, loaded=True, acquired_utc_s=10.)
        sample = dict(flight=dict(stamp_utc_s=10., unity_session_id='run', reset_sequence=0, state='HOLD'),
                      attached=True, collision=False, joint_error_m=0., joint_angle_error_degrees=0.)
        physical = [sample, dict(sample, flight=dict(sample['flight'], stamp_utc_s=11.))]
        verify_physical_trace(physical, first, 10.5)
        for change in [dict(attached=False), dict(collision=True), dict(joint_error_m=.02),
                       dict(joint_angle_error_degrees=1.)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_physical_trace([dict(sample, **change), physical[-1]], first, 10.5)
        broken = copy.deepcopy(physical)
        broken[1]['flight']['state'] = 'FAULT'
        with self.assertRaises(ValueError):
            verify_physical_trace(broken, first, 10.5)


if __name__ == '__main__':
    unittest.main()
