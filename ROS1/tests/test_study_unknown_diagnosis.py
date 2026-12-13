"""Independent geometric fixtures for forensic ray evidence, never map approval."""
import itertools
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from study_unknown_diagnosis import ray_cell_visits, termination_causes, view_masks, diagnose, explain_probe, unresolved_checks


class UnknownDiagnosisTests(unittest.TestCase):
    def visits(self, direction, length=10):
        cells = list(itertools.product(range(-2, 3), repeat=3))
        result = {}
        for rows, rays, distances in ray_cell_visits(
                np.array((.5, .5, .5)), np.array([direction], dtype=float),
                np.array([length]), cells, 1.):
            for row, ray, distance in zip(rows, rays, distances):
                self.assertEqual(ray, 0)
                result[cells[row]] = distance
        return result

    def test_parallel_ray_visits_only_its_row_and_respects_endpoint(self):
        result = self.visits((1, 0, 0), 1.)
        self.assertEqual(set(result), {(0, 0, 0), (1, 0, 0)})
        self.assertAlmostEqual(result[(1, 0, 0)], .5)

    def test_diagonal_corner_touch_does_not_fill_neighbor_voxels(self):
        result = self.visits((1, 1, 1))
        self.assertEqual(set(result), {(0, 0, 0), (1, 1, 1), (2, 2, 2)})

    def test_ray_entering_inventory_from_outside_and_ray_missing_it(self):
        cells = [(2, 0, 0), (3, 0, 0)]
        visits = list(ray_cell_visits(np.array((0., .5, .5)),
            np.array(((1., 0, 0), (0, 1., 0))), np.array((10., 10.)), cells, 1.))
        self.assertEqual([(int(row), int(ray), float(distance))
                          for rows, rays, distances in visits
                          for row, ray, distance in zip(rows, rays, distances)], [(0, 0, 2.), (1, 0, 3.)])

    def test_invalid_self_external_and_reserve_remain_distinct(self):
        states = np.array([0, 3, 1, 3, 2])
        distances = np.array([0., 1., 1., 2.05, 15.])
        reasons = termination_causes(states, distances, np.array([2.]*5), True)
        self.assertEqual(reasons.tolist(), ['invalid_camera_depth', 'self_return_before_cell',
            'external_return_before_cell', 'endpoint_reserve', 'integration_trace_required'])

    def test_camera_optical_depth_and_lidar_euclidean_range(self):
        record = dict(position=dict(x=0, y=0, z=0), rotation=dict(x=0, y=0, z=0, w=1))
        camera = dict(kind='camera', minimum_range=.2, maximum_range=2.,
                      horizontal_fov_degrees=120, vertical_fov_degrees=90)
        angular, usable = view_masks(np.array([(1.5, 0, 1.5), (0, 0, -1), (0, 0, .1)]), record, camera)
        self.assertEqual(angular.tolist(), [True, False, True])
        self.assertEqual(usable.tolist(), [True, False, False])
        lidar = dict(camera, kind='lidar', horizontal_fov_degrees=360)
        _, usable = view_masks(np.array([(1.5, 0, 1.5)]), record, lidar)
        self.assertFalse(usable[0])

    def test_snapshot_cannot_substitute_unloaded_records(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            # Reuse a validated repository config; no synthetic lens bypass.
            configuration = Path(__file__).resolve().parents[1]/'package/config/sensor_study/warehouse-three-lidar-housing-v1.json'
            (root/'configuration.json').write_bytes(configuration.read_bytes())
            (root/'top-000000.json').write_text(json.dumps(dict(source='top', sequence=0,
                acquired_utc_s=10., loaded=False)))
            with self.assertRaisesRegex(ValueError, 'attachment throughout'):
                diagnose(root, root/'output', snapshot_only=True)

    def test_probe_does_not_guess_historical_identity_or_hide_render_disagreement(self):
        self.assertIsNone(explain_probe(dict(cause='invalid_camera_depth')))
        sample = dict(mechanism='render_no_surface', first_hit='Package', payload=True,
                      mesh_status='front_face_intersection')
        result = explain_probe(dict(same_acquisition_probe=sample))
        self.assertEqual(result['status'], 'unresolved render/geometry disagreement')
        sample['mesh_status'] = 'misses_child_mesh'
        result = explain_probe(dict(same_acquisition_probe=sample))
        self.assertTrue(result['status'].startswith('confirmed'))

    def test_probe_cannot_hide_a_separate_integration_gap(self):
        checks = unresolved_checks(['integration_trace_required', 'invalid_lidar_return'], [], True)
        self.assertEqual(checks, ['inspect exact endpoint voxel/reserve/filter/history'])

    def test_empty_unknown_inventory_has_no_ray_visits(self):
        result = list(ray_cell_visits(np.zeros(3), np.array([(1., 0, 0)]), np.ones(1), [], .25))
        self.assertEqual(result, [])


if __name__ == '__main__':
    unittest.main()
