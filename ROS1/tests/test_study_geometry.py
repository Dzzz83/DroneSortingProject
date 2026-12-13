"""Conservative body/load geometry and explicit bounded startup-prior contracts."""
import itertools
import json
import math
import unittest

import numpy as np

from drone_sorting.mapping.study_geometry import AssemblyShape, BodyBox, StartupBay, check_sweep


class StudyGeometryTests(unittest.TestCase):
    def shape(self, low=(-1.5, -.1, -.1), high=(1.5, .1, .1)):
        return AssemblyShape([BodyBox('body', np.array(list(itertools.product(*zip(low, high)))))], False)

    def test_current_box_excludes_partial_and_future_cells(self):
        shape = self.shape((0, 0, 0), (.45, .5, .5))
        cells = {(0, 0, 0), (1, 0, 0), (2, 0, 0)}
        inside = shape.interior_cells(cells, (0, 0, 0), (0, 0, 0, 1), .25)
        self.assertEqual(inside, {(0, 0, 0)})

    def test_interior_uses_rotated_box_and_translated_root(self):
        shape = self.shape((-1, -.3, -.3), (1, .3, .3))
        orientation = (0, 0, math.sin(math.pi/8), math.cos(math.pi/8))
        cells = {(5, 1, 0), (6, 1, 0), (5, -2, 0)}
        self.assertEqual(shape.interior_cells(cells, (1, 0, 0), orientation, .25), {(5, 1, 0)})

    def test_rotating_long_body_checks_intermediate_arc_not_just_endpoints(self):
        shape = self.shape()
        root_half = math.sqrt(.5)
        cells = shape.swept_cells((0, 0, 2), (0, 0, 0, 1), (0, 0, 2),
                                  (0, 0, root_half, root_half), .1, margin=0)
        obstacle = (10, 10, 20)  # 45-degree tip; both endpoint orientations miss it.
        self.assertIn(obstacle, cells)
        evidence = dict.fromkeys(cells, 'free')
        evidence[obstacle] = 'occupied'
        self.assertFalse(check_sweep(cells, evidence, .1)['clear'])

    def test_pitch_and_load_extend_vertical_sweep(self):
        shape = self.shape()
        root_half = math.sqrt(.5)
        cells = shape.swept_cells((0, 0, 2), (0, 0, 0, 1), (0, 0, 2),
                                  (0, root_half, 0, root_half), .1, margin=0)
        self.assertLess(min(cell[2] for cell in cells), 10)

    def test_rotated_component_does_not_fill_its_world_aabb_empty_corners(self):
        angle = math.pi/8
        orientation = (0, 0, math.sin(angle), math.cos(angle))
        cells = self.shape().swept_cells((0, 0, 2), orientation, (0, 0, 2), orientation, .1, margin=0)
        self.assertNotIn((10, -10, 20), cells)
        self.assertIn((10, 10, 20), cells)

    def test_continuous_bay_bound_does_not_grow_with_motion(self):
        shape = self.shape()
        bay = StartupBay((0, 0, 0), shape.radius+.5)
        self.assertTrue(shape.fits_bay((0, 0, 0), (0, 0, 0), .25, bay))
        self.assertFalse(shape.fits_bay((0, 0, 0), (1, 0, 0), .25, bay))

    def test_geometry_report_uses_json_serializable_scalars(self):
        shape = self.shape()
        cells = shape.swept_cells((0, 0, 0), (0, 0, 0, 1), (.25, 0, 0), (0, 0, 0, 1), .25)
        bay = StartupBay((0, 0, 0), 3)
        report = dict(contained=shape.fits_bay((0, 0, 0), (.25, 0, 0), .25, bay),
                      screening=check_sweep(cells, {}, .25))
        decoded = json.loads(json.dumps(report))
        self.assertIs(decoded['contained'], True)
        self.assertIsInstance(decoded['screening']['unknown_samples'][0][0], int)

    def test_unknown_blocks_and_explicit_bay_does_not_override_occupied(self):
        cells = {(0, 0, 0), (1, 0, 0)}
        self.assertFalse(check_sweep(cells, {}, .1)['clear'])
        bay = StartupBay((0, 0, 0), 1)
        self.assertTrue(check_sweep(cells, {}, .1, bay)['clear'])
        self.assertFalse(check_sweep(cells, {(1, 0, 0): 'occupied'}, .1, bay)['clear'])
        self.assertFalse(check_sweep(cells | {(20, 0, 0)}, {}, .1, bay)['clear'])

    def test_entire_voxel_must_fit_inside_surveyed_region(self):
        bay = StartupBay((0, 0, 0), 1)
        self.assertFalse(bay.contains_cell((9, 0, 0), .1))
        self.assertTrue(bay.contains_cell((8, 0, 0), .1))

    def test_sweep_bounds_and_invalid_poses_refuse(self):
        for end, quaternion in [((1e6, 0, 0), (0, 0, 0, 1)), ((0, 0, 0), (0, 0, 0, 0))]:
            with self.subTest(end=end), self.assertRaises(ValueError):
                self.shape().swept_cells((0, 0, 0), (0, 0, 0, 1), end, quaternion, .1)

    def test_survey_provenance_reset_configuration_and_static_assumption(self):
        record = dict(schema_version=1, source='fixture_collider_survey', static_world=True,
                      session='run', reset_sequence=0, configuration='test', acquired_utc_s=1.,
                      center_ros=dict(x=0, y=0, z=0), radius_m=2.)
        self.assertEqual(StartupBay.from_capture(record, 'run', 0, 'test', 2).radius, 2.)
        for change in [dict(reset_sequence=1), dict(configuration='other'), dict(static_world=False),
                       dict(acquired_utc_s=3), dict(radius_m=float('nan'))]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                StartupBay.from_capture(dict(record, **change), 'run', 0, 'test', 2)
