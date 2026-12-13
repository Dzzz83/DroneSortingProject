"""Density comparison must preserve query identity and report coverage losses."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from analyze_study_density import compare_queries, frame_metrics, valid_witnesses
from drone_sorting.mapping.study_capture import beam_directions


class StudyDensityTests(unittest.TestCase):
    def snapshot(self):
        return dict(root=[0, 0, 0], body_rotation=[0, 0, 0, 1], resolution_m=.1,
            session='run', reset_sequence=0,
            queries=[dict(name='forward', end=[.25, 0, 0], orientation=[0, 0, 0, 1],
                counts=dict(free=1, unknown=1, occupied=0),
                cells=[[0, 0, 0, 'unknown', False], [1, 0, 0, 'free', False]])])

    def test_gains_and_losses_are_both_reported(self):
        old = self.snapshot()
        new = copy.deepcopy(old)
        new['queries'][0]['cells'][0][3] = 'free'
        new['queries'][0]['cells'][1][3] = 'unknown'
        transitions = compare_queries(old, new)[0]['transitions']
        self.assertEqual(transitions['unknown_to_free'], [(0, 0, 0)])
        self.assertEqual(transitions['free_to_unknown'], [(1, 0, 0)])

    def test_pose_grid_and_run_mismatches_are_rejected(self):
        for key, value in [('root', [0, 0, .001]), ('body_rotation', [0, 0, 1, 0]),
                           ('resolution_m', .25), ('session', 'other'), ('reset_sequence', 1)]:
            with self.subTest(key=key):
                new = self.snapshot(); new[key] = value
                with self.assertRaisesRegex(ValueError, 'pose/grid/run'):
                    compare_queries(self.snapshot(), new)

    def test_different_query_cells_and_endpoints_are_rejected(self):
        for key, value in [('end', [0, .25, 0]), ('cells', [[2, 0, 0, 'free', False]])]:
            with self.subTest(key=key):
                new = self.snapshot(); new['queries'][0][key] = value
                with self.assertRaisesRegex(ValueError, 'query'):
                    compare_queries(self.snapshot(), new)

    def test_new_occupied_evidence_is_retained(self):
        new = self.snapshot(); new['queries'][0]['cells'][0][3] = 'occupied'
        self.assertEqual(compare_queries(self.snapshot(), new)[0]['transitions'],
                         {'unknown_to_occupied': [(0, 0, 0)]})

    def frames(self):
        return [dict(utc_s=i, monotonic_s=i+100, rendered_frame=i*10,
                     simulation_s=i*.5, fixed_s=i*.5) for i in range(4)]

    def test_rendered_rate_and_simulation_progress_use_wall_time(self):
        result = frame_metrics(self.frames(), 0, 3)
        self.assertEqual(result['achieved_fps'], 10)
        self.assertEqual(result['simulation_per_wall'], .5)

    def test_incomplete_and_non_increasing_observation_fails(self):
        with self.assertRaisesRegex(ValueError, 'bracket'):
            frame_metrics(self.frames()[1:], 0, 3)
        frames = self.frames(); frames[1]['rendered_frame'] = 0
        with self.assertRaisesRegex(ValueError, 'Non-increasing'):
            frame_metrics(frames, 0, 3)

    def test_density_rows_keep_cell_centered_angles_and_shift_old_elevations(self):
        elevations = {}
        for layers in (16, 32):
            head = dict(kind='lidar', width=128, height=layers,
                        horizontal_fov_degrees=360, vertical_fov_degrees=90)
            directions = beam_directions(head).reshape(layers, 128, 3)
            elevations[layers] = np.degrees(np.arcsin(directions[:, 0, 1]))
            self.assertAlmostEqual(elevations[layers][0], -45+45/layers)
            self.assertAlmostEqual(elevations[layers][-1], 45-45/layers)
        self.assertFalse(np.isclose(elevations[16][:, None], elevations[32]).any())

    def test_mismatched_first_hit_row_or_range_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'top-000000.json'
            np.array([2.], dtype='<f4').tofile(path.with_suffix('.f32'))
            path.with_suffix('.states').write_bytes(bytes([1]))
            record = dict(source='top', sequence=0, position=dict(x=0, y=0, z=0),
                          rotation=dict(x=0, y=0, z=0, w=1))
            head = dict(kind='lidar', width=1, height=1, maximum_range=15,
                        horizontal_fov_degrees=360, vertical_fov_degrees=90)
            for row, distance in [(1, 2.), (0, 3.)]:
                (path.parent/'first-hits.json').write_text(json.dumps([
                    dict(row=row, column=0, state=1, first_hit_distance_m=distance)]))
                with self.assertRaisesRegex(ValueError, 'first hit differs'):
                    valid_witnesses([(path, record)], {'top': head}, [(0, 0, 0)], .1)


if __name__ == '__main__':
    unittest.main()
