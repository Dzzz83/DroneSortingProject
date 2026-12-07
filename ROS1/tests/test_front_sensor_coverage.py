"""Replay-only component clearance: irrelevant gaps versus real swept conflicts."""
import itertools
import unittest
from types import SimpleNamespace

import numpy as np

from analyze_front_sensor_coverage import assumed_start_evidence, compare_translation, self_bounds


class FrontSensorCoverageTests(unittest.TestCase):
    def setUp(self):
        self.local = SimpleNamespace(settings=SimpleNamespace(resolution=.25),
                                     bounds=((-12, 12),)*3)
        self.boxes = [(np.array([x, 0., 0.]), np.array([x+.25, .25, .25]))
                      for x in (0., 1.)]
        # Only the two component corridors are known. The intervening air stays unknown.
        self.evidence = {(x,y,0): 'free' for x,y in itertools.product((0,4), range(3))}
        self.shift = np.array([0., .5, 0.])

    def test_unknown_gap_outside_components_does_not_block(self):
        result = compare_translation(self.local, self.evidence, self.boxes, self.shift)
        self.assertFalse(result['enclosing_box_forward_clear'])
        self.assertTrue(result['component_boxes_forward_clear'])

    def test_occupied_component_corridor_blocks(self):
        self.evidence[(4,1,0)] = 'occupied'
        self.assertFalse(compare_translation(self.local, self.evidence, self.boxes,
                                            self.shift)['component_boxes_forward_clear'])

    def test_unknown_newly_entered_corridor_blocks(self):
        del self.evidence[(4,2,0)]
        self.assertFalse(compare_translation(self.local, self.evidence, self.boxes,
                                            self.shift)['component_boxes_forward_clear'])

    def test_missing_shape_is_rejected(self):
        with self.assertRaises(ValueError):
            compare_translation(self.local, self.evidence, [], self.shift)

    def test_conditional_start_prior_preserves_obstacle_and_new_unknowns(self):
        evidence = {(0,0,0): 'occupied'}
        prior = assumed_start_evidence(self.local, evidence, self.boxes)
        self.assertEqual(prior[(0,0,0)], 'occupied')
        self.assertEqual(prior[(4,0,0)], 'free')
        self.assertNotIn((4,1,0), prior)
        self.assertEqual(evidence, {(0,0,0): 'occupied'})

    def geometry_record(self):
        return dict(seconds=10, nanoseconds=1, self_geometry=dict(
            seconds=10, nanoseconds=1, self_min=[dict(x=0,y=0,z=0)],
            self_max=[dict(x=1,y=1,z=1)]))

    def test_incomplete_geometry_cannot_drop_a_body_component(self):
        data = self.geometry_record()
        data['self_geometry']['self_max'] = []
        with self.assertRaises(ValueError):
            self_bounds(data)

    def test_geometry_from_another_capture_is_rejected(self):
        data = self.geometry_record()
        data['self_geometry']['nanoseconds'] = 2
        with self.assertRaises(ValueError):
            self_bounds(data)

    def test_invalid_geometry_is_rejected(self):
        for invalid in (float('nan'), -1):
            data = self.geometry_record()
            data['self_geometry']['self_max'][0]['x'] = invalid
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self_bounds(data)
