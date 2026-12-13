"""A reservation covers current solids only. Swept unknowns still block."""
import itertools
import unittest

import numpy as np

from drone_sorting.mapping.depth_map import EvidenceGrid, LocalDepthMap
from drone_sorting.mapping.kinematic_clearance import (DirectionalClearance, FirstStopClearance,
                                                        KinematicClearance, screen_first_step)
from drone_sorting.mapping.study_geometry import AssemblyShape, BodyBox


def box(name, low, high):
    return BodyBox(name, np.array(list(itertools.product(*zip(low, high)))))


class KinematicClearanceTests(unittest.TestCase):
    def setUp(self):
        self.local = LocalDepthMap()
        self.local.bounds = ((-8, 7),)*3
        self.states = np.ones((16, 16, 16), dtype=np.uint8)
        self.shape = AssemblyShape([box('aircraft', (-.45, -.45, -.45), (.45, .45, .45)),
                                    box('gripper', (-.1, -.1, -.7), (.1, .1, -.45))], False)
        self.start = (0., 0., 0.)
        self.rotation = (0., 0., 0., 1.)

    def grid(self):
        return EvidenceGrid(self.local.bounds, self.states.copy(), 1.)

    def clearance(self):
        return KinematicClearance(self.local, self.grid(), self.shape, self.start, self.rotation)

    def test_only_whole_unknown_current_cells_can_be_reserved(self):
        self.states[8, 8, 8] = 0
        grid = self.grid()
        query = KinematicClearance(self.local, grid, self.shape, self.start, self.rotation)
        self.assertTrue(query.volume_free(self.start))
        self.assertIsNone(grid.get((0, 0, 0)))
        self.states[8, 8, 8] = 2
        self.assertFalse(self.clearance().volume_free(self.start))
        self.states[8, 8, 8] = 1
        self.states[9, 8, 8] = 0
        self.assertFalse(self.clearance().volume_free(self.start))

    def test_corner_and_new_swept_volume_block(self):
        for state in (0, 2):
            self.states[11, 10, 10] = state
            query = self.clearance()
            self.assertTrue(query.volume_free(self.start))
            self.assertFalse(query.sweep_free(self.start, (.1, 0, 0)))
            self.assertTrue(query.sweep_free(self.start, (-.1, 0, 0)))

    def test_gripper_and_invalid_shape(self):
        self.states[8, 8, 4] = 2
        self.assertFalse(self.clearance().volume_free(self.start))
        self.shape = AssemblyShape(self.shape.boxes[:1], False)
        with self.assertRaises(ValueError):
            self.clearance()

    def test_screen_follows_goal_without_extending_a_short_move(self):
        for target in (.05, 5.):
            result = screen_first_step(self.local, self.grid(), self.shape, self.start,
                                       self.rotation, (0, target, 0))
            self.assertEqual(result['goal'], (0, min(.1, target), 0))
            self.assertTrue(result['direct_clear'])

    def directional(self, position=None):
        return DirectionalClearance(self.local, self.grid(), self.shape,
                                    position or self.start, self.rotation)

    def test_each_face_needs_fresh_evidence_even_in_same_voxel(self):
        for axis, sign in itertools.product(range(3), (-1, 1)):
            with self.subTest(axis=axis, sign=sign):
                end = [0., 0., 0.]
                end[axis] = sign*.01
                index = [8, 8, 8]
                index[axis] = 10 if sign > 0 else 5
                if axis == 2 and sign < 0:
                    index[2] = 4  # lower gripper face
                self.states[tuple(index)] = 0
                query = self.directional()
                self.assertEqual(query.check(end, validated=True)['reason'], 'leading_unknown')
                self.assertTrue(query.check(self.start, validated=True)['direct_clear'])
                self.states[tuple(index)] = 2
                self.assertEqual(self.directional().check(end, validated=True)['reason'], 'occupied')
                self.states[tuple(index)] = 1

    def test_unknown_behind_can_expire_only_after_validation(self):
        self.states[5, 6, 8] = 0
        query = self.directional()
        end = (0., .1, 0.)
        self.assertEqual(query.check(end)['reason'], 'initial_unknown')
        self.assertTrue(query.check(end, validated=True)['direct_clear'])
        self.assertIsNone(query.evidence.get((-3, -2, 0)))
        self.states[5, 6, 8] = 2
        self.assertEqual(self.directional().check(end, validated=True)['reason'], 'occupied')

    def test_reversal_rechecks_departed_space_and_preserves_gaps(self):
        self.states[8, 5, 8] = 0
        query = self.directional((0., .1, 0.))
        self.assertEqual(query.check(self.start, validated=True)['reason'], 'leading_unknown')
        self.assertEqual(query.check((.1, .2, 0.))['reason'], 'invalid_axis')
        self.states.fill(1)
        package = box('package', (-.2, -.2, -1.6), (.2, .2, -1.4))
        self.shape = AssemblyShape([*self.shape.boxes, package], True)
        self.states[8, 8, 3] = 2  # overlaps the margin on the package
        self.assertEqual(self.directional().check(self.start)['box'], 'package')
        self.states.fill(1)
        self.states[10, 10, 2] = 2  # outside both narrow lower boxes
        self.assertTrue(self.directional().check(self.start)['direct_clear'])

    def test_only_applied_motion_advances_validation_and_reset_discards_it(self):
        trial = FirstStopClearance('run', 0, self.shape, self.start)
        feedback = dict(session='run', reset_sequence=0, stopped=True, sequence=1,
                        stop_reason='requested_stop', queued_segments=0, stamp_ms=1000,
                        position=dict(x=0., y=0., z=0.), applied_distance=0.)

        def screen(ready=True):
            return trial.screen(self.local, self.grid(), self.rotation, (0., 1., 0.), feedback, 1., ready)

        self.states[8, 11, 8] = 0
        self.assertEqual(screen()['reason'], 'leading_unknown')
        self.assertIsNone(trial.authorized_end)
        self.states.fill(1)
        self.assertTrue(screen()['direct_clear'])
        self.assertEqual(trial.confirmed, self.start)
        feedback.update(sequence=2, position=dict(x=0., y=.05, z=0.), applied_distance=.05)
        self.assertTrue(screen()['direct_clear'])
        self.assertEqual(trial.confirmed, (0., .05, 0.))
        self.states[5, 6, 8] = 0
        self.assertEqual(screen(False)['reason'], 'stale_sources')
        self.assertTrue(screen()['direct_clear'])
        feedback.update(reset_sequence=1)
        self.assertFalse(screen()['direct_clear'])
        self.assertIsNone(trial.confirmed)
        feedback.update(reset_sequence=0)
        self.assertEqual(screen()['reason'], 'initial_unknown')

    def test_access_shortens_before_unknown_but_holds_for_occupied(self):
        self.states[8, 11, 8] = 0
        query = self.directional()
        result = query.access_step((0., .1, 0.))
        self.assertTrue(result['direct_clear'])
        self.assertLessEqual(result['goal'][1], .05)
        self.assertGreater(result['goal'][1], .0499)
        self.states[8, 11, 8] = 2
        self.assertEqual(self.directional().access_step((0., .1, 0.))['reason'], 'occupied')

    def test_second_leg_waits_for_stop_then_requires_its_own_leading_slab(self):
        trial = FirstStopClearance('run', 0, self.shape, self.start, second_stop=True)
        status = dict(session='run', reset_sequence=0, stopped=True, sequence=1,
                      stop_reason='requested_stop', queued_segments=0, position=dict(x=0., y=0., z=0.),
                      applied_distance=0.)

        def screen(ms):
            status['stamp_ms'] = ms
            return trial.screen(self.local, self.grid(), self.rotation, (0., 1., 0.), status, ms/1000, True)

        end = screen(1000)['goal']
        status.update(sequence=2, position=dict(x=0., y=end[1], z=0.), applied_distance=end[1])
        self.states[5, 6, 8] = 0
        for ms in range(1500, 8500, 500):
            self.assertEqual(screen(ms)['goal'], end)
        self.states[8, 11, 8] = 0
        result = screen(8500)
        self.assertEqual(result['reason'], 'leading_unknown')
        self.assertAlmostEqual(result['goal'][1], .2)
        self.assertEqual(trial.confirmed, end)
        self.states[8, 11, 8] = 1
        self.assertTrue(screen(8600)['direct_clear'])
        self.assertFalse(screen(9200)['direct_clear'])
        self.assertIsNone(trial.confirmed)
