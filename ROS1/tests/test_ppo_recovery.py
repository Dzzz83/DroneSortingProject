"""Recovery features use measured history and elapsed simulation time."""
import math
import unittest

import numpy as np
from drone_sorting.mapping.ppo_recovery import RecoveryMemory


class RecoveryTests(unittest.TestCase):
    def test_hold_turn_wrap_duplicates_and_invalid_time(self):
        history = RecoveryMemory()
        history.record((0, 0), math.radians(179), 0., 20.)
        np.testing.assert_array_equal(history.features(), np.zeros(4))
        history.record((0, 0), math.radians(-179), 1., 20.)
        self.assertAlmostEqual(float(history.features()[2]), 2 / 720., places=6)
        history.record((5, 5), 0., 1., 0.)
        self.assertEqual(len(history.samples), 2)
        self.assertEqual(history.features()[1], 0.)
        self.assertEqual(history.features()[3], 0.)
        for now in (-1., math.nan, math.inf):
            with self.assertRaises(ValueError):
                history.record((0, 0), 0., now, 20.)

    def test_revisits_require_departure_and_stationary_hold_does_not_add(self):
        history = RecoveryMemory()
        for i, x in enumerate((0., .1, .5, 0., .1, .6, 0.)):
            history.record((x, 0), 0., float(i), 20.)
        self.assertAlmostEqual(float(history.features()[1]), 2 / 3, places=6)
        for i in range(7, 30):
            history.record((0., 0), 0., float(i), 20.)
        self.assertAlmostEqual(float(history.features()[1]), 2 / 3, places=6)
        history.record((0., 0), 0., 61., 20.)
        self.assertEqual(history.features()[1], 0.)
        self.assertLessEqual(len(history.samples), 2)

    def test_progress_efficiency_and_irregular_window(self):
        history = RecoveryMemory()
        for now in (0., .3, 1.7, 4.3, 10.1, 12.6):
            history.record((now, 0), 0., now, 20 - now)
        self.assertEqual(history.features()[0], 0.)
        self.assertEqual(history.features()[3], 1.)
        self.assertAlmostEqual(history.window(10.)[0][0], 2.6)

    def test_mirrored_circles_have_equal_features_except_signed_turn(self):
        results = []
        for sign in (-1, 1):
            history = RecoveryMemory()
            for i in range(401):
                now = i * .101
                angle = sign * now * 2 * math.pi / 5
                history.record((math.sin(angle), math.cos(angle)), angle, now, 20.)
            results.append(history.features())
        np.testing.assert_allclose(results[0][[0, 1, 3]], results[1][[0, 1, 3]], atol=1e-6)
        self.assertAlmostEqual(results[0][2], -results[1][2])
        self.assertGreater(results[1][1], 0.)
        self.assertLess(results[1][3], .01)


if __name__ == '__main__':
    unittest.main()
