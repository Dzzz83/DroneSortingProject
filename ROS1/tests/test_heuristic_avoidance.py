"""Wall-following decisions without ROS messages or node startup."""

import unittest

from drone_sorting.control.heuristic_avoidance import HeuristicAvoidance


class HeuristicAvoidanceTests(unittest.TestCase):
    def setUp(self):
        self.avoidance = HeuristicAvoidance()
        self.target = (10, 0, 3)
        self.blocked_front = (.1, -1, -1, -1, -1, -1, -1)
        self.clear_sensors = (-1,) * 7

    def choose(self, position, sensors):
        return self.avoidance.choose_action(sensors, self.target, position)

    def begin_progress(self):
        self.now = 0.
        self.avoidance.observe_progress((0, 0, 3), self.target, self.now)

    def elapse(self, seconds, position=(0, 0, 3)):
        switched = False
        for _ in range(round(seconds * 4)):
            self.now += .25
            switched |= self.avoidance.observe_progress(position, self.target, self.now)
        return switched

    def test_switches_both_directions_once_per_full_interval(self):
        self.begin_progress()
        self.assertFalse(self.elapse(29.75))
        self.assertEqual(self.avoidance.preferred_direction, 'RIGHT')
        self.assertTrue(self.elapse(.25))
        self.assertEqual(self.avoidance.preferred_direction, 'LEFT')
        self.assertFalse(self.elapse(.25))
        self.assertTrue(self.elapse(29.75))
        self.assertEqual(self.avoidance.preferred_direction, 'RIGHT')

    def test_small_improvements_accumulate_and_restart_timeout_at_half_metre(self):
        self.begin_progress()
        self.elapse(10, (.2, 0, 3))
        self.elapse(10, (.4, 0, 3))
        self.assertEqual(self.avoidance.credited_distance, 10.)
        self.elapse(.25, (.5, 0, 3))
        self.assertEqual(self.avoidance.credited_distance, 9.5)
        self.assertEqual(self.avoidance.no_progress_seconds, 0.)
        self.assertFalse(self.elapse(29.75, (.5, 0, 3)))
        self.assertTrue(self.elapse(.25, (.5, 0, 3)))

    def test_oscillation_and_retracing_after_switch_do_not_credit_progress(self):
        self.begin_progress()
        for _ in range(3):
            self.elapse(5, (-2, 0, 3))
            self.elapse(5, (0, 0, 3))
        self.assertEqual(self.avoidance.preferred_direction, 'LEFT')
        self.assertEqual(self.avoidance.credited_distance, 10.)
        self.assertTrue(self.elapse(30))
        self.assertEqual(self.avoidance.preferred_direction, 'RIGHT')

    def test_pause_and_unobserved_clock_gaps_do_not_count(self):
        self.begin_progress()
        self.elapse(20)
        self.avoidance.pause_progress()
        self.now += 100
        self.assertFalse(self.avoidance.observe_progress((0, 0, 3), self.target, self.now))
        self.assertEqual(self.avoidance.no_progress_seconds, 20.)
        self.now += 100
        self.avoidance.observe_progress((0, 0, 3), self.target, self.now)
        self.now -= 10
        self.avoidance.observe_progress((0, 0, 3), self.target, self.now)
        self.assertEqual(self.avoidance.no_progress_seconds, 20.)
        self.assertTrue(self.elapse(10))

    def test_recovery_checks_preferred_side_and_preserves_history_across_bypasses(self):
        self.begin_progress()
        self.elapse(30)
        self.assertEqual(self.choose((0, 0, 3), self.blocked_front), 'LEFT')
        left_blocked = (.1, -1, -1, .1, -1, -1, -1)
        self.assertEqual(self.choose((0, 0, 3), left_blocked), 'HOLD')
        self.assertEqual(self.avoidance.preferred_direction, 'LEFT')
        self.assertEqual(self.choose((0, 0, 3), self.clear_sensors), 'FORWARD')
        self.choose((0, 0, 3), self.blocked_front)
        self.choose((-3, 0, 3), self.clear_sensors)  # Divergence clears only this bypass.
        self.assertEqual(self.avoidance.preferred_direction, 'LEFT')
        self.assertEqual(self.avoidance.credited_distance, 10.)
        self.avoidance.reset()
        self.assertEqual(self.avoidance.preferred_direction, 'RIGHT')
        self.assertIsNone(self.avoidance.credited_distance)
        self.assertFalse(self.avoidance.is_recovering)

    def test_gap_must_remain_clear_for_minimum_width(self):
        self.assertEqual(self.choose((0, 0, 3), self.blocked_front), "RIGHT")
        self.assertEqual(self.choose((0, 0, 3), self.clear_sensors), "RIGHT")
        self.assertEqual(self.choose((0, -3.9, 3), self.clear_sensors), "RIGHT")
        self.assertEqual(self.choose((0, -3.9, 3), self.blocked_front), "RIGHT")
        self.assertIsNone(self.avoidance.gap_start_position)
        self.assertEqual(self.choose((0, -4, 3), self.clear_sensors), "RIGHT")
        self.assertEqual(self.choose((4, -4, 3), self.clear_sensors), "FORWARD")
        self.assertIsNone(self.avoidance.bypass_direction)

    def test_diverging_from_target_abandons_bypass_when_front_is_clear(self):
        self.choose((0, 0, 3), self.blocked_front)
        self.assertEqual(self.choose((-3, 0, 3), self.clear_sensors), "FORWARD")
        self.assertIsNone(self.avoidance.bypass_direction)

    def test_reset_clears_bypass_memory(self):
        self.choose((0, 0, 3), self.blocked_front)
        self.choose((0, 0, 3), self.clear_sensors)
        self.avoidance.reset()
        self.assertIsNone(self.avoidance.bypass_direction)
        self.assertIsNone(self.avoidance.gap_start_position)
        self.assertEqual(self.avoidance.closest_target_distance, float("inf"))

    def test_movement_direction_and_hold(self):
        self.assertIsNone(self.avoidance.movement_direction("HOLD", (1, 0, 0), None))
        self.assertEqual(self.avoidance.movement_direction(
            "FORWARD", (1, 0, 0), None), (1, 0, 0))
        self.assertEqual(self.avoidance.movement_direction(
            "RIGHT", (1, 0, 0), self.clear_sensors), (0, -1, 0))
        self.assertEqual(self.avoidance.movement_direction(
            "LEFT", (1, 0, 0), self.clear_sensors), (0, 1, 0))


if __name__ == "__main__":
    unittest.main()
