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
