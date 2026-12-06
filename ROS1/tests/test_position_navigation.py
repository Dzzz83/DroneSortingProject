"""Position selection preserves ordinary, heuristic and package-positioning behavior."""

import unittest

from drone_sorting.control.position_navigation import PositionNavigation


class PositionNavigationTests(unittest.TestCase):
    def setUp(self):
        self.navigation = PositionNavigation(enable_heuristic=True)
        self.blocked = (.1, -1, -1, .1, .1, -1, -1)

    def test_direct_mode_and_short_final_step(self):
        navigation = PositionNavigation()
        movement = navigation.next_movement((0, 0, 3), (.015, 0, 3), self.blocked, .1)
        self.assertEqual(movement.next_position, (.015, 0, 3))
        self.assertEqual(movement.action, "FORWARD")

    def test_positioning_explicitly_bypasses_travel_avoidance(self):
        movement = self.navigation.next_movement(
            (0, 0, 3), (1, 0, 3), self.blocked, .1, use_obstacle_avoidance=False)
        self.assertEqual(movement.next_position, (.1, 0, 3))
        travel = self.navigation.next_movement((0, 0, 3), (1, 0, 3), self.blocked, .1)
        self.assertEqual(travel.action, "HOLD")
        self.assertEqual(travel.next_position, (0, 0, 3))

    def test_arrival_tolerance_and_vertical_motion_do_not_invent_heading(self):
        at_target = self.navigation.next_movement((0, 0, 3), (.01, 0, 3), None, .1)
        self.assertEqual(at_target.next_position, (0, 0, 3))
        self.assertIsNone(at_target.heading)
        vertical = self.navigation.next_movement((0, 0, 3), (0, 0, 4), None, .1, use_obstacle_avoidance=False)
        self.assertEqual(vertical.next_position, (0, 0, 3.1))
        self.assertIsNone(vertical.heading)

    def test_new_target_reset_clears_bypass_progress(self):
        self.navigation.next_movement(
            (0, 0, 3), (1, 0, 3), (.1, -1, -1, -1, -1, -1, -1), .1)
        self.assertEqual(self.navigation.heuristic_avoidance.bypass_direction, "RIGHT")
        self.navigation.reset()
        self.assertIsNone(self.navigation.heuristic_avoidance.bypass_direction)

    def test_commanded_steps_do_not_credit_physical_progress(self):
        self.navigation.observe_progress((0, 0, 3), (10, 0, 3), 0.)
        for index in range(1, 121):
            self.navigation.next_movement((index * .01, 0, 3), (10, 0, 3), None, .01)
            self.navigation.observe_progress((0, 0, 3), (10, 0, 3), index * .25)
        self.assertEqual(self.navigation.heuristic_avoidance.preferred_direction, 'LEFT')
        self.assertEqual(self.navigation.heuristic_avoidance.credited_distance, 10.)

    def test_vertical_only_and_disabled_heuristic_do_not_start_progress_timer(self):
        for navigation in (self.navigation, PositionNavigation()):
            for index in range(121):
                self.assertFalse(navigation.observe_progress((0, 0, 3), (0, 0, 4), index * .25))
            self.assertIsNone(navigation.heuristic_avoidance.credited_distance)


if __name__ == "__main__":
    unittest.main()
