"""Controller settings retain supported defaults and reject malformed ROS values."""

import unittest
from unittest.mock import patch

try:
    import rospy
    from drone_sorting.control.motion_settings import load_flight_profile, load_motion_settings
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, "Requires ROS Noetic")
class MotionSettingsTests(unittest.TestCase):
    def test_flight_profile_is_explicit_and_validated(self):
        for value in ("legacy", "physics_bench"):
            with patch.object(rospy, "get_param", return_value=value):
                self.assertEqual(load_flight_profile(), value)
        for value in (None, True, 1, [], "physics", "depth"):
            with patch.object(rospy, "get_param", return_value=value), self.assertRaises(ValueError):
                load_flight_profile()

    def load(self, **values):
        with patch.object(rospy, "get_param", side_effect=lambda name, default: values.get(name, default)):
            return load_motion_settings()

    def test_defaults_and_historical_avoidance_flag(self):
        settings = self.load()
        self.assertEqual(settings.maximum_speed, 2)
        self.assertEqual(settings.update_rate, 20)
        self.assertEqual(settings.avoidance_mode, 'heuristic')
        self.assertEqual(settings.position_timeout, 0)
        self.assertFalse(settings.use_approved_trajectories)
        self.assertEqual(self.load(**{'~enable_obstacle_avoidance': False}).avoidance_mode, 'none')
        self.assertEqual(self.load(**{'~enable_obstacle_avoidance': False,
                                     '~avoidance_mode': 'heuristic'}).avoidance_mode, 'heuristic')

    def test_boolean_settings_reject_truthy_strings_and_numbers(self):
        for name in ('enable_dynamic_speed', 'enable_obstacle_avoidance',
                     'depth_smooth_trajectory_enabled', 'depth_after_pickup', 'use_movement_requests',
                     'require_course_feedback'):
            for value in ('false', 'true', 0, 1, None, []):
                with self.subTest(name=name, value=value), self.assertRaisesRegex(ValueError, '~' + name):
                    self.load(**{'~' + name: value})

    def test_course_guard_requires_requests_and_obstacle_timeout_is_nonnegative(self):
        with self.assertRaises(ValueError):
            self.load(**{'~require_course_feedback': True})
        settings = self.load(**{'~require_course_feedback': True, '~use_movement_requests': True,
                                '~obstacle_timeout': .5})
        self.assertTrue(settings.require_course_feedback)
        self.assertEqual(settings.obstacle_timeout, .5)
        for value in (-1, True, '0.5', float('nan')):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.load(**{'~obstacle_timeout': value})

    def test_depth_requires_active_feedback_timeouts(self):
        with self.assertRaises(ValueError):
            self.load(**{'~avoidance_mode': 'depth'})
        depth = {'~avoidance_mode': 'depth', '~position_timeout': .5, '~target_timeout': .5}
        self.assertFalse(self.load(**depth).use_approved_trajectories)
        with self.assertRaises(ValueError):
            self.load(**dict(depth, **{'~enable_dynamic_speed': True}))
        self.assertTrue(self.load(**dict(depth, **{
            '~depth_smooth_trajectory_enabled': True})).use_approved_trajectories)

    def test_legacy_combined_flag_requires_depth_and_enables_explicit_requests(self):
        values = {'~depth_after_pickup': True, '~avoidance_mode': 'depth',
                  '~position_timeout': .5, '~target_timeout': .5,
                  '~speed_timeout': .5, '~enable_dynamic_speed': True,
                  '~depth_smooth_trajectory_enabled': True}
        self.assertTrue(self.load(**values).use_movement_requests)
        for name in ('~enable_dynamic_speed', '~depth_smooth_trajectory_enabled'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.load(**dict(values, **{name: False}))


if __name__ == '__main__':
    unittest.main()
