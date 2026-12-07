"""Regressions for observed closed-loop prototype execution and planning failures."""
import unittest

import numpy as np

from run_front_navigation_trial import ObservationScan, forward_target, on_approved_segment, route_supports_progress, trial_end_reason


class FrontNavigationTrialTests(unittest.TestCase):
    def test_arrival_cannot_override_contact(self):
        self.assertEqual(trial_end_reason(None,'wall',True,10,20),'contact:wall')

    def test_arrival_cannot_override_execution_failure(self):
        self.assertEqual(trial_end_reason('execution_deviation',None,True,10,20),'execution_deviation')

    def test_arrival_after_bound_is_a_timeout(self):
        self.assertEqual(trial_end_reason(None,None,True,20.01,20),'bounded_trial_timeout')

    def test_valid_arrival_finishes_successfully(self):
        self.assertEqual(trial_end_reason(None,None,True,19,20),'destination_reached')

    def test_active_trial_has_no_terminal_reason(self):
        self.assertIsNone(trial_end_reason(None,None,False,10,20))

    def test_short_waypoint_is_not_overshot(self):
        np.testing.assert_allclose(forward_target(np.array([1.,2.,3.]),
            np.array([0.,1.,0.]),.05),[1.,2.05,3.])

    def test_long_waypoint_respects_command_lead(self):
        np.testing.assert_allclose(forward_target(np.zeros(3),np.array([0.,1.,0.]),2),[0,.2,0])

    def test_invalid_waypoint_distance_is_rejected(self):
        for distance in (0,-1,float('nan'),float('inf')):
            with self.subTest(distance=distance), self.assertRaises(ValueError):
                forward_target(np.zeros(3),np.array([0.,1.,0.]),distance)

    def test_retreating_goal_requires_observation(self):
        self.assertFalse(route_supports_progress(np.zeros(3),np.array([0.,10.,0.]),[(0,0,0),(0,-2,0)]))

    def test_initial_connector_can_point_back_on_a_progressing_route(self):
        self.assertTrue(route_supports_progress(np.zeros(3),np.array([0.,10.,0.]),
                                       [(0,0,0),(0,-.05,0),(-3,6,0)]))

    def test_missing_route_is_not_progress(self):
        self.assertFalse(route_supports_progress(np.zeros(3),np.array([0.,10.,0.]),[]))

    def test_observed_lateral_leg_can_unlock_an_obstacle_bypass(self):
        self.assertTrue(route_supports_progress(np.zeros(3),np.array([0.,10.,0.]),[(0,0,0),(2,0,0)]))

    def test_lateral_distance_cannot_hide_a_retreating_leg(self):
        self.assertFalse(route_supports_progress(np.zeros(3),np.array([0.,10.,0.]),[(0,0,0),(3,-1,0)]))

    def test_expired_partial_move_retains_only_its_actual_approved_position(self):
        start=np.zeros(3)
        end=np.array([0.,.2,0.])
        self.assertTrue(on_approved_segment(np.array([0.,.17,0.]),start,end))
        self.assertFalse(on_approved_segment(np.array([0.,.21,0.]),start,end))
        self.assertFalse(on_approved_segment(np.array([.01,.17,0.]),start,end))

    def test_scan_looks_down_and_up_before_bounded_body_turn(self):
        scan=ObservationScan()
        self.assertEqual(scan.next_action(0,0),dict(mode='pitch',pitch=30))
        self.assertEqual(scan.next_action(0,45),dict(mode='pitch',pitch=15))
        self.assertEqual(scan.next_action(0,-45),dict(mode='pitch',pitch=-15))
        self.assertEqual(scan.next_action(0,0),dict(mode='yaw',yaw=195))
        self.assertEqual(scan.next_action(15,0),dict(mode='yaw',yaw=210))
