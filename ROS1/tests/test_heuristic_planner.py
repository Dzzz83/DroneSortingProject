"""Occupancy-based bypass, unknown-space and measured-progress rules."""
import math
import unittest
from unittest.mock import patch
from drone_sorting.mapping.occupancy import EvidenceGrid, OccupancyMap
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.heuristic_planner import HeuristicPlanner
from test_occupancy import snapshot


class HeuristicPlannerTests(unittest.TestCase):
    def setUp(self):
        self.map = OccupancyMap()
        self.map.ingest(snapshot(), 100.)
        self.planner = HeuristicPlanner(self.map, VehicleEnvelope(.3, .3, .3, .3),
            dict(step_m=.25, opening_m=.5, divergence_m=2.5, recovery_s=1., maximum_recoveries=2))
        self.start = (4., 4., 3.)
        self.goal = (4., 6., 3.)
        self.planner.observe(self.start, self.goal, 0.)

    def plan(self):
        with patch('drone_sorting.mapping.local_planner.LocalPlanner.plan', side_effect=AssertionError('A* called')):
            return self.planner.plan(self.start, self.goal, 100., self.map.memory())

    def test_direct_axial_leg_without_astar(self):
        result = self.plan()
        self.assertEqual(result.path, (self.start, self.goal))

    def test_forward_leg_stops_at_destination_between_probe_steps(self):
        for distance in (.1, .63, 2.13):
            with self.subTest(distance=distance):
                self.goal = (4., 4. + distance, 3.)
                self.assertEqual(self.plan().path, (self.start, self.goal))

    def test_forward_leg_respects_observation_bounds_in_both_directions(self):
        for goal, end in (((4., 20., 3.), (4., 7.5, 3.)),
                          ((4., -20., 3.), (4., .5, 3.)),
                          ((20., 4., 3.), (7.5, 4., 3.)),
                          ((-20., 4., 3.), (.5, 4., 3.))):
            with self.subTest(goal=goal):
                self.goal = goal
                self.assertEqual(self.plan().path, (self.start, end))

    def test_forward_extension_does_not_cross_occupied_or_unknown_cells(self):
        for state in (0, 2):
            with self.subTest(state=state):
                states = self.map.current.states.copy()
                # A single cell in the loaded sweep; the destination is free.
                states[16, 22, 12] = state
                self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
                self.assertEqual(self.plan().path, (self.start, (4., 5., 3.)))
                self.assertFalse(self.planner.bypass)

    def test_forward_leg_is_bounded_even_with_more_observed_space(self):
        # Start near the edge so there is over four metres visible ahead.
        self.start = (4., 1., 3.)
        self.goal = (4., 7., 3.)
        self.assertEqual(self.plan().path, (self.start, (4., 5., 3.)))

    def test_loaded_envelope_limits_forward_extension(self):
        self.planner.envelope = VehicleEnvelope(.3, 1., .3, .3)
        self.goal = (4., 20., 3.)
        self.assertEqual(self.plan().path[-1], (4., 7., 3.))

    def test_blocked_forward_latches_right_bypass(self):
        self.map.current.states.setflags(write=True)
        self.map.current.states[14:19,18:20,10:15] = 2
        # Construct a new immutable evidence mask after changing the fixture.
        self.map.current = EvidenceGrid(self.map.current.bounds, self.map.current.states, 100.)
        result = self.plan()
        self.assertEqual(result.path[-1], (4.25, 4., 3.))
        self.assertTrue(self.planner.bypass)

    def test_unknown_volume_holds(self):
        self.start = (.1, .1, 3.)
        self.assertEqual(self.plan().state, 'HOLD')

    def test_unobserved_time_does_not_trigger_recovery(self):
        self.planner.pause()
        self.planner.observe(self.start, self.goal, 100.)
        self.assertEqual(self.planner.recoveries, 0)

    def test_repeated_positions_trigger_bounded_terminal_failure(self):
        for index in range(1, 9):
            self.planner.observe(self.start, self.goal, index * .25)
        self.assertEqual(self.plan().state, 'FAILED')
        self.planner.reset()
        self.assertEqual(self.planner.recoveries, 0)

    def test_opening_requires_measured_lateral_travel(self):
        self.plan()
        self.planner.bypass = True
        result = self.plan()
        self.assertEqual(result.reason, 'heuristic_bypass')
        self.assertEqual(result.path[-1], (4.25, 4., 3.))
        self.planner.observe((4.5, 4., 3.), self.goal, .25)
        result = self.plan()
        self.assertEqual(result.reason, 'heuristic_opening')
        self.assertEqual(result.path[-1], self.goal)

    def test_divergence_exit_uses_long_safe_forward_leg(self):
        self.plan()
        self.planner.bypass = True
        self.planner.physical = (8., 4., 3.)
        self.planner.best = 1.
        result = self.plan()
        self.assertEqual(result.reason, 'heuristic_divergence_exit')
        self.assertEqual(result.path[-1], self.goal)

    def test_destination_change_retires_bypass_and_recovery(self):
        self.planner.bypass = True
        self.planner.recoveries = 1
        self.planner.observe(self.start, (5., 4., 3.), .25)
        self.assertFalse(self.planner.bypass)
        self.assertEqual(self.planner.recoveries, 0)

    def test_dead_end_holds_then_fails_with_bounded_recovery(self):
        states = self.map.current.states.copy()
        states[13, :, :] = 2
        states[18, :, :] = 2
        states[:, 18, :] = 2
        self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
        self.assertEqual(self.plan().reason, 'heuristic_sides_blocked')
        for index in range(1, 9):
            self.planner.observe(self.start, self.goal, index * .25)
        self.assertEqual(self.plan().state, 'FAILED')

    def test_real_new_progress_restores_recovery_budget(self):
        for index in range(1, 5):
            self.planner.observe(self.start, self.goal, index * .25)
        self.assertEqual(self.planner.recoveries, 1)
        self.planner.observe((4., 4.6, 3.), self.goal, 1.25)
        self.assertEqual(self.planner.recoveries, 0)
        self.assertEqual(self.planner.elapsed, 0.)

    def test_blocked_forward_prefers_safe_side_toward_original_track(self):
        states = self.map.current.states.copy()
        states[:, 18, :] = 2
        self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
        self.start = (4.5, 4., 3.)
        self.planner.observe(self.start, self.goal, .25)
        result = self.plan()
        self.assertLess(result.path[-1][0], self.start[0])
        self.assertEqual(self.planner.side, -1)

    def test_off_axis_leg_is_euclidean_and_capped_at_four_metres(self):
        self.goal = (7.6, 8.8, 3.)
        end = self.plan().path[-1]
        self.assertAlmostEqual(end[0], 6.4)
        self.assertAlmostEqual(end[1], 7.2)
        self.assertAlmostEqual(math.dist(self.start, end), 4.)

    def test_short_oblique_goal_and_overshoot_while_bypassing(self):
        self.goal = (4.07, 4.13, 3.)
        self.assertEqual(self.plan().path[-1], self.goal)
        self.start = (4.09, 4.14, 3.)
        self.planner.bypass = True
        self.assertEqual(self.plan().path[-1], self.goal)
        self.start = self.goal
        self.assertEqual(self.plan().state, 'HOLD')

    def test_loaded_corner_blocks_diagonal_and_latches_right_on_tie(self):
        self.goal = (6., 6., 3.)
        self.planner.observe(self.start, self.goal, .25)
        self.planner.envelope = VehicleEnvelope(.35, .35, .3, .3)
        states = self.map.current.states.copy()
        states[18, 18, 12] = 2
        self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
        first = self.plan()
        self.assertEqual(first.reason, 'heuristic_bypass')
        self.start = first.path[-1]
        self.assertGreater(self.start[0], 4.)
        self.assertLess(self.start[1], 4.)
        second = self.plan()
        for axis in (0, 1):
            self.assertAlmostEqual(second.path[-1][axis] - self.start[axis], self.start[axis] - 4.)

    def test_oblique_bypass_slides_along_wall_when_perpendicular_hits_it(self):
        self.start = (4., 4.18, 3.)
        self.goal = (3., 6., 3.)
        self.planner.observe(self.start, self.goal, .25)
        states = self.map.current.states.copy()
        states[:, 18, :] = 2  # Wall at Y=4.5, just 2 cm beyond the loaded face.
        self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
        result = self.plan()
        self.assertEqual(result.reason, 'heuristic_bypass')
        self.assertEqual(result.path[-1], (4.25, 4.18, 3.))

    def test_only_left_clear_and_forward_drift_does_not_confirm_opening(self):
        states = self.map.current.states.copy()
        states[:, 18, :] = 2
        states[18, :, :] = 2
        self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
        self.assertEqual(self.plan().path[-1], (3.75, 4., 3.))
        self.map.ingest(snapshot(2), 100.)
        self.assertEqual(self.plan().reason, 'heuristic_bypass')
        self.planner.observe((4., 4.6, 3.), self.goal, .25)
        self.assertEqual(self.plan().reason, 'heuristic_bypass')
        self.planner.observe((3.5, 4.6, 3.), self.goal, .5)
        self.assertEqual(self.plan().reason, 'heuristic_opening')

    def test_retracing_does_not_restore_the_progress_budget(self):
        best = (4., 4.75, 3.)
        self.planner.observe(best, self.goal, .25)
        for tick in range(1, 9):
            position = self.start if tick % 2 else best
            self.planner.observe(position, self.goal, .25 + tick * .25)
        self.assertEqual(self.plan().reason, 'heuristic_no_progress')
