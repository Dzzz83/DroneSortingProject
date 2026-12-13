"""Occupancy-based bypass, unknown-space and measured-progress rules."""
import unittest
from unittest.mock import patch
from drone_sorting.mapping.occupancy import OccupancyMap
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
        self.assertEqual(result.path, (self.start, (4., 4.25, 3.)))

    def test_blocked_forward_latches_right_bypass(self):
        self.map.current.states.setflags(write=True)
        self.map.current.states[14:19,18:20,10:15] = 2
        # Construct a new immutable evidence mask after changing the fixture.
        from drone_sorting.mapping.occupancy import EvidenceGrid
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
        self.assertEqual(self.plan().reason, 'heuristic_bypass')
        self.planner.observe((4.5, 4., 3.), self.goal, .25)
        self.assertEqual(self.plan().reason, 'heuristic_opening')

    def test_destination_change_retires_bypass_and_recovery(self):
        self.planner.bypass = True
        self.planner.recoveries = 1
        self.planner.observe(self.start, (5., 4., 3.), .25)
        self.assertFalse(self.planner.bypass)
        self.assertEqual(self.planner.recoveries, 0)

    def test_dead_end_holds_then_fails_with_bounded_recovery(self):
        from drone_sorting.mapping.occupancy import EvidenceGrid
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

    def test_blocked_forward_prefers_safe_side_toward_goal(self):
        from drone_sorting.mapping.occupancy import EvidenceGrid
        states = self.map.current.states.copy()
        states[:, 18, :] = 2
        self.map.current = EvidenceGrid(self.map.current.bounds, states, 100.)
        self.goal = (3., 6., 3.)
        self.planner.observe(self.start, self.goal, .25)
        result = self.plan()
        self.assertEqual(result.path[-1], (3.75, 4., 3.))
