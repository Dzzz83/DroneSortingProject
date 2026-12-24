"""Grid searches against independent Dijkstra, full-envelope edges and rolling evidence."""
import heapq
import itertools
import math
import random
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.dstar_lite import DStarLite
from drone_sorting.mapping.local_goals import LocalGoalPlanner
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.mapping.occupancy import EvidenceGrid


class Grid:
    def __init__(self):
        self.settings = SimpleNamespace(resolution=.25)
        self.bounds = ((0, 17), (0, 15), (0, 7))
        self.states = np.ones((18, 16, 8), dtype=np.uint8)

    def cell_at(self, point):
        return tuple(math.floor(v/.25) for v in point)

    def evidence(self):
        return EvidenceGrid(self.bounds, self.states.copy(), 100.)


class DStarLiteTests(unittest.TestCase):
    def setUp(self):
        self.grid = Grid()
        self.envelope = VehicleEnvelope(.1, .1, .1, .1)
        self.planner = DStarLite(self.grid, self.envelope)
        self.start = (.625, .625, .875)
        self.goal = (3.625, .625, .875)

    def oracle(self, start, goal, evidence):
        clearance = ObservedClearance(self.grid, self.planner.envelope, evidence)
        frontier = [(0., start)]
        seen = set()
        while frontier:
            cost, point = heapq.heappop(frontier)
            if point in seen:
                continue
            seen.add(point)
            if point == goal:
                return cost
            for dx, dy in itertools.product((-.25, 0., .25), repeat=2):
                neighbor = (point[0]+dx, point[1]+dy, point[2])
                if neighbor not in seen and clearance.sweep_free(point, neighbor):
                    heapq.heappush(frontier, (cost + math.hypot(dx, dy), neighbor))
        return math.inf

    def check_route(self, start=None, goal=None):
        start, goal = start or self.start, goal or self.goal
        evidence = self.grid.evidence()
        with patch.object(LocalPlanner, 'plan', side_effect=AssertionError('D* must not invoke A*')):
            result = self.planner.plan(start, goal, 100., evidence)
        expected = self.oracle(start, goal, evidence)
        self.check_cost_and_sweeps(result, start, goal, expected, evidence)
        astar = LocalPlanner(self.grid, self.planner.envelope)
        self.check_cost_and_sweeps(astar.plan(start, goal, 100., evidence),
                                   start, goal, expected, evidence)
        return result

    def check_cost_and_sweeps(self, result, start, goal, expected, evidence):
        if not math.isfinite(expected):
            self.assertEqual(result.state, 'HOLD', result)
            return
        self.assertEqual(result.state, 'READY', result)
        clearance = ObservedClearance(self.grid, self.planner.envelope, evidence)
        for path in (result.raw_path, result.path):
            self.assertEqual((path[0], path[-1]), (start, goal))
            for a, b in zip(path, path[1:]):
                self.assertTrue(clearance.sweep_free(a, b), (a, b))
        raw = result.raw_path
        self.assertAlmostEqual(sum(math.dist(a, b) for a, b in zip(raw, raw[1:])), expected)
        length = sum(math.dist(a, b) for a, b in zip(result.path, result.path[1:]))
        self.assertLessEqual(length, expected + 1e-9)
        self.assertGreaterEqual(result.smoothing_seconds, 0.)

    def test_open_same_position_and_off_grid_connectors(self):
        self.check_route()
        result = self.check_route(goal=self.start)
        self.assertEqual(result.path, (self.start,))
        start, goal = (.61, .64, .875), (3.61, .64, .875)
        result = self.planner.plan(start, goal, 100., self.grid.evidence())
        self.assertEqual(result.state, 'READY')
        self.assertEqual((result.path[0], result.path[-1]), (start, goal))
        self.assertEqual(result.path, (start, goal))

    def test_diagonal_corner_closes_and_reopens_with_free_endpoints(self):
        goal = (.875, .875, .875)
        self.assertEqual(self.check_route(goal=goal).raw_path, (self.start, goal))
        costs = self.planner.g
        self.grid.states[3, 2, 3] = 2
        detour = self.check_route(goal=goal)
        self.assertEqual(detour.path, (self.start, (.625, .875, .875), goal))
        self.grid.states[2, 3, 3] = 0
        self.assertGreater(len(self.check_route(goal=goal).path), 3)
        self.grid.states[2:4, 2:4, 3] = 1
        self.assertEqual(self.check_route(goal=goal).path, (self.start, goal))
        self.assertIs(self.planner.g, costs)

    def test_repairs_blocked_and_reopened_route_without_reinitializing(self):
        self.check_route()
        costs = self.planner.g
        self.grid.states[8, :8, :] = 2
        self.check_route()
        self.assertIs(self.planner.g, costs)
        self.assertGreater(self.planner.stats['changed_edges'], 0)
        self.assertIsNone(self.planner.stats['reset_reason'])
        self.grid.states[8, 2, :] = 1
        self.check_route()
        self.assertIs(self.planner.g, costs)

    def test_retains_search_even_without_cached_route(self):
        first = self.check_route()
        self.assertGreater(first.expanded, 0)
        second = self.check_route()
        self.assertEqual(second.expanded, 0)
        moved = (.875, .625, .875)
        self.check_route(start=moved)
        self.assertGreater(self.planner.key_offset, 0)

    def test_command_frontier_does_not_return_to_cell_center(self):
        first = self.check_route()
        moved = (.65, .625, .875)
        result = self.planner.plan(moved, self.goal, 100., self.grid.evidence())
        self.assertEqual(result.state, 'READY')
        self.assertGreater(result.path[1][0], moved[0])
        self.assertEqual(result.path[1:], first.path[1:])

    def test_rounded_stop_feedback_rebuilds_level_route_without_resetting_search(self):
        # Scaled-down version of dstar01's STOP reanchor: the physical float32
        # position is close to the old line but cannot share its exact Y value.
        for offset in (-1e-6, 1e-6):
            with self.subTest(offset=offset):
                planner = DStarLite(self.grid, self.envelope)
                start = (.625, .61200000000097, .875)
                goal = (1.625, .875, .875)
                evidence = self.grid.evidence()
                self.assertEqual(planner.plan(start, goal, 100., evidence).state, 'READY')
                costs = planner.g
                confirmed = (start[0], start[1]+offset, start[2])
                result = planner.plan(confirmed, goal, 100., evidence)
                self.assertEqual(result.state, 'READY', result)
                self.assertEqual(result.path[0], confirmed)
                self.assertEqual(result.path[-1], goal)
                clearance = ObservedClearance(self.grid, self.envelope, evidence)
                for a, b in zip(result.path, result.path[1:]):
                    self.assertEqual(a[2], b[2])
                    self.assertTrue(clearance.sweep_free(a, b))
                self.assertIs(planner.g, costs)
                self.assertEqual(result.expanded, 0)

    def test_unknown_and_unreachable_hold_and_recover(self):
        self.check_route()
        self.grid.states[8, :, :] = 2
        self.check_route()
        self.grid.states[8, 2, :] = 1
        self.check_route()
        self.grid.states[14, 2, :] = 0
        self.assertEqual(self.planner.plan(self.start, self.goal, 100., self.grid.evidence()).reason,
                         'goal_envelope_not_observed_free')

    def test_loaded_envelope_changes_edges_away_from_root_line(self):
        self.planner = DStarLite(self.grid, VehicleEnvelope(.1, .35, .1, .1))
        self.check_route()
        self.grid.states[8, 3, :] = 2
        self.check_route()
        self.assertGreater(self.planner.stats['changed_edges'], 0)

    def test_changed_world_bounds_and_multiple_unplanned_edits(self):
        self.check_route()
        costs = self.planner.g
        self.grid.states = np.pad(self.grid.states, ((2, 2), (1, 1), (0, 0)))
        self.grid.bounds = ((-2, 19), (-1, 16), (0, 7))
        # Both changes are in remembered evidence, even if the last window moved on.
        self.grid.states[10, 1:9, :] = 2
        self.grid.states[5, 11, :] = 2
        self.check_route()
        self.assertIs(self.planner.g, costs)

    def test_budget_hold_preserves_goal_and_resumes(self):
        self.planner = DStarLite(self.grid, self.envelope, max_expansions=2)
        wrapper = LocalGoalPlanner(self.planner, radius=4.)
        evidence = self.grid.evidence()
        for attempt in range(100):
            result = wrapper.plan(self.start, self.goal, 100., evidence)
            self.assertLessEqual(self.planner.stats['expanded'], 2)
            self.assertEqual(wrapper.goal, self.goal)
            if result.state == 'READY':
                break
            self.assertEqual(result.reason, 'dstar_search_limit')
            self.assertFalse(result.path)
            if attempt:
                self.assertIsNone(self.planner.stats['reset_reason'])
        else:
            self.fail('Repair never completed')
        self.assertGreater(attempt, 0)

    def test_budget_is_shared_across_candidate_calls(self):
        self.planner = DStarLite(self.grid, self.envelope, max_expansions=3)
        self.planner.begin_cycle()
        try:
            self.planner.plan(self.start, self.goal, 100., self.grid.evidence())
            result = self.planner.plan(self.start, (3.625, 1.625, .875), 100., self.grid.evidence())
            self.assertEqual(result.reason, 'dstar_search_limit')
            self.assertEqual(self.planner.stats['expanded'], 3)
        finally:
            self.planner.end_cycle()

    def test_far_destination_retains_intermediate_goal_during_budget_hold(self):
        self.planner = DStarLite(self.grid, self.envelope, max_expansions=2)
        wrapper = LocalGoalPlanner(self.planner, radius=2.)
        target = (10., .625, .875)
        selected = None
        for _ in range(100):
            result = wrapper.plan(self.start, target, 100., self.grid.evidence())
            if selected is None:
                selected = wrapper.goal
                self.assertIsNotNone(selected)
                self.assertNotEqual(selected, target)
            self.assertEqual(wrapper.goal, selected)
            self.assertLessEqual(self.planner.stats['expanded'], 2)
            if result.state == 'READY':
                break
            self.assertEqual(result.reason, 'dstar_search_limit')
        else:
            self.fail('Intermediate-goal repair never completed')

    def test_reset_goal_and_altitude_changes_clear_costs(self):
        self.check_route()
        costs = self.planner.g
        self.check_route(goal=(3.625, 1.625, .875))
        self.assertIsNot(self.planner.g, costs)
        costs = self.planner.g
        self.check_route(start=(.625, .625, 1.125), goal=(3.625, 1.625, 1.125))
        self.assertIsNot(self.planner.g, costs)
        self.planner.reset()
        self.assertFalse(self.planner.g)
        result = self.planner.plan(self.start, (3.625, .625, 1.125), 100., self.grid.evidence())
        self.assertEqual(result.reason, 'altitude_change_not_supported')

    def test_random_obstacle_changes_and_moving_start_match_dijkstra(self):
        rng = random.Random(41)
        for _ in range(30):
            for _ in range(7):
                x, y = rng.randrange(4, 13), rng.randrange(0, 14)
                self.grid.states[x, y, :] = rng.choice((0, 1, 2))
            start = (rng.choice((.625, .875, 1.125)), .625, .875)
            self.check_route(start=start)

    def test_invalid_position_cannot_produce_a_route(self):
        result = self.planner.plan((float('nan'), .625, .875), self.goal, 100., self.grid.evidence())
        self.assertEqual(result.reason, 'invalid_position_or_goal')
        self.assertFalse(result.path)

    def test_invalid_budget_is_rejected(self):
        for budget in (0, -1, True, 1.5, float('nan')):
            with self.subTest(budget=budget), self.assertRaises(ValueError):
                DStarLite(self.grid, self.envelope, budget)
