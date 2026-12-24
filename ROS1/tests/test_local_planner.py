"""Focused planning checks using the same snapshot/cell contract as LocalDepthMap."""
import math
import unittest
from types import SimpleNamespace

from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.grid_geometry import shortcut_path


class SyntheticDepthMap:
    """Known-free voxels; every cell not supplied is genuinely unknown."""

    def __init__(self, resolution=0.5):
        self.settings = SimpleNamespace(resolution=resolution)
        self.bounds = ((-20,20),(-20,20),(-8,8))
        self.evidence = {}

    def cell_at(self, point):
        return tuple(math.floor(v/self.settings.resolution) for v in point)

    def snapshot(self, now):
        return [(cell, state, 0) for cell, state in self.evidence.items()]

    def observed(self, xlo, xhi, ylo, yhi, zlo, zhi):
        for x in range(xlo,xhi+1):
            for y in range(ylo,yhi+1):
                for z in range(zlo,zhi+1):
                    self.evidence[(x,y,z)] = "free"

    def block(self, x, y, z):
        self.evidence[(x,y,z)] = "occupied"


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.map = SyntheticDepthMap()
        self.start = (0.25, 0.25, 1.25)
        self.goal = (2.25, 0.25, 1.25)
        self.small = VehicleEnvelope(.1,.1,.1,.1)

    def test_shortcuts_keep_farthest_clear_point_and_both_height_transitions(self):
        raw = ((0, 0, 1), (1, 0, 1), (2, 1, 1), (3, 1, 1),
               (3, 1, 2), (4, 2, 2), (4, 2, 1), (5, 2, 1))
        path = shortcut_path(raw, lambda a, b: (a, b) != (raw[0], raw[3]))
        self.assertEqual(path, (raw[0], *raw[2:]))

    def test_rounded_start_rechecks_the_shortcut_after_a_corner_closes(self):
        self.map.observed(0, 4, 0, 4, 2, 2)
        planner = LocalPlanner(self.map, self.small)
        goal = (2.25, 2.25, 1.25)
        self.assertEqual(planner.plan(self.start, goal, 10).path, (self.start, goal))
        self.map.block(2, 1, 2)
        confirmed = (.3, .300001, 1.25)
        result = planner.plan(confirmed, goal, 11)
        self.assertEqual(result.path[0], confirmed)
        self.assertGreater(len(result.path), 2)
        clearance = ObservedClearance(self.map, self.small, self.map.evidence)
        for a, b in zip(result.path, result.path[1:]):
            self.assertTrue(clearance.sweep_free(a, b))

    def test_direct_observed_route(self):
        self.map.observed(0, 4, 0, 0, 2, 2)
        result = LocalPlanner(self.map, self.small).plan(self.start, self.goal, 10)
        self.assertEqual(result.state, "READY", result.reason)
        self.assertEqual(result.path[0], self.start)
        self.assertEqual(result.path[-1], self.goal)
        self.assertTrue(all(abs(p[1]-.25) < 1e-9 for p in result.path))

    def test_axial_connectors_try_another_order_and_split_same_cell(self):
        self.map.observed(0, 4, 0, 4, 2, 4)
        planner = LocalPlanner(self.map, self.small, allow_vertical=True, axial_only=True)
        goal = (.35, .35, 1.35)
        result = planner.plan(self.start, goal, 10)
        self.assertEqual(result.path, (self.start, (.35, .25, 1.25), (.35, .35, 1.25), goal))
        self.map.block(1, 0, 2)
        result = planner.plan(self.start, (1.25, 1.25, 1.25), 11)
        self.assertEqual(result.path, (self.start, (.25, 1.25, 1.25), (1.25, 1.25, 1.25)))

    def test_axial_search_keeps_offset_endpoints_and_rechecks_turns(self):
        self.map.observed(0, 4, 0, 2, 2, 2)
        self.map.block(2, 0, 2)
        planner = LocalPlanner(self.map, self.small, allow_vertical=True, axial_only=True)
        start, goal = (.22, .28, 1.27), (2.32, .29, 1.26)
        result = planner.plan(start, goal, 10)
        self.assertEqual(result.state, 'READY')
        self.assertEqual((result.path[0], result.path[-1]), (start, goal))
        for a, b in zip(result.path, result.path[1:]):
            self.assertEqual(sum(x != y for x, y in zip(a, b)), 1)
        self.map.block(2, 1, 2)
        self.map.block(2, 2, 2)
        self.assertEqual(planner.plan(start, goal, 11).state, 'HOLD')

    def test_blocked_route_with_observed_bypass(self):
        self.map.observed(0, 4, 0, 2, 2, 2)
        self.map.block(2, 0, 2)
        result = LocalPlanner(self.map, self.small).plan(self.start, self.goal, 10)
        self.assertEqual(result.state, "READY", result.reason)
        self.assertGreater(max(p[1] for p in result.path), .25)

    def test_replanning_does_not_return_to_cell_centres(self):
        self.map.observed(-1, 6, -1, 5, 1, 4)
        planner = LocalPlanner(self.map, self.small, allow_vertical=True)
        start, goal = (.25, .35, 1.25), (.25, 2., 1.25)
        first = planner.plan(start, goal, 10.)
        self.assertEqual(first.state, 'READY', first.reason)
        self.assertGreater(first.path[1][1], start[1])
        advanced = tuple(start[d]+.04*(first.path[1][d]-start[d])
                         for d in range(3))
        replacement = planner.plan(advanced, goal, 10.1)
        self.assertEqual(replacement.path[1:], first.path[1:])

    def test_reused_route_is_rechecked_against_new_evidence(self):
        self.map.observed(0, 4, 0, 0, 2, 2)
        planner = LocalPlanner(self.map, self.small)
        self.assertEqual(planner.plan(self.start, self.goal, 10).state, 'READY')
        self.map.block(2, 0, 2)
        self.assertEqual(planner.plan(self.start, self.goal, 10.1).state, 'HOLD')
        self.map.evidence[(2,0,2)] = 'free'
        self.assertEqual(planner.plan(self.start, self.goal, 10.2).state, 'READY')
        # Expired evidence disappears from the snapshot: the cache cannot
        # preserve an approval for the resulting unknown volume either.
        self.map.evidence.pop((2,0,2))
        self.assertEqual(planner.plan(self.start, self.goal, 10.3).state, 'HOLD')

    def test_repeated_axial_plans_follow_commanded_turns(self):
        self.map.observed(-2,6,-2,4,2,2)
        self.map.block(2,0,2)
        planner=LocalPlanner(self.map,self.small,axial_only=True)
        command=(.31,.26,1.25)
        goal=(2.12,.3,1.25)
        clearance=ObservedClearance(self.map,self.small,self.map.evidence)
        for tick in range(600):
            plan=planner.plan(command,goal,10+tick*.05)
            self.assertEqual(plan.state,'READY',plan.reason)
            if math.dist(command,goal)<1e-6:break
            end=next(p for p in plan.path if math.dist(p,command)>1e-8)
            distance=math.dist(command,end)
            next_point=tuple(a+(b-a)*min(.01,distance)/distance for a,b in zip(command,end))
            self.assertTrue(clearance.sweep_free(command,next_point))
            self.assertEqual(sum(a!=b for a,b in zip(command,next_point)),1)
            command=next_point
        self.assertLess(math.dist(command,goal),1e-6)

    def test_unknown_bypass_causes_hold(self):
        self.map.observed(0, 4, 0, 0, 2, 2)
        self.map.block(2, 0, 2)
        result = LocalPlanner(self.map, self.small).plan(self.start, self.goal, 10)
        self.assertEqual((result.state,result.reason), ("HOLD", "no_observed_clear_route"))
        self.assertFalse(result.path)

    def test_passage_narrower_than_vehicle_envelope_holds(self):
        self.map.observed(0, 4, 0, 0, 2, 2)
        wide = VehicleEnvelope(.3,.3,.3,.3)
        result = LocalPlanner(self.map, wide).plan(self.start, self.goal, 10)
        self.assertEqual(result.state, "HOLD")
        self.assertIn("envelope", result.reason)

    def test_unknown_around_single_free_ray_is_not_clearance(self):
        self.map.observed(0, 4, 0, 0, 2, 2)
        result = LocalPlanner(self.map, VehicleEnvelope(.1,.3,.1,.1)).plan(self.start, self.goal, 10)
        self.assertEqual(result.state, "HOLD")

    def test_direct_segment_checks_between_cell_centers(self):
        self.map.observed(0, 4, 0, 0, 2, 2)
        # Even if endpoints are free, crossing an unknown voxel must fail.
        self.map.evidence.pop((2,0,2))
        result = LocalPlanner(self.map, self.small).plan(self.start, self.goal, 10)
        self.assertEqual(result.state, "HOLD")

    def test_short_same_cell_diagonal_cannot_cross_occupied_envelope_corner(self):
        self.map.settings.resolution = .25
        self.map.observed(-16, 16, -16, 16, -8, 8)
        self.map.block(0, 0, 0)
        planner = LocalPlanner(self.map, VehicleEnvelope(1.55, 1.40, 1.26, .772),
                               allow_vertical=True)
        result = planner.plan((-1.57, 1.63, 1.375), (-1.51, 1.68, 1.375), 10.)
        self.assertEqual((result.state, result.reason), ('HOLD', 'direct_segment_not_observed_free'))

    def test_no_map_and_unsupported_vertical_goal_hold(self):
        self.map.bounds = None
        result = LocalPlanner(self.map, self.small).plan(self.start, self.goal, 10)
        self.assertEqual(result.reason, "empty_map")
        self.map.bounds = ((-20,20),(-20,20),(-8,8))
        self.map.observed(0, 4, 0, 0, 2, 2)
        result = LocalPlanner(self.map, self.small).plan(self.start, (2.25,.25,2.25), 10)
        self.assertEqual(result.reason, "altitude_change_not_supported")

    def test_invalid_envelope_is_rejected(self):
        with self.assertRaises(ValueError):
            VehicleEnvelope(1,1,1,0)

    def test_vertical_planning_requires_observed_volume_and_explicit_opt_in(self):
        self.map.observed(0, 0, 0, 0, 2, 5)
        goal = (.25, .25, 2.75)
        planner = LocalPlanner(self.map, self.small, allow_vertical=True)
        result = planner.plan(self.start, goal, 10)
        self.assertEqual(result.state, 'READY', result.reason)
        self.assertEqual(result.path[-1], goal)
        self.map.evidence.pop((0, 0, 3))
        self.assertEqual(planner.plan(self.start, goal, 10).state, 'HOLD')


if __name__ == "__main__":
    unittest.main()
