"""iPlanner backend checks with a scripted network: no onnxruntime, ROS or Unity."""
import math
import unittest
from types import SimpleNamespace

import numpy as np

from drone_sorting.mapping.depth_map import DepthObservation
from drone_sorting.mapping.iplanner_backend import IMAGE_HEIGHT, IMAGE_WIDTH, IPlannerBackend
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.perception.camera_geometry import transform_point

# Optical X right, Y down, Z forward for a level camera facing warehouse +X.
FACING_X = (0.5, -0.5, 0.5, -0.5)


class SyntheticDepthMap:
    """Known-free voxels; every cell not supplied is unknown."""

    def __init__(self, resolution=0.5):
        self.settings = SimpleNamespace(resolution=resolution, maximum_age=6.)
        self.bounds = ((-20, 20), (-20, 20), (-8, 8))
        self.evidence = {}

    def cell_at(self, point):
        return tuple(math.floor(v / self.settings.resolution) for v in point)

    def snapshot(self, now):
        return [(cell, state, 0.) for cell, state in self.evidence.items()]

    def mark_free(self, x_range, y_range, z_range):
        r = self.settings.resolution
        for i in range(math.floor(x_range[0] / r), math.ceil(x_range[1] / r)):
            for j in range(math.floor(y_range[0] / r), math.ceil(y_range[1] / r)):
                for k in range(math.floor(z_range[0] / r), math.ceil(z_range[1] / r)):
                    self.evidence[(i, j, k)] = 'free'


class ScriptedSession:
    """Returns robot-frame keypoints and fear as the exported network would."""

    def __init__(self, keypoints, fear=0.):
        self.keypoints = np.asarray(keypoints, np.float32).reshape(1, -1, 3)
        self.fear = fear
        self.calls = []

    def run(self, _outputs, feeds):
        self.calls.append(feeds)
        return self.keypoints, np.array([[self.fear]], np.float32)


def observation(stamp=100., depth=None, quaternion=FACING_X, root=(0., 0., 3.)):
    if depth is None:
        depth = np.full((24, 32), 12., np.float32)
    k = (16., 0., 16., 0., 16., 12., 0., 0., 1.)
    camera = (root[0], root[1], root[2] - .5)
    return DepthObservation(stamp, depth, k, camera, quaternion, root)


def straight(goal_x, count=5):
    return [(goal_x * (i + 1) / count, 0., 0.) for i in range(count)]


class IPlannerBackendTests(unittest.TestCase):
    def setUp(self):
        self.map = SyntheticDepthMap()
        self.map.mark_free((-3, 9), (-3, 3), (0, 5))
        self.envelope = VehicleEnvelope(1., 1., 1.5, .75)
        self.astar = LocalPlanner(self.map, self.envelope, 4000)
        self.start, self.goal = (0., 0., 3.), (5., 0., 3.)
        self.evidence = {cell: state for cell, state, _age in self.map.snapshot(100.)}

    def backend(self, session):
        planner = IPlannerBackend(self.astar, session=session)
        planner.observe(observation())
        return planner

    def test_camera_convention_faces_positive_x(self):
        self.assertTrue(np.allclose(transform_point((0, 0, 1), (0, 0, 0), FACING_X), (1, 0, 0)))

    def test_observed_free_proposal_is_used_and_ends_at_goal(self):
        session = ScriptedSession(straight(5.))
        planner = self.backend(session)
        result = planner.plan(self.start, self.goal, 100.1, evidence=self.evidence)
        self.assertEqual((result.state, result.reason), ('READY', 'observed_route'))
        self.assertEqual(result.path[0], self.start)
        self.assertEqual(result.path[-1], self.goal)
        self.assertTrue(all(type(value) is float for point in result.path for value in point))
        self.assertEqual(planner.diagnostics()['backend'], 'iplanner')
        feeds = session.calls[0]
        self.assertEqual(feeds['depth'].shape, (1, 3, IMAGE_HEIGHT, IMAGE_WIDTH))
        self.assertTrue(np.allclose(feeds['goal'], [[5., 0., 0.]]))

    def test_unobserved_detour_falls_back_to_astar(self):
        planner = self.backend(ScriptedSession([(1, 0, 0), (2, 4, 0), (3, 4, 0), (4, 2, 0), (5, 0, 0)]))
        result = planner.plan(self.start, self.goal, 100.1, evidence=self.evidence)
        self.assertEqual(result.state, 'READY')
        self.assertEqual(planner.diagnostics(),
                         {'backend': 'astar', 'reason': 'observed_route',
                          'iplanner_rejected': 'proposal_not_observed_free', 'fear': 0.})

    def test_predicted_collision_and_missed_goal_fall_back(self):
        for session, reason in ((ScriptedSession(straight(5.), fear=.9), 'predicted_collision'),
                                (ScriptedSession(straight(3.)), 'proposal_misses_goal')):
            with self.subTest(reason=reason):
                planner = self.backend(session)
                planner.plan(self.start, self.goal, 100.1, evidence=self.evidence)
                self.assertEqual(planner.diagnostics()['iplanner_rejected'], reason)

    def test_views_that_cannot_see_the_goal_skip_inference(self):
        cases = (('goal_outside_view', (0., 5., 3.), 100.1),
                 ('no_recent_level_view', self.goal, 120.),
                 ('altitude_change_not_supported', (5., 0., 4.), 100.1))
        for reason, goal, now in cases:
            with self.subTest(reason=reason):
                session = ScriptedSession(straight(5.))
                planner = self.backend(session)
                planner.plan(self.start, goal, now, evidence=self.evidence)
                self.assertEqual(planner.diagnostics()['iplanner_rejected'], reason)
                self.assertEqual(session.calls, [])

    def test_downward_views_are_not_kept_and_reset_clears_views(self):
        planner = IPlannerBackend(self.astar, session=ScriptedSession(straight(5.)))
        down = (1., 0., 0., 0.)  # optical Z maps to warehouse -Z
        self.assertTrue(np.allclose(transform_point((0, 0, 1), (0, 0, 0), down), (0, 0, -1)))
        planner.observe(observation(quaternion=down))
        self.assertEqual(planner.views, {})
        planner.observe(observation())
        self.assertEqual(len(planner.views), 1)
        planner.reset()
        self.assertEqual(planner.views, {})

    def test_envelope_and_route_history_are_shared_with_astar(self):
        planner = IPlannerBackend(self.astar, session=ScriptedSession(straight(5.)))
        carried = VehicleEnvelope(1., 1., 2., .75)
        planner.envelope = carried
        self.assertIs(self.astar.envelope, carried)
        self.astar.previous_path = ((0., 0., 3.), (1., 0., 3.))
        self.assertEqual(planner.previous_path, self.astar.previous_path)
        planner.observe(observation())
        planner.envelope = self.envelope
        planner.plan(self.start, self.goal, 100.1, evidence=self.evidence)
        self.assertEqual(self.astar.previous_path, ())

    def test_virtual_view_shows_obstacles_in_band_but_not_the_package(self):
        planner = IPlannerBackend(self.astar, session=ScriptedSession(straight(5.)))
        wall = np.full((24, 32), 12., np.float32)
        wall[6:18, :] = 4.  # rows around the horizon: a wall 4 m ahead at flight height
        fwd, left = (1., 0.), (0., 1.)
        empty_view = planner.virtual_depth(observation(), None, self.start, fwd, left)
        wall_view = planner.virtual_depth(observation(depth=wall), None, self.start, fwd, left)
        horizon = slice(120, 180)
        # Nothing within 10 m reads as 0 (iPlanner's "no return"); the wall at 4 m
        # appears 0.5 m nearer because the 1.0 m half-width exceeds the 0.5 m training radius.
        self.assertEqual(np.median(empty_view[horizon, 300:340]), 0.)
        self.assertAlmostEqual(float(np.median(wall_view[horizon, 300:340])), 3.5, delta=.15)
        everything = (-50., 50., -50., 50., -50., 50.)
        masked = planner.virtual_depth(observation(depth=wall), everything, self.start, fwd, left)
        self.assertTrue(np.array_equal(masked, empty_view))


if __name__ == '__main__':
    unittest.main()
