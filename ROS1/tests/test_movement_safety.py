"""Kinematic safety decisions independent of the planner and ROS transport."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from drone_sorting.control.movement_safety import Traffic, normal_speed
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.occupancy import EvidenceGrid

START = (4., 4., 3.)
ENVELOPE = VehicleEnvelope(.45, .45, .65, .3)


def scene(cells, roof=False):
    states = np.ones((32, 32, 24), dtype=np.uint8)
    if roof:
        states[:, :, 14:] = 0
    indices = np.zeros_like(states)
    velocities = [(0., 0., 0.)]
    for cell, velocity in cells:
        indices[cell] = len(velocities)
        velocities.append(velocity)
        states[cell] = 2
    bounds = ((0, 31), (0, 31), (0, 23))
    grid = EvidenceGrid(bounds, states, 100., indices, np.array(velocities), np.ones(len(velocities), bool))
    view = SimpleNamespace(bounds=bounds, settings=SimpleNamespace(resolution=.25))
    return Traffic(grid, ENVELOPE, .25), ObservedClearance(view, ENVELOPE, grid)


class TrafficTests(unittest.TestCase):
    def test_intersection_between_samples_and_beyond_loaded_height(self):
        traffic, _ = scene([((10, 16, 12), (10., 0., 0.))])
        self.assertTrue(traffic.threatened(START, 0., (), .3))
        self.assertFalse(traffic.threatened(START, .3, (), .3))
        self.assertFalse(traffic.threatened((4., 4., 4.5), 0., (), .3))

    def test_safe_wait_but_unsafe_queued_turn(self):
        traffic, _ = scene([((12, 19, 12), (1., 0., 0.))])
        self.assertFalse(traffic.threatened(START, 0., (), 2.))
        bend, end = (4., 4.5, 3.), (3.5, 4.5, 3.)
        self.assertTrue(traffic.threatened(START, 0., [(START, bend, .25), (bend, end, .25)], .1))

    def test_head_on_escape_avoids_second_mover_and_unknown_roof(self):
        traffic, clearance = scene([((10, 16, 12), (1., 0., 0.)),
                                    ((22, 16, 12), (-1., 0., 0.))], roof=True)
        self.assertTrue(traffic.threatened(START, 0., (), 1.25))
        end, speed, risk = traffic.escape(clearance, START, .08, 2., True)
        self.assertFalse(risk)
        self.assertLessEqual(end[2], 3.2)
        self.assertTrue(clearance.sweep_free(START, end))
        self.assertTrue(math.isinf(traffic.first_hit(START, end, .08, math.dist(START, end)/speed)))

    def test_diagonal_only_and_blocked_exits(self):
        traffic, _ = scene([((10, 16, 12), (1., 0., 0.))])
        clearance = Mock()
        clearance.sweep_free.side_effect = lambda a, b: b[2] > a[2] and b[1] > a[1]
        end, speed, _ = traffic.escape(clearance, START, .08, 2., True)
        self.assertGreater(end[2], START[2])
        self.assertGreater(end[1], START[1])
        self.assertLessEqual(math.dist(START, end), 1.25 * speed + 1e-9)
        clearance.sweep_free.side_effect = None
        clearance.sweep_free.return_value = False
        self.assertIsNone(traffic.escape(clearance, START, .08, 2., True))

    def test_no_escape_can_start_inside_the_predicted_margin(self):
        traffic, clearance = scene([((13, 16, 12), (1., 0., 0.))])
        self.assertTrue(clearance.volume_free(START))
        self.assertEqual(traffic.first_hit(START, START, .03, 0., .05), 0.)
        self.assertIsNone(traffic.escape(clearance, START, .03, 2., True, .05))

    def test_near_miss_and_late_response(self):
        traffic, _ = scene([((10, 16, 12), (1., 0., 0.))])
        self.assertFalse(traffic.threatened(START, 0., (), .4))
        self.assertTrue(traffic.threatened(START, .35, (), .4))


class SpeedTests(unittest.TestCase):
    def test_latency_visibility_turn_and_restoration(self):
        _, clear = scene([])
        route = (START, (4.25, 4., 3.))
        def choose(delay=.1, desired=None, previous=1., path=route):
            return normal_speed(clear, START, path, 2., desired, delay, previous)
        self.assertEqual(choose(), (2., 'cruise'))
        self.assertLess(choose(.45)[0], 2.)
        self.assertEqual(choose(previous=1.95)[0], 2.)
        self.assertEqual(choose(desired=0.)[0], 0.)
        self.assertEqual(choose(desired=1.37)[0], 1.37)
        self.assertEqual(choose(path=route + ((4.25, 5., 3.),))[1], 'bend')
        _, clear = scene([((20, 16, 12), (0., 0., 0.))])
        self.assertEqual(choose()[1], 'visibility')
        _, clear = scene([((16, 18, 12), (0., 0., 0.))])
        self.assertEqual(choose(), (2., 'cruise'))

    def test_visibility_follows_a_known_corner_but_never_cuts_it(self):
        _, clear = scene([((19, 16, 12), (0., 0., 0.))])
        route = (START, (4.25, 4., 3.), (4.25, 6., 3.))
        self.assertEqual(normal_speed(clear, START, route, 2., None, .2, 0.), (.8, 'bend'))
        self.assertLess(normal_speed(clear, START, route[:2], 2., None, .2, 0.)[0], .8)
        _, blocked = scene([((16, 18, 12), (0., 0., 0.))])
        self.assertLess(normal_speed(blocked, START, route, 2., None, .2, 0.)[0], .8)
        self.assertEqual(normal_speed(clear, START, route[:2], 2., None, .2, .28)[1], 'visibility')
