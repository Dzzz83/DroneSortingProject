"""Opt-in native traversal must exactly preserve the established voxel evidence."""
import dataclasses
import itertools
import unittest
from unittest.mock import patch

import numpy as np

from drone_sorting.mapping import depth_map
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.observations import RayObservation


@unittest.skipUnless(depth_map._drone_sorting_raytrace is not None, 'Build the Catkin native helper to test acceleration')
class NativeTraversalTests(unittest.TestCase):
    def test_random_boundary_tied_and_zero_length_rays_match_numpy(self):
        random = np.random.RandomState(42)
        settings = MapSettings(resolution=.1, radius=2, vertical_radius=1, maximum_age=6)
        reference = LocalDepthMap(settings)
        native = LocalDepthMap(dataclasses.replace(settings, accelerated_rays=True))
        for origin in ((0., 0., 0.), (-.2, .1, -.3), (.099999999, -.000000001, .5)):
            for local in (reference, native):
                local.bounds = ((-20, 20), (-20, 20), (-10, 10))
            endpoints = np.concatenate((random.uniform(-15, 15, (300, 3)),
                np.array(list(itertools.product((-.2, 0., .1, .5), repeat=3))),
                np.tile(origin, (10, 1))))
            with self.subTest(origin=origin):
                self.assertEqual(reference._free_ray_cells(np.array(origin), endpoints),
                                 native._free_ray_cells(np.array(origin), endpoints))
        # Outside-origin handling deliberately retains the existing NumPy path.
        outside = np.array((3., 0., 0.))
        self.assertEqual(reference._free_ray_cells(outside, endpoints), native._free_ray_cells(outside, endpoints))

    def test_integrated_cells_ages_window_and_occupied_priority_match(self):
        settings = MapSettings(resolution=.1, radius=2, vertical_radius=1, maximum_age=6, clear_range_evidence=True)
        reference, native = LocalDepthMap(settings), LocalDepthMap(dataclasses.replace(settings, accelerated_rays=True))
        random = np.random.RandomState(13)
        for index in range(6):
            origin = np.array((index*.15, -.25, 1.))
            points = random.uniform((-3, -3, .2), (3, 3, 2.5), (100, 3))
            hits = np.arange(len(points)) % 3 == 0
            clear = np.arange(len(points)) % 3 == 1
            observation = RayObservation(10.+index*.2, tuple(origin), (0, 0, 0, 1), tuple(origin), points,
                                         np.linalg.norm(points-origin, axis=1), hits, clear)
            for local in (reference, native):
                local.integrate(observation, observation.stamp, source='camera' if index % 2 else 'range')
            self.assertEqual(reference.cells, native.cells)
            self.assertEqual(reference.source_stamps, native.source_stamps)
            for now in (observation.stamp, observation.stamp+5.9, observation.stamp+6.01):
                np.testing.assert_array_equal(reference.grid_evidence(now).states, native.grid_evidence(now).states)

    def test_native_buffer_and_index_contract_rejects_invalid_inputs(self):
        kernel = depth_map._drone_sorting_raytrace
        bounds = (-2, 2, -2, 2, -2, 2)
        for points in (np.ones((3, 3), dtype=np.float32), np.ones((3, 4)),
                       np.ones((3, 6))[:, ::2], np.array([[float('nan'), 0, 0]])):
            with self.subTest(points=points), self.assertRaises(ValueError):
                kernel.free_mask(points, (0, 0, 0), .1, bounds)
        points = np.ones((1, 3))
        for origin, resolution, window in [((1, 0, 0), .1, bounds), ((0, 0, 0), 0, bounds),
                                           ((0, 0, 0), .1, (2, -2, -2, 2, -2, 2))]:
            with self.subTest(origin=origin, resolution=resolution, window=window), self.assertRaises(ValueError):
                kernel.free_mask(points, origin, resolution, window)


class NativeAvailabilityTests(unittest.TestCase):
    def test_opt_in_cannot_silently_claim_native_when_helper_is_missing(self):
        with patch.object(depth_map, '_drone_sorting_raytrace', None):
            LocalDepthMap()  # Existing default remains available.
            with self.assertRaisesRegex(ValueError, 'build the Catkin'):
                LocalDepthMap(MapSettings(accelerated_rays=True))
        with self.assertRaises(ValueError):
            MapSettings(accelerated_rays=1)
