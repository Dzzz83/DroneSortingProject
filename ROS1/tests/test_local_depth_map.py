"""Geometric and temporal safety boundaries of the recorded-data local map."""
import math
import itertools
import unittest

import numpy as np

from drone_sorting.mapping.depth_map import DepthObservation, LocalDepthMap, MapSettings


class LocalDepthMapTests(unittest.TestCase):
    def observation(self, depth=3., stamp=10., quaternion=None, position=(.125,.125,1.125), root=(.125,.125,1.625)):
        image = np.full((3,3), np.nan, dtype=np.float32)
        image[1,1] = depth
        q = quaternion or (-math.sqrt(.5),0,0,math.sqrt(.5))
        return DepthObservation(stamp,image,(2,0,1,0,2,1,0,0,1),position,q,root)

    def local(self):
        return LocalDepthMap(MapSettings(pixel_stride=1))

    def test_finite_surface_free_ray_and_occluded_unknown_have_correct_world_positions(self):
        local = self.local()
        local.integrate(self.observation(),10)
        self.assertEqual(local.state_at((.125,3.125,1.125),10),"occupied")
        self.assertEqual(local.state_at((.125,1.125,1.125),10),"free")
        self.assertEqual(local.state_at((.125,4.125,1.125),10),"unknown")
        self.assertEqual(local.state_at((1.125,1.125,1.125),10),"unknown")

    def test_invalid_and_no_hit_do_not_grant_free_space_or_a_vehicle_bootstrap(self):
        for value in (np.nan,np.inf):
            with self.subTest(value=value):
                local=self.local(); local.integrate(self.observation(value),10)
                self.assertEqual(local.snapshot(10),[])
                self.assertEqual(local.state_at((.125,.125,1.625),10),"unknown")

    def test_attached_solid_is_filtered_without_clearing_its_shadow_or_external_obstacles(self):
        local = self.local()
        box = (-.15, .40, 2.85, 3.40, .85, 1.40)
        local.integrate(self.observation(), 10, attached_bounds=box)
        self.assertEqual(local.state_at((.125,3.125,1.125),10), "free")
        self.assertEqual(local.state_at((.125,4.125,1.125),10), "unknown")
        self.assertEqual(local.state_at((1.125,3.125,1.125),10), "unknown")
        # Existing occupied evidence wins even inside a configured self box.
        cell = local.cell_at((.125,3.125,1.125))
        local.cells[cell][1] = 10
        local.integrate(self.observation(stamp=10.1), 10.1, attached_bounds=box)
        self.assertEqual(local.cell_state(cell,10.1), "occupied")
        local.integrate(self.observation(depth=5, stamp=10.2), 10.2, attached_bounds=box)
        self.assertEqual(local.state_at((.125,5.125,1.125),10.2), "occupied")
        local.integrate(self.observation(depth=3.5, stamp=10.3), 10.3, attached_bounds=box)
        self.assertEqual(local.state_at((.125,3.625,1.125),10.3), "occupied")

    def test_opt_in_declared_clear_range_is_bounded_and_has_no_surface(self):
        local = LocalDepthMap(MapSettings(pixel_stride=1, clear_range_evidence=True))
        local.integrate(self.observation(np.inf), 10)
        self.assertEqual(local.state_at((.125, 2.125, 1.125), 10), 'free')
        self.assertFalse(any(state == 'occupied' for _, state, _ in local.snapshot(10)))
        self.assertEqual(local.state_at((.125, 16.125, 1.125), 10), 'unknown')
        self.assertEqual(local.state_at((1.125, 2.125, 1.125), 10), 'unknown')
        local.reset()
        local.integrate(self.observation(np.nan), 10)
        self.assertEqual(local.snapshot(10), [])

    def test_optical_right_down_forward_transform_into_ros_axes(self):
        observation=self.observation()
        image=np.full((3,3),np.nan,dtype=np.float32); image[0,2]=3
        observation=DepthObservation(10,image,observation.intrinsics,observation.position,
                                     observation.quaternion,observation.drone_position)
        points,_=observation.surface_points(1)
        np.testing.assert_allclose(points,[[1.625,3.125,2.625]],atol=1e-6)

    def test_surface_uncertainty_blocks_neighbouring_cells(self):
        # Place the surface near a voxel boundary so its uncertainty spans two cells.
        local=self.local(); local.integrate(self.observation(position=(.24,.125,1.125)),10)
        self.assertEqual(local.state_at((.04,3.12,1.12),10),"occupied")
        self.assertEqual(local.state_at((.3,3.12,1.12),10),"occupied")

    def test_recent_views_survive_camera_turn_but_expire_to_unknown(self):
        local=self.local();local.integrate(self.observation(),10)
        local.integrate(self.observation(stamp=10.2,quaternion=(0,0,0,1)),10.2)
        self.assertEqual(local.state_at((.125,3.125,1.125),10.2),"occupied")
        self.assertEqual(local.snapshot(12.201),[])

    def test_occupied_evidence_wins_until_its_own_age_expires(self):
        local=self.local();local.integrate(self.observation(),10)
        local.integrate(self.observation(depth=5,stamp=11),11)
        self.assertEqual(local.state_at((.125,3.125,1.125),11),"occupied")
        self.assertEqual(local.state_at((.125,3.125,1.125),12.01),"free")
        self.assertEqual(local.state_at((.125,3.125,1.125),13.01),"unknown")

    def test_planning_evidence_matches_snapshot_at_expiry_and_future_boundaries(self):
        local = self.local()
        local.cells = {(0,0,0): [10., 11.], (1,0,0): [12., 9.],
                       (2,0,0): [-math.inf, -math.inf]}
        for now in (9., 10., 11., 12., 13., 13.001, 14.001):
            with self.subTest(now=now):
                self.assertEqual(local.evidence(now),
                                 {cell: state for cell, state, _ in local.snapshot(now)})

    def test_stale_future_and_replayed_data_cannot_refresh_map(self):
        local=self.local();local.integrate(self.observation(),10)
        before=local.snapshot(10)
        for observation,now in [(self.observation(stamp=9),10),(self.observation(stamp=11),10),
                                (self.observation(stamp=11),14)]:
            with self.subTest(stamp=observation.stamp,now=now),self.assertRaises(ValueError):
                local.integrate(observation,now)
        self.assertEqual(local.snapshot(10),before)

    def test_reset_discards_previous_trial_and_accepts_a_new_acquisition_epoch(self):
        local=self.local();local.integrate(self.observation(),10)
        local.reset()
        self.assertEqual(local.snapshot(10),[])
        local.integrate(self.observation(stamp=1),1)
        self.assertEqual(local.state_at((.125,3.125,1.125),1),"occupied")

    def test_moving_window_removes_old_geometry(self):
        local=self.local();local.integrate(self.observation(),10)
        local.integrate(self.observation(stamp=11,position=(100,100,2.5),root=(100,100,3)),11)
        self.assertEqual(local.state_at((.125,3.125,1.125),11),"unknown")

    def test_window_pruning_keeps_inclusive_faces_and_independent_evidence_times(self):
        local = LocalDepthMap(MapSettings(radius=1.,vertical_radius=1.,pixel_stride=1))
        local.cells = {(-4,-4,-4):[8.,-math.inf], (4,4,4):[9.,8.],
                       (0,0,0):[9.,7.], (5,0,0):[9.,9.],
                       (1,0,0):[7.999,-math.inf], (2,0,0):[9.,10.1]}
        local.integrate(self.observation(depth=np.nan,root=(0,0,0)),10.)
        self.assertEqual(set(local.cells),{(-4,-4,-4),(4,4,4),(0,0,0)})
        self.assertEqual(local.cell_state((-4,-4,-4),10.),"free")
        self.assertEqual(local.cell_state((4,4,4),10.),"occupied")
        self.assertEqual(local.cell_state((0,0,0),10.),"free")

    def test_negative_cell_coordinates_and_corner_traversal(self):
        local=self.local()
        self.assertEqual(local.cell_at((-.001,.25,-.25)),(-1,1,-1))
        cells=list(local._ray_cells((.125,.125,.125),(.625,.625,.625)))
        self.assertEqual(cells,[(0,0,0),(1,1,1),(2,2,2)])
        self.assertEqual(list(local._ray_cells((0,0,0),(-.3,0,0))),[(-1,0,0),(-2,0,0)])

    def test_batch_traversal_matches_reference_rays_at_edges_and_random_endpoints(self):
        local = self.local()
        local.bounds = ((-8,8), (-8,8), (-8,8))
        random = np.random.default_rng(42)
        endpoints = np.vstack((random.uniform(-15,15,(200,3)),
                               [[0,0,0],[-.3,0,0],[.5,.5,.5],[.25,0,0]]))
        for start in ((0.,0.,0.), (.125,.125,.125), (-.25,0.,.25), (-4.,0.,0.), (4.,4.,4.)):
            expected = {cell for end in endpoints for cell in local._ray_cells(start, end)
                        if local._inside(cell)}
            self.assertEqual(set(local._free_ray_cells(np.array(start), endpoints)), expected)

    def test_observation_owns_depth_copy_and_rejects_bad_metadata(self):
        observation=self.observation()
        with self.assertRaises(ValueError): observation.depth[0,0]=1
        for depth in (-1,.1,16,-np.inf):
            with self.subTest(depth=depth),self.assertRaises(ValueError): self.observation(depth)
        with self.assertRaises(ValueError):self.observation(quaternion=(0,0,0,4))
        with self.assertRaises(ValueError):MapSettings(maximum_age=-1)

    def test_batched_surface_boxes_match_reference_at_bounds_and_self_returns(self):
        random = np.random.default_rng(271)
        points = np.vstack((random.uniform(-3,3,(300,3)),
                            [[0,0,0],[-.25,.25,.5],[.301,0,0],[2.2,2.2,2.2]],
                            np.repeat([[.25,-.25,.5]], 100, axis=0)))
        for margin in (.1,.4):
            local = LocalDepthMap(MapSettings(surface_margin=margin))
            local.bounds = ((-8,8),)*3
            for attached in (None,(-.3,.3,-.3,.3,-.3,.3)):
                expected = set()
                for point in points:
                    if attached is not None and all(attached[2*i]-.001 <= point[i] <= attached[2*i+1]+.001
                                                    for i in range(3)):
                        continue
                    lower = local.cell_at(point-margin)
                    upper = local.cell_at(point+margin)
                    expected.update(cell for cell in itertools.product(*(range(a,b+1) for a,b in zip(lower,upper)))
                                    if local._inside(cell))
                actual = local._occupied_cells(points, attached)
                self.assertEqual(set(actual), expected)
                self.assertEqual(actual, sorted(expected))

    def test_grid_evidence_matches_sparse_ages_priority_and_snapshot_ownership(self):
        local = self.local()
        local.bounds = ((0,3), (0,0), (0,0))
        local.cells = {(0,0,0):[10.,-math.inf], (1,0,0):[11.,10.],
                       (2,0,0):[9.,12.], (3,0,0):[-math.inf,10.]}
        for now in (9.999,10.,11.,12.,12.000001,13.,14.000001):
            grid = local.grid_evidence(now)
            expected = local.evidence(now)
            self.assertEqual(dict(grid.items()), expected)
            self.assertEqual(bool(grid), bool(expected))
            self.assertEqual(grid.counts(), dict(free=list(expected.values()).count('free'),
                                                occupied=list(expected.values()).count('occupied')))
            for cell in ((0,0,0),(1,0,0),(2,0,0),(3,0,0),(-1,0,0)):
                self.assertEqual(grid.get(cell,'unknown'), expected.get(cell,'unknown'))
        snapshot = local.grid_evidence(10.)
        local.cells[(0,0,0)][1] = 10.
        self.assertEqual(snapshot.get((0,0,0)), 'free')
        self.assertEqual(local.grid_evidence(10.).get((0,0,0)), 'occupied')
        with self.assertRaises(ValueError): snapshot.states[0,0,0] = 2
        with self.assertRaises(ValueError): snapshot.free_mask[0,0,0] = False


if __name__=="__main__":unittest.main()
