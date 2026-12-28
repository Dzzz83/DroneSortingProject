"""Snapshot identity, full replacement and fresh-versus-memory authorization."""
import base64
import copy
import unittest
import numpy as np
from drone_sorting.mapping.occupancy import OccupancyMap
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import VehicleEnvelope
from types import SimpleNamespace

def snapshot(sequence=1, **changes):
    data = dict(frame='warehouse', resolution=0.25, shape=[32, 32, 24], origin=[0, 0, 0], session='test', reset_sequence=0, sequence=sequence, stamp=100.0, loaded=True, geometry=[dict(bounds=[-0.2, -0.2, -0.2, 0.2, 0.2, 0.2])], states=base64.b64encode(bytes([1]) * (32 * 32 * 24)).decode())
    data.update(changes)
    return data

class OccupancyTests(unittest.TestCase):

    def test_index_order_and_occupied_replaced_by_free(self):
        raw = np.ones((32, 32, 24), dtype=np.uint8)
        raw[2, 3, 4] = 2
        local = OccupancyMap()
        local.ingest(snapshot(states=base64.b64encode(raw.tobytes()).decode()), 100.0)
        self.assertEqual(local.current.get((2, 3, 4)), 'occupied')
        local.ingest(snapshot(2), 100.0)
        self.assertEqual(local.current.get((2, 3, 4)), 'free')
        self.assertTrue(local.fresh(100.5))
        self.assertFalse(local.fresh(100.5001))

    def test_invalid_input_never_commits_partial_state(self):
        local = OccupancyMap()
        local.ingest(snapshot(), 100.0)
        invalid = [dict(shape=[32, 32, 23]), dict(states='bad'), dict(frame='unity'), dict(stamp=99.0), dict(stamp=101.0), dict(sequence=True), dict(loaded='true'), dict(geometry=[dict(bounds=[0, 0, 0, 0, 1, 1])]), dict(resolution=0.1), dict(origin=[0.0, 0, 0])]
        for fields in invalid:
            with self.subTest(fields=fields), self.assertRaises((ValueError, KeyError, TypeError)):
                local.ingest(snapshot(2, **fields), 100.0)
            self.assertEqual(local.sequence, 1)
        with self.assertRaises(ValueError):
            local.ingest(snapshot(), 100.0)

    def test_reset_and_load_changes_discard_memory(self):
        local = OccupancyMap()
        local.ingest(snapshot(), 100.0)
        local.ingest(snapshot(2, origin=[32, 0, 0]), 100.0)
        self.assertEqual(local.memory().get((0, 0, 0)), 'free')
        self.assertIsNone(local.current.get((0, 0, 0)))
        local.ingest(snapshot(3, origin=[32, 0, 0], loaded=False), 100.0)
        self.assertIsNone(local.memory().get((0, 0, 0)))
        local.ingest(snapshot(1, reset_sequence=1), 100.0)
        self.assertIsNone(local.memory().get((32, 0, 0)))

    def test_thin_occupied_cell_blocks_entire_swept_envelope(self):
        raw = np.ones((32, 32, 24), dtype=np.uint8)
        raw[12, 10, 10] = 2
        local = OccupancyMap()
        local.ingest(snapshot(states=base64.b64encode(raw.tobytes()).decode()), 100.0)
        clearance = ObservedClearance(SimpleNamespace(settings=local.settings, bounds=local.current.bounds), VehicleEnvelope(0.1, 0.1, 0.1, 0.1), local.current)
        self.assertTrue(clearance.volume_free((2.125, 2.625, 2.625)))
        self.assertFalse(clearance.sweep_free((2.125, 2.625, 2.625), (3.625, 2.625, 2.625)))
        self.assertFalse(clearance.volume_free((-0.1, 2.0, 2.0)))

    def test_non_object_and_unbounded_snapshot_are_rejected(self):
        local = OccupancyMap()
        for value in ([], None, 'grid'):
            with self.assertRaises(ValueError):
                local.ingest(value, 100.)
        local.ingest(snapshot(), 100.)
        with self.assertRaises(ValueError):
            local.ingest(snapshot(2, origin=[1000000, 0, 0]), 100.)
        self.assertEqual(local.sequence, 1)


class OccupancyMemorySnapshotTests(unittest.TestCase):
    def test_dense_memory_matches_cells_and_old_snapshots_remain_immutable(self):
        local = OccupancyMap()
        local.ingest(snapshot(), 100.)
        previous = local.memory()
        raw = np.ones((32, 32, 24), dtype=np.uint8)
        raw[3, 2, 1] = 2
        local.ingest(snapshot(2, origin=[-4, 7, 0],
                              states=base64.b64encode(raw.tobytes()).decode()), 100.)
        current = local.memory()
        self.assertEqual(current.get((-1, 9, 1)), 'occupied')
        self.assertEqual(previous.get((0, 9, 1)), 'free')
        self.assertIs(local.memory(), current)
        for cell, state in local.cells.items():
            self.assertEqual(current.get(cell), state)
        with self.assertRaises(ValueError):
            previous.states[0, 0, 0] = 2


def occluded_snapshot(sequence, stamp, cells=(), origin=None):
    """Sparse visible cells supplied as (local index, occupancy, velocity index)."""
    states = np.zeros((32, 32, 24), dtype=np.uint8)
    indices = np.zeros(states.shape, dtype='<u2')
    samples = [dict(x=0., y=0., z=0., valid=True), dict(x=0., y=0., z=0., valid=False)]
    for cell, state, index in cells:
        states[cell], indices[cell] = state, index
    if np.any(indices == 2):
        samples.append(dict(x=1., y=0., z=0., valid=True))
    return snapshot(sequence, version=2, stamp=stamp, origin=origin or [0, 0, 0],
                    states=base64.b64encode(states.tobytes()).decode(),
                    velocity_indices=base64.b64encode(indices.tobytes()).decode(), velocities=samples)


class OcclusionTests(unittest.TestCase):
    def test_local_evidence_and_motion_hazards_match_without_search_memory(self):
        search = OccupancyMap()
        local = OccupancyMap(keep_search_memory=False)
        left, right = (3, 4, 12), (4, 4, 12)
        for grid in (search, local):
            grid.ingest(occluded_snapshot(1, 100., [(left, 2, 2), (right, 1, 0)]), 100.)
            grid.ingest(occluded_snapshot(2, 100.1, [(left, 2, 2), (right, 2, 2)]), 100.1)
        self.assertIsNone(local.memory())
        for field in ('states', 'velocity_indices', 'velocities', 'velocity_valid'):
            np.testing.assert_array_equal(getattr(local.current, field), getattr(search.current, field))
        expected = search.motion_hazard(2., 4.)
        actual = local.motion_hazard(2., 4.)
        self.assertIsNotNone(expected)
        self.assertIsNotNone(actual)
        np.testing.assert_array_equal(actual[0], expected[0])
        self.assertEqual(actual[1:], expected[1:])


    def test_memory_retains_last_observation_until_revealed_or_reset(self):
        local = OccupancyMap()
        wall, aisle = (3, 2, 1), (8, 9, 10)
        local.ingest(occluded_snapshot(1, 100., [(wall, 2, 0), (aisle, 1, 0)]), 100.)
        local.ingest(occluded_snapshot(2, 110.), 110.)
        self.assertIsNone(local.current.get(wall))
        self.assertEqual(local.memory().get(wall), 'occupied')
        self.assertEqual(local.memory().get(aisle), 'free')
        self.assertEqual(local.memory().observed_at[wall], 100.)
        self.assertIsNone(local.memory().get((0, 0, 0)))
        local.ingest(occluded_snapshot(3, 111., [(wall, 1, 0), (aisle, 2, 0)]), 111.)
        self.assertEqual(local.memory().get(wall), 'free')
        self.assertEqual(local.memory().get(aisle), 'occupied')
        for change in (dict(session='new'), dict(reset_sequence=2), dict(loaded=False)):
            fresh = OccupancyMap()
            fresh.ingest(snapshot(), 100.)
            fresh.ingest(dict(occluded_snapshot(2, 101.), **change), 101.)
            self.assertIsNone(fresh.memory().get(aisle))

    def test_paused_mover_expires_even_outside_current_grid(self):
        local = OccupancyMap(mover_memory_s=.5)
        cell = (1, 2, 3)
        local.ingest(occluded_snapshot(1, 100., [(cell, 2, 2)]), 100.)
        local.ingest(occluded_snapshot(2, 100.25, [(cell, 2, 0)]), 100.25)
        local.ingest(occluded_snapshot(3, 100.74), 100.74)
        before = local.memory()
        local.ingest(occluded_snapshot(4, 100.75, origin=[-32, 0, 0]), 100.75)
        self.assertIsNone(local.memory().get(cell))
        self.assertEqual(before.get(cell), 'occupied')
        self.assertEqual(before.observed_at[cell], 100.25)

    def test_unknown_cannot_disclose_velocity_or_replace_valid_snapshot(self):
        local = OccupancyMap()
        local.ingest(snapshot(), 100.)
        for state, index in ((0, 2), (0, 1), (3, 0)):
            with self.assertRaises(ValueError):
                local.ingest(occluded_snapshot(2, 100., [((1, 2, 3), state, index)]), 100.)
        data = occluded_snapshot(2, 100.)
        data['velocities'].append(dict(x=1., y=0., z=0., valid=True))
        with self.assertRaises(ValueError):
            local.ingest(data, 100.)
        self.assertEqual(local.sequence, 1)
