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
