"""Shared snapshot validation and loaded projection against physical clearance."""
import base64
import copy
from types import SimpleNamespace
import unittest

import numpy as np
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.occupancy import OccupancyMap
from drone_sorting.mapping.occupancy_projection import project_loaded_grid
from test_occupancy import snapshot


def shared_snapshot(side=32, cell=None):
    shape = (side, side, 24)
    states = np.ones(shape, dtype=np.uint8)
    indices = np.zeros(shape, dtype='<u2')
    if cell is None:
        cell = (side // 2, side // 2, 10)
    states[cell] = 2
    indices[cell] = 2
    return snapshot(version=2, shape=list(shape),
                    states=base64.b64encode(states.tobytes()).decode(),
                    velocity_indices=base64.b64encode(indices.tobytes()).decode(),
                    velocities=[dict(x=0., y=0., z=0., valid=True),
                                dict(x=0., y=0., z=0., valid=False),
                                dict(x=-.5, y=.75, z=0., valid=True)])


class SharedOccupancyTests(unittest.TestCase):
    def test_supported_ranges_signed_velocity_and_immutable_replacement(self):
        for side in (32, 48, 64):
            with self.subTest(side=side):
                local = OccupancyMap()
                data = shared_snapshot(side)
                local.ingest(data, 100.)
                old = local.current
                center = side // 2
                self.assertEqual(old.velocity_indices[center, center, 10], 2)
                self.assertEqual(tuple(old.velocities[2]), (-.5, .75, 0.))
                data['sequence'] = 2
                data['velocities'][2]['x'] = .5
                local.ingest(data, 100.)
                self.assertEqual(old.velocities[2, 0], -.5)
                for array in (old.states, old.velocities, old.velocity_indices, old.velocity_valid):
                    with self.assertRaises(ValueError):
                        array.flat[0] = 0
                # Retained search memory never claims current dynamic velocity.
                self.assertIsNone(local.memory().velocity_indices)

    def test_malformed_velocity_never_commits_partial_state(self):
        local = OccupancyMap()
        good = shared_snapshot()
        local.ingest(good, 100.)
        malformed = [dict(version=True), dict(version=3), dict(shape=[32., 32, 24]),
                     dict(velocity_indices='bad'), dict(velocities=[]), dict(stamp=float('nan')),
                     dict(reset_sequence=-1), dict(session=''), dict(sequence=1)]
        for kind in ('nonfinite', 'reserved', 'bool', 'invalid', 'reference', 'free'):
            data = copy.deepcopy(good)
            data['sequence'] = 2
            if kind == 'nonfinite': data['velocities'][2]['x'] = float('nan')
            elif kind == 'reserved': data['velocities'][0]['x'] = 1
            elif kind == 'bool': data['velocities'][2]['valid'] = 1
            elif kind == 'invalid': data['velocities'][1]['y'] = 1
            else:
                indices = np.frombuffer(base64.b64decode(data['velocity_indices']), dtype='<u2').copy()
                indices[0] = 999 if kind == 'reference' else 2
                data['velocity_indices'] = base64.b64encode(indices.tobytes()).decode()
            malformed.append(data)
        before = local.current
        for case, change in enumerate(malformed):
            with self.subTest(case=case):
                data = dict(good, sequence=2)
                data.update(change)
                with self.assertRaises((ValueError, TypeError, KeyError)):
                    local.ingest(data, 100.)
                self.assertIs(local.current, before)
                self.assertEqual(local.sequence, 1)


class LoadedProjectionTests(unittest.TestCase):
    envelope = VehicleEnvelope(.6, .35, .4, .3)

    def test_projection_matches_full_loaded_clearance_and_axis_order(self):
        local = OccupancyMap()
        local.ingest(shared_snapshot(cell=(12, 18, 10)), 100.)
        channels = project_loaded_grid(local.current, 2.625, self.envelope)
        self.assertEqual(channels.shape, (5, 32, 32))
        self.assertEqual(tuple(channels[:, 18, 12]), (1., 1., -.5, .75, 1.))
        clearance = ObservedClearance(SimpleNamespace(settings=local.settings, bounds=local.current.bounds),
                                      self.envelope, local.current)
        for x in range(32):
            for y in range(32):
                with self.subTest(x=x, y=y):
                    self.assertEqual(channels[1, y, x] == 0,
                                     clearance.volume_free(((x + .5) * .25, (y + .5) * .25, 2.625)))
        self.assertEqual(channels[4, 0, 0], 0)
        self.assertEqual(channels[1, 0, 0], 1)

    def test_fastest_vertical_sample_unknown_velocity_and_missing_span(self):
        data = shared_snapshot()
        states = np.frombuffer(base64.b64decode(data['states']), dtype=np.uint8).copy().reshape(32, 32, 24)
        indices = np.frombuffer(base64.b64decode(data['velocity_indices']), dtype='<u2').copy().reshape(32, 32, 24)
        states[16, 16, 9] = 2
        indices[16, 16, 9] = 3
        data['velocities'].append(dict(x=2., y=-3., z=0., valid=True))
        data['states'] = base64.b64encode(states.tobytes()).decode()
        data['velocity_indices'] = base64.b64encode(indices.tobytes()).decode()
        local = OccupancyMap()
        local.ingest(data, 100.)
        channels = project_loaded_grid(local.current, 2.625, self.envelope)
        self.assertEqual(tuple(channels[2:4, 16, 16]), (2., -3.))
        indices[16, 16, 9] = 1
        data['velocity_indices'] = base64.b64encode(indices.tobytes()).decode()
        data['sequence'] = 2
        local.ingest(data, 100.)
        channels = project_loaded_grid(local.current, 2.625, self.envelope)
        self.assertEqual(channels[4, 16, 16], 0)
        self.assertEqual(channels[0, 16, 16], 1)
        outside = project_loaded_grid(local.current, 0., self.envelope)
        self.assertTrue(np.all(outside[1] == 1))
        self.assertFalse(np.any(outside[4]))

    def test_legacy_evidence_has_no_velocity_validity(self):
        local = OccupancyMap()
        local.ingest(snapshot(), 100.)
        channels = project_loaded_grid(local.current, 2.625, self.envelope)
        self.assertFalse(np.any(channels[4]))


if __name__ == '__main__':
    unittest.main(buffer=True)
