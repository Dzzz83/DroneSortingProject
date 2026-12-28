"""Round 7 traffic inputs: equal to Unity's training sensor, and safe trip handling."""
import base64
import gzip
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.occupancy import EvidenceGrid, GridSettings, OccupancyMap
from drone_sorting.mapping.ppo_policy import DIRECTIONS, VALIDATED_ENVELOPE, free_travel
from drone_sorting.mapping.ppo_traffic import (
    INPUTS, SIZE, TRAVEL_RANGE, Movers, TrafficPpoPlanner, predictions, without_movers)

ENVELOPE = VehicleEnvelope(**VALIDATED_ENVELOPE)
SETTINGS = dict(speed=1.5, decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)


def grid(origin, states, indices, velocities):
    shape = states.shape
    bounds = tuple((o, o + n - 1) for o, n in zip(origin, shape))
    return EvidenceGrid(bounds, states, 0., indices, np.array(velocities, np.float32),
                        np.array([True, False] + [True] * (len(velocities) - 2)))


def sense(evidence, position, heading, speed, lag):
    view = SimpleNamespace(settings=GridSettings(), bounds=evidence.bounds)
    clearance = ObservedClearance(view, ENVELOPE, evidence)
    travel = free_travel(clearance, position, heading, TRAVEL_RANGE)
    static = free_travel(without_movers(clearance, evidence, view.settings, ENVELOPE), position, heading, TRAVEL_RANGE)
    movers = Movers(evidence, ENVELOPE, .25)
    return np.concatenate((travel / TRAVEL_RANGE, predictions(movers, static, position, heading, speed, lag)))


def yard(mover=None, velocity=(0., -1.5, 0.)):
    """Open 12 m window around (0, 0, 2.8), optionally with a moving box (cell bounds)."""
    states = np.ones((48, 48, 24), np.uint8)
    indices = np.zeros(states.shape, np.uint16)
    if mover:
        cells = tuple(slice(lo + 24, hi + 24) for lo, hi in mover) + (slice(0, 24),)
        states[cells], indices[cells] = 2, 2
    return grid((-24, -24, -1), states, indices, [(0., 0., 0.), (0., 0., 0.), velocity])


class SensingTests(unittest.TestCase):
    def test_equals_the_training_sensor_on_real_unity_captures(self):
        path = Path(__file__).parent / 'fixtures/traffic_sensing.json.gzip'
        cases = json.loads(gzip.open(path).read())['cases']
        self.assertEqual(len(cases), 40)
        seen = 0
        for number, case in enumerate(cases):
            states = np.frombuffer(base64.b64decode(case['states']), np.uint8).reshape(case['shape']).copy()
            indices = np.frombuffer(base64.b64decode(case['velocity_indices']), '<u2').reshape(case['shape']).copy()
            evidence = grid(case['origin'], states, indices, [[v[a] for a in 'xyz'] for v in case['velocities']])
            got = sense(evidence, tuple(case['position'][a] for a in 'xyz'), case['heading'], case['speed'], case['lag'])
            self.assertEqual(len(got), SIZE)
            np.testing.assert_allclose(got, case['expected'], atol=2e-3, err_msg=f'case {number}')
            seen += got[-5] > 0
        self.assertGreater(seen, 15)

    def test_oncoming_mover_shortens_the_prediction_but_not_the_present(self):
        # 4.5 m ahead (+Y), driving at the drone at 1.5 m/s.
        evidence = yard(((-4, 4), (18, 22)))
        got = sense(evidence, (0., 0., 2.8), math.pi / 2, 1.5, 0.)
        self.assertGreater(got[0], got[DIRECTIONS])            # ahead: free now, not for long
        self.assertEqual(got[DIRECTIONS + 8], 1.)              # behind: away at the same speed
        self.assertLess(got[2 * DIRECTIONS], 1.)               # it cannot stay
        self.assertEqual(got[-5], 1.)
        np.testing.assert_allclose(got[-4:], (4.5 / 6., 0., -.75, 0.), atol=1e-6)
        later = sense(evidence, (0., 0., 2.8), math.pi / 2, 1.5, .5)
        self.assertLess(later[2 * DIRECTIONS], got[2 * DIRECTIONS])

    def test_open_yard_is_clear_everywhere(self):
        np.testing.assert_array_equal(sense(yard(), (0., 0., 2.8), .3, 2., .1), [1.] * 33 + [0.] * 5)


class PlannerTests(unittest.TestCase):
    def planner(self, evidence, turn=0., **settings):
        local = OccupancyMap()
        local.current, local.bounds = evidence, evidence.bounds
        self.inputs = []
        return TrafficPpoPlanner(local, ENVELOPE, {**SETTINGS, **settings},
                                 policy=lambda values: self.inputs.append(values) or turn)

    def test_plans_with_every_input_and_corrects_for_queue_and_snapshot_age(self):
        planner = self.planner(yard(((-4, 4), (18, 22))))
        planner.evidence_age = .1
        result = planner.plan((0., .24, 2.8), (0., 30., 2.8), 1., None, physical=(0., 0., 2.8))
        self.assertEqual((result.state, len(self.inputs[0])), ('READY', INPUTS))
        expected = (4.5 - .24 - 1.5 * (.1 + .24 / 1.5)) / 6.
        self.assertAlmostEqual(float(self.inputs[0][2 * DIRECTIONS + 2]), expected, places=5)

    def test_a_stop_keeps_the_trip_memory(self):
        planner = self.planner(yard())
        planner.plan((0., 0., 2.8), (0., 30., 2.8), 1., None)
        memory = planner.memory
        planner.cancel()
        self.assertTrue(planner.decision_due(1.))
        planner.plan((0., .1, 2.8), (0., 30., 2.8), 1.05, None)
        self.assertIs(planner.memory, memory)

    def test_wait_retains_approach_and_trip_then_resumes_after_crossing(self):
        # A lateral mover crosses the northward approach without threatening
        # the current hover. Round 7 would otherwise steer to bypass it.
        crossing = yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.))
        planner = self.planner(yard(), approach_wait=True)
        start, goal = (0., 0., 2.8), (0., 30., 2.8)
        planner.plan(start, goal, 1., None)
        memory, heading = planner.memory, planner.heading
        planner.map.current = crossing
        result = planner.plan(start, goal, 1.1, None)
        self.assertEqual((result.state, result.reason), ('HOLD', 'ppo_wait'))
        target = planner.approach_target
        self.assertIsNotNone(target)
        wait_review = planner.approach_review
        self.assertEqual(target[:2], (0., 3.))
        planner.cancel()
        self.assertEqual(planner.approach_target, target)
        self.assertIs(planner.memory, memory)
        self.assertEqual(planner.heading, heading)
        self.assertEqual(planner.plan(start, goal, 2., None).reason, 'ppo_wait')
        planner.map.current = yard()
        result = planner.plan(start, goal, 3., None)
        self.assertEqual(result.state, 'READY')
        self.assertTrue(wait_review['waiting'])
        self.assertFalse(planner.approach_review['waiting'])
        self.assertEqual(planner.policy_review['steering_target'], list(target))
        self.assertIs(planner.memory, memory)
        self.assertEqual(planner.destination, goal)
        self.assertAlmostEqual(planner.policy_review['input'][40], 3. / 20.)
        self.assertEqual(planner.memory.best, 30.)

    def test_persistent_crossing_has_a_bounded_wait(self):
        planner = self.planner(yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.)), approach_wait=True)
        start, goal = (0., 0., 2.8), (0., 30., 2.8)
        self.assertEqual(planner.plan(start, goal, 1., None).reason, 'ppo_wait')
        result = planner.plan(start, goal, 31., None)
        self.assertEqual((result.state, result.reason), ('FAILED', 'ppo_traffic_wait_timeout'))

    def test_short_visible_route_waits_without_creating_an_already_reached_target(self):
        planner = self.planner(yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.)), approach_wait=True)
        start, goal = (0., 0., 2.8), (0., 30., 2.8)
        blocked = np.r_[np.zeros(16), 1., np.zeros(5)]
        with patch('drone_sorting.mapping.ppo_traffic.free_travel', return_value=np.ones(16)), \
                patch('drone_sorting.mapping.ppo_traffic.predictions', return_value=blocked), \
                patch.object(ObservedClearance, 'sweep_free', side_effect=lambda a, b: math.dist(a, b) <= 1.):
            self.assertEqual(planner.plan(start, goal, 1., None).reason, 'ppo_wait')
            self.assertIsNone(planner.approach_target)
            self.assertEqual(planner.plan(start, goal, 1., None).reason, 'ppo_wait')
            self.assertIsNone(planner.approach_target)
        # The crossing clears and reveals enough approach for a useful target.
        # Retain the intention to guide after the wait even without a prior target.
        planner.map.current = yard()
        self.assertEqual(planner.plan(start, goal, 2., None).state, 'READY')
        self.assertEqual(planner.approach_target, (0., 3., 2.8))
        self.assertEqual(planner.policy_review['steering_target'], [0., 3., 2.8])

    def test_sampled_travel_cannot_create_a_target_without_continuous_clearance(self):
        planner = self.planner(yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.)), approach_wait=True)
        blocked = np.r_[np.zeros(16), 1., np.zeros(5)]
        with patch('drone_sorting.mapping.ppo_traffic.free_travel', return_value=np.full(16, 3.)), \
                patch('drone_sorting.mapping.ppo_traffic.predictions', return_value=blocked), \
                patch.object(ObservedClearance, 'sweep_free', return_value=False):
            self.assertEqual(planner.plan((0., 0., 2.8), (0., 30., 2.8), 1., None).reason, 'ppo_wait')
            self.assertIsNone(planner.approach_target)

    def test_threatened_hover_does_not_request_intentional_wait(self):
        planner = self.planner(yard(((-4, 4), (18, 22))), approach_wait=True)
        result = planner.plan((0., 0., 2.8), (0., 30., 2.8), 1., None)
        self.assertNotEqual(result.reason, 'ppo_wait')

    def test_unknown_approach_invalidates_target_and_destination_reset_clears_it(self):
        planner = self.planner(yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.)), approach_wait=True)
        start, goal = (0., 0., 2.8), (0., 30., 2.8)
        planner.plan(start, goal, 1., None)
        changed = yard()
        # Unknown cells at the target, outside the current loaded envelope.
        states = changed.states.copy()
        states[:, 34:, :] = 0
        changed = grid((-24, -24, -1), states, np.zeros(states.shape, np.uint16),
                       [(0., 0., 0.), (0., 0., 0.)])
        planner.map.current = changed
        planner.plan(start, goal, 2., None)
        self.assertIsNone(planner.approach_target)
        planner.map.current = yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.))
        planner.plan(start, goal, 3., None)
        self.assertIsNotNone(planner.approach_target)
        planner.plan(start, (0., -30., 2.8), 4., None)
        self.assertIsNone(planner.approach_target)

    def test_queue_tip_does_not_consume_approach_or_reset_final_goal_history(self):
        planner = self.planner(yard(((10, 14), (8, 12)), velocity=(-1.5, 0., 0.)), approach_wait=True)
        start, goal = (0., 0., 2.8), (0., 30., 2.8)
        planner.plan(start, goal, 1., None)
        target = planner.approach_target
        planner.map.current = yard()
        planner.plan((0., 2.2, 2.8), goal, 2., None, physical=start)
        self.assertEqual(planner.approach_target, target)
        self.assertEqual(planner.memory.best, 30.)
        memory = planner.memory
        planner.plan((0., 2.3, 2.8), goal, 2.2, None, physical=(0., 2.1, 2.8))
        self.assertIsNone(planner.approach_target)
        self.assertIs(planner.memory, memory)
        self.assertAlmostEqual(planner.memory.best, 27.9)

    def test_refuses_speeds_it_never_trained_for(self):
        for speed in (.4, 2.5):
            with self.assertRaisesRegex(ValueError, 'trained for'):
                self.planner(yard(), speed=speed)

    def test_visual_payload_uses_traffic_onnx_distribution_and_clears_on_cancel(self):
        model_path = Path(__file__).resolve().parents[1] / 'package/models/ppo_traffic.onnx'
        local = OccupancyMap()
        evidence = yard(((-4, 4), (18, 22)))
        local.current, local.bounds = evidence, evidence.bounds
        planner = TrafficPpoPlanner(local, ENVELOPE, {**SETTINGS, 'model': str(model_path), 'visual': True})
        result = planner.plan((0., 0., 2.8), (0., 30., 2.8), 1., None)
        self.assertEqual(result.state, 'READY')
        self.assertIsNotNone(planner.last_visual)
        self.assertAlmostEqual(planner.last_visual['heading_rad'], math.pi / 2)
        self.assertAlmostEqual(sum(planner.last_visual['slice_probs']), 1., places=12)
        memory = planner.memory
        planner.cancel()
        self.assertIsNone(planner.last_visual)
        self.assertIs(planner.memory, memory)
        plain = self.planner(evidence)
        plain.plan((0., 0., 2.8), (0., 30., 2.8), 1., None)
        self.assertIsNone(plain.last_visual)


if __name__ == '__main__':
    unittest.main()
