"""The transformer planner in the worker: its clock, its memory, and its shipped networks."""
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from drone_sorting.control.planning_worker import PlanningEngine
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.occupancy import EvidenceGrid, GridSettings
from drone_sorting.mapping.transformer import ACTIONS, CONTEXT, VECTOR, TransformerPlanner, Policy, picture, unpack
from drone_sorting.mapping.ppo_policy import VALIDATED_ENVELOPE

ENVELOPE = VehicleEnvelope(**VALIDATED_ENVELOPE)
MODEL = str(Path(__file__).parents[1] / 'package/models/ppo_history')
GOAL = (0., 90., 2.8)


def yard(wall=False):
    """Open 12 m window with a truck 4.5 m ahead (+Y), driving at the drone at 1.5 m/s; optionally a wall at the box."""
    states, indices = np.ones((48, 48, 24), np.uint8), np.zeros((48, 48, 24), np.uint16)
    if wall:
        states[16:32, 31:34] = 2
    states[20:28, 42:46], indices[20:28, 42:46] = 2, 2
    return EvidenceGrid(tuple((o, o + n - 1) for o, n in zip((-24, -24, -1), states.shape)), states, 0., indices,
                        np.array([(0., 0., 0.), (0., 0., 0.), (0., -1.5, 0.)], np.float32), np.array([True, False, True]))


class TransformerConfigurationTests(unittest.TestCase):
    def controller(self, **overrides):
        from drone_sorting.control.motion_controller import MotionController
        from planning_fixtures import InlinePlanningWorker

        params = {'~algorithm': 'transformer', '~ppo_visual': True,
                  '~transformer': dict(model=MODEL, decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)}
        params.update(overrides)
        with patch('rospy.get_param', side_effect=params.get), patch('rospy.Publisher'), \
                patch('rospy.Subscriber'), patch('rospy.loginfo'), \
                patch('drone_sorting.control.motion_controller.PlanningWorker', InlinePlanningWorker):
            return MotionController()

    def test_transformer_ignores_ppo_settings_and_direction_display(self):
        node = self.controller(**{'~ppo': {}, '~ppo_contract': 'invalid'})
        self.assertEqual(node.speed, 1.4)
        self.assertEqual(node.tuning['model'], MODEL)
        self.assertNotIn('contract', node.tuning)
        self.assertIsNone(node.ppo_visual_publisher)
        self.assertEqual(node.planning_worker.compute.algorithm, 'transformer')

    def test_transformer_rejects_round_seven_low_speed(self):
        with self.assertRaisesRegex(ValueError, '1.2 to 2.0'):
            self.controller(**{'~speed': .8})

    def test_old_contract_points_to_new_algorithm(self):
        with self.assertRaisesRegex(ValueError, 'algorithm:=transformer'):
            self.controller(**{'~algorithm': 'ppo', '~ppo_contract': 'history_v1',
                               '~ppo': dict(model='unused', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)})


class TransformerTests(unittest.TestCase):
    def setUp(self):
        self.engine = PlanningEngine('transformer', dict(model=MODEL, decision_s=.1, segment_m=.25,
                                                 goal_radius_m=1., stall_s=30.), 1.4, 4000)
        self.map = SimpleNamespace(current=yard(), settings=GridSettings(), stamp=1000., session='s', reset_sequence=0,
                                   loaded=True, boxes=())

    def call(self, time, generation=0, goal=GOAL):
        return self.engine(SimpleNamespace(
            local_map=self.map, envelope=ENVELOPE, reactive_generation=generation, paused=False, anchor=(0., 0., 2.8),
            goal=goal, target=goal, physical=(0., 0., 2.8), plan_time=time, requested_time=1000.15, observed_time=0.,
            travel_speed=1.4, queue_seconds=0.))

    def test_snapshot_age_comes_from_the_ros_clock(self):
        """Unity's simulation time and ROS time differ, so the planner cannot work the age out itself."""
        self.assertIn(self.call(3.).result.state, ('READY', 'HOLD'))
        self.assertIsInstance(self.engine.planner, TransformerPlanner)
        self.assertAlmostEqual(self.engine.planner.evidence_age, .15)

    def test_memory_survives_stops_but_not_a_new_trip(self):
        for k in range(8):
            self.call(3. + .1 * k, generation=k // 3)  # the worker's generation changes after waits and stops
        planner = self.engine.planner
        self.assertEqual((planner.decisions, len(planner.policy.tokens)), (8, 4))
        self.call(3.8, goal=(5., 80., 2.8))
        self.assertIs(self.engine.planner, planner)
        self.assertEqual((planner.decisions, len(planner.policy.tokens)), (1, 1))

    def test_a_turn_is_at_most_twelve_degrees(self):
        self.call(3.)
        heading = self.engine.planner.heading
        for k in range(1, 12):
            self.call(3. + .1 * k)
            self.assertLessEqual(abs(math.remainder(self.engine.planner.heading - heading, 2 * math.pi)), math.radians(12.) + 1e-9)
            heading = self.engine.planner.heading

    def hover(self, prefer, seconds=3.):
        """Fly in place with a policy that scores by heading, and return the actions it ends up with."""
        self.call(3.)
        planner, actions = self.engine.planner, []
        planner.policy = lambda view: prefer(planner)
        planner.heading, planner.spot = math.pi / 2, None  # whatever the shipped policy did first
        for k in range(1, int(seconds * 10)):
            self.call(3. + .1 * k)
            actions.append(planner.action)
        return planner, actions

    def test_a_hover_does_not_turn_back_and_forth(self):
        """Seen offline: turn left, turn right, until the trip was given up."""
        def undecided(planner):
            return np.eye(len(ACTIONS))[5 if planner.action != 5 else 7]
        planner, actions = self.hover(undecided)
        self.assertEqual(set(actions[2:8]), {5, 7})  # the first second is left alone
        turns = {ACTIONS[a][0] for a in actions[14:] if not ACTIONS[a][1]} - {0.}
        self.assertLessEqual(len(turns), 1)

    def test_a_hover_does_not_ask_for_a_blocked_move(self):
        self.map.current = yard(wall=True)
        def stubborn(planner):
            return np.array([0., 0., 9., 0., 0., 5., 1., 1.])
        planner, actions = self.hover(stubborn)
        self.assertEqual(set(actions[2:8]), {2})  # the first second is left alone
        turned = next((k for k in range(2, len(actions)) if actions[k] != 2), len(actions))
        self.assertLess(turned, 14)
        self.assertEqual(actions[turned], 5)  # its next choice, a turn
        self.assertIn(2, actions[turned:])  # and flies once it has turned clear

    def test_recorded_hover_can_reverse_once_only_with_a_clear_exit(self):
        scores = np.array([-3.136, .289, .030, -1.727, .830, -1.283, .974, 4.970])
        for mirrored in (False, True):
            for blocked in (True, False):
                self.map.current = yard(wall=blocked)
                self.call(3.)
                planner = self.engine.planner
                planner.heading = math.pi / 2
                planner.spot = start = (0., 0., 2.8)
                planner.spot_time = 3.
                planner.spin = 1. if mirrored else -1.
                planner.reversed_at_spot = False
                raw = np.r_[scores[:5][::-1], scores[5:][::-1]] if mirrored else scores
                planner.policy = lambda _: raw
                action = planner.choose(None, start, start, GOAL, 5.)
                if blocked:
                    self.assertEqual(ACTIONS[action], (planner.spin, False))
                    self.assertFalse(planner.reversed_at_spot)
                else:
                    self.assertEqual(action, int(raw.argmax()))
                    raw[5], raw[7] = raw[7], raw[5]
                    next_action = planner.choose(None, start, start, GOAL, 6.)
                    self.assertTrue(ACTIONS[next_action][1])
                    raw[5], raw[7] = raw[7], raw[5]

    def after_reversal(self, scores, spin, mirrored=False):
        self.call(3.)
        planner = self.engine.planner
        planner.spot = (0., 0., 2.8)
        planner.spot_time = 3.
        planner.heading = math.pi / 2
        planner.reversed_at_spot = True
        planner.spin = -spin if mirrored else spin
        if mirrored:
            scores = np.r_[scores[:5][::-1], scores[5:][::-1]]
        planner.policy = lambda _: scores
        return planner

    def test_constant_replay_prefers_best_clear_move_after_reversal(self):
        scores = np.array([3.05, .37, -3.78, -2.06, -2.98, 13.58, 4.95, 2.59])
        for mirrored in (False, True):
            planner = self.after_reversal(scores, 1., mirrored)
            action = planner.choose(None, planner.spot, planner.spot, GOAL, 5.)
            self.assertEqual(action, 4 if mirrored else 0)
            self.assertEqual(planner.turn_review['filtered'], 6)
            self.assertEqual(planner.turn_review['selected'], action)

    def test_dynamic_replay_keeps_turning_until_a_move_is_clear(self):
        scores = np.array([-1.92, 1.62, -4.04, -3.22, 2.44, 3.86, 8.01, 10.04])
        for mirrored in (False, True):
            planner = self.after_reversal(scores, -1., mirrored)
            start, spin = planner.spot, planner.spin
            # Only the half-plane behind the original heading is open.
            with patch.object(planner.clearance, 'sweep_free', side_effect=lambda a, b: b[1] <= 0):
                for step in range(6):
                    action = planner.choose(None, start, start, GOAL, 6. + step * .2)
                    if ACTIONS[action][1]:
                        break
                    self.assertEqual(ACTIONS[action], (spin, False))
                    planner.heading -= spin * math.radians(24)
                self.assertTrue(ACTIONS[action][1])

    def test_no_exit_or_deliberate_wait_after_reversal(self):
        planner = self.after_reversal(np.array([0.] * 6 + [1., 2.]), -1.)
        start = planner.spot
        with patch.object(planner.clearance, 'sweep_free', return_value=False):
            self.assertEqual(planner.choose(None, start, start, GOAL, 8.), 6)
        planner.policy = lambda _: np.eye(len(ACTIONS))[6]
        self.assertEqual(planner.choose(None, start, start, GOAL, 9.), 6)

    def test_half_steering_recovers_with_a_supported_stationary_turn(self):
        self.call(3.)
        planner = self.engine.planner
        start = (0., 0., 2.8)
        for direction in (-1., 1.):
            with self.subTest(direction=direction):
                planner.spot = None
                planner.heading = math.pi / 2
                steering = ACTIONS.index((direction * .5, True))
                planner.policy = lambda _: np.eye(len(ACTIONS))[steering]
                self.assertEqual(planner.choose(None, start, start, GOAL, 4.), steering)

                # The opposite turn is filtered and the only exit is behind us.
                scores = np.zeros(len(ACTIONS))
                scores[ACTIONS.index((-direction, False))] = 2.
                scores[ACTIONS.index((0., False))] = 1.
                planner.policy = lambda _: scores
                with patch.object(planner.clearance, 'sweep_free', side_effect=lambda a, b: b[1] < 0):
                    action = planner.choose(None, start, start, GOAL, 6.)
                self.assertEqual(ACTIONS[action], (direction, False))

    def test_blocked_first_reversal_keeps_turning_to_a_clear_exit(self):
        scores = np.array([2.41, .17, -.58, -3.18, -6.59, 11.94, 3.90, 2.61])
        for mirrored in (False, True):
            planner = self.after_reversal(scores, 1., mirrored)
            planner.reversed_at_spot = False
            start, spin = planner.spot, planner.spin
            with patch.object(planner.clearance, 'sweep_free', side_effect=lambda a, b: b[1] <= 0):
                for step in range(4):
                    action = planner.choose(None, start, start, GOAL, 5. + step * .2)
                    self.assertEqual(ACTIONS[action], (spin, False))
                    planner.heading -= spin * math.radians(24)
                action = planner.choose(None, start, start, GOAL, 6.)
                self.assertTrue(ACTIONS[action][1])

    def test_wait_fixture_rechecks_other_moves_as_traffic_clears(self):
        scores = np.array([4.73, -1.45, -.68, -2.08, -4.32, 10.37, 3.61, 1.99])
        planner = self.after_reversal(scores, 1.)
        planner.reversed_at_spot = False
        start = planner.spot
        with patch.object(planner.clearance, 'sweep_free', return_value=False):
            self.assertEqual(planner.choose(None, start, start, GOAL, 5.), 6)
        with patch.object(planner.clearance, 'sweep_free', side_effect=lambda a, b: b[0] >= -1e-8):
            self.assertEqual(planner.choose(None, start, start, GOAL, 5.2), 2)

    def test_policy_wait_is_sampled_without_forcing_motion(self):
        scores = np.array([-.72, -.55, -4.42, -1.53, -3.42, 10.98, 12.81, 10.40])
        planner = self.after_reversal(scores, -1.)
        start = planner.spot
        for now, sampled in ((5., True), (5.2, False), (10., True)):
            planner.turn_review = None
            self.assertEqual(planner.choose(None, start, start, GOAL, now), 6)
            self.assertEqual(planner.turn_review is not None, sampled)
            if sampled:
                self.assertEqual(planner.turn_review['preferred'], 6)
                self.assertEqual(planner.turn_review['selected'], 6)

    def test_a_plain_wait_is_never_overruled(self):
        _, actions = self.hover(lambda planner: np.eye(len(ACTIONS))[6])
        self.assertEqual(set(actions[2:]), {6})

    def test_wait_is_not_a_sixty_second_stall(self):
        planner, _ = self.hover(lambda _: np.eye(len(ACTIONS))[6])
        self.assertTrue(planner.intentional_wait)
        self.assertEqual(self.call(67.).result.reason, 'transformer_wait')

    def test_speeds_it_never_trained_at_are_refused(self):
        for speed in (.4, 1.1):
            self.engine.speed, self.engine.planner = speed, None
            with self.assertRaisesRegex(ValueError, 'trained for'):
                self.call(3.)

    def test_picture_carries_the_truck_and_its_velocity(self):
        image = unpack(*picture(yard(), 2.8, ENVELOPE))
        truck = np.zeros((48, 48), bool)
        truck[42:46, 20:28] = True
        np.testing.assert_array_equal(image[0] > 0, truck)
        np.testing.assert_allclose(image[3], truck * -.6, atol=1e-6)
        self.assertFalse(image[2].any())

    def test_shipped_networks_give_the_training_machines_scores(self):
        """Recorded with onnxruntime 1.23 on Windows; the ROS image has 1.9."""
        saved, policy = np.load(str(Path(__file__).parent / 'fixtures/history_steps.npz')), Policy(MODEL)
        self.assertGreater(len(saved['scores']), CONTEXT)
        self.assertEqual(saved['vector'].shape[1], VECTOR)
        for k, expected in enumerate(saved['scores']):
            got = policy(dict(vector=saved['vector'][k], masks=saved['masks'][k], velocities=saved['velocities'][k]))
            np.testing.assert_allclose(got, expected, atol=1e-3, err_msg='step %d' % k)
        self.assertEqual(len(got), len(ACTIONS))


if __name__ == '__main__':
    unittest.main()
