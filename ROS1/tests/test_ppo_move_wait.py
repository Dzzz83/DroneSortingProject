"""Candidate decisions, stationary waits and sole-owner STOP/restart boundaries."""
import base64
import json
import math
import unittest
from unittest.mock import patch

import numpy as np
from std_msgs.msg import String

from test_ppo_planner import box
from test_occupancy import snapshot
from planning_fixtures import InlinePlanningWorker, DeferredPlanningWorker
from drone_sorting.mapping.occupancy import OccupancyMap
from drone_sorting.mapping.ppo_move_wait import MoveWaitPlanner
from drone_sorting.control.motion_controller import MotionController
SETTINGS = dict(model='unused', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30., speed=.4)


def shared_snapshot(sequence=1, stamp=100.):
    shape = (48, 48, 24)
    return snapshot(sequence, stamp=stamp, version=2, shape=list(shape),
        states=base64.b64encode(np.ones(shape, np.uint8).tobytes()).decode(),
        velocity_indices=base64.b64encode(np.zeros(shape, dtype='<u2').tobytes()).decode(),
        velocities=[dict(x=0., y=0., z=0., valid=True), dict(x=0., y=0., z=0., valid=False)])


class ScriptedPolicy:
    cnn, side = True, 48

    def __init__(self, move=0, turn=0.):
        self.move, self.turn = move, turn
        self.inputs = []

    def __call__(self, observations):
        self.inputs.append(observations)
        return np.array([[self.turn]], np.float32), np.array([[self.move]], np.int32)


class CandidatePlannerTests(unittest.TestCase):
    def setUp(self):
        self.local = OccupancyMap()
        self.local.ingest(shared_snapshot(), 100.)
        self.policy = ScriptedPolicy()
        self.planner = MoveWaitPlanner(self.local, box(), SETTINGS, self.policy)
        self.start, self.goal = (4., 4., 3.), (9., 4., 3.)

    def plan(self, now, start=None, goal=None):
        return self.planner.plan(start or self.start, goal or self.goal, now, self.local.current)

    def test_v2_requires_matching_network_and_uses_measured_pose(self):
        settings = dict(SETTINGS, contract='shared_move_wait_v2')
        with self.assertRaisesRegex(ValueError, '32-vector'):
            MoveWaitPlanner(self.local, box(), settings, self.policy)
        self.policy.vector_size = 32
        self.planner = MoveWaitPlanner(self.local, box(), settings, self.policy)
        self.plan(0.)
        self.assertEqual(self.policy.inputs[-1][0].shape, (1, 32))
        np.testing.assert_array_equal(self.policy.inputs[-1][0][0, 28:], np.zeros(4))
        self.planner.plan((4.2, 4., 3.), self.goal, 1., self.local.current, physical=self.start)
        self.assertEqual(self.policy.inputs[-1][0][0, 31], 0.)
        history = self.planner.recovery
        self.planner.pause()
        self.assertIs(self.planner.recovery, history)
        self.plan(2.)
        self.assertAlmostEqual(float(self.policy.inputs[-1][0][0, 28]), 2 / 30, places=6)
        self.plan(3., goal=(10., 4., 3.))
        self.assertIsNot(self.planner.recovery, history)
        self.assertEqual(len(self.planner.recovery.samples), 1)

    def test_v2_worker_generation_keeps_recovery_on_same_trip_only(self):
        from dataclasses import replace
        from drone_sorting.control.planning_worker import PlanningEngine, PlanningRequest
        self.policy.vector_size = 32
        engine = PlanningEngine('ppo', dict(SETTINGS, contract='shared_move_wait_v2'), .6, 4000)
        identity = ((self.local.session, self.local.reset_sequence), (self.local.loaded, self.local.boxes), self.goal)
        request = PlanningRequest(1, identity, self.start, self.goal, self.goal, self.start,
                                  1., 100., 1., self.local, box(), 0, False)
        with patch('drone_sorting.mapping.ppo_move_wait.PilotPolicy', return_value=self.policy):
            engine(request)
            history = engine.planner.recovery
            engine(replace(request, reactive_generation=1, plan_time=2., paused=True))
            self.assertIs(engine.planner.recovery, history)
            self.assertEqual(len(history.samples), 2)
            engine(replace(request, reactive_generation=2, plan_time=3., goal=(10., 4., 3.)))
            self.assertIsNot(engine.planner.recovery, history)
            self.assertEqual(len(engine.planner.recovery.samples), 1)

    def test_repeated_waits_keep_deciding_past_old_stall_limit(self):
        for now in np.arange(0., 40., .1):
            self.assertEqual(self.plan(float(now)).reason, 'ppo_wait')
        self.assertEqual(self.planner.decisions, 400)
        self.assertEqual(self.plan(39.95).reason, 'ppo_wait')
        self.assertEqual(self.planner.decisions, 400)
        self.policy.move = 1
        self.assertEqual(self.plan(40.).state, 'READY')
        for now in np.arange(40.1, 69.95, .1):
            self.assertEqual(self.plan(float(now)).state, 'READY')
        self.assertEqual(self.plan(70.2).reason, 'ppo_no_progress')

    def test_move_stall_still_fails_after_thirty_active_seconds(self):
        self.policy.move = 1
        for now in np.arange(0., 30.1, .1):
            self.assertEqual(self.plan(float(now)).state, 'READY')
        self.assertEqual(self.plan(30.2).reason, 'ppo_no_progress')

    def test_signed_world_vector_and_measured_velocity(self):
        self.policy.turn = 1.
        self.plan(1.)
        first = self.policy.inputs[-1][0][0]
        self.assertEqual(first.shape, (28,))
        np.testing.assert_allclose(first[:10], (0, 1, .25, 1, 0, (.4-.3)/1.7, 0, 0, 0, 0), atol=1e-6)
        self.assertAlmostEqual(self.planner.heading, -math.pi / 15)
        self.plan(1.1, start=(4.02, 3.98, 3.))
        vector, channels = self.policy.inputs[-1]
        np.testing.assert_allclose(vector[0, 6:8], (.1, -.1), atol=1e-6)
        self.assertEqual(channels.shape, (1, 5, 48, 48))
        self.assertTrue(self.planner.intentional_wait)

    def test_wait_is_respected_inside_final_approach_and_after_pause(self):
        close = (4.5, 4., 3.)
        self.assertEqual(self.plan(1., goal=close).reason, 'ppo_wait')
        self.policy.move = 1
        self.assertEqual(self.plan(1.1, goal=close).reason, 'ppo_final_approach')
        self.planner.pause()
        self.policy.move = 0
        self.assertEqual(self.plan(1.11, goal=close).state, 'READY')
        self.assertEqual(self.plan(1.2, goal=close).reason, 'ppo_wait')

    def test_candidate_rejects_incompatible_timing_speed_and_encoder(self):
        for fields in (dict(decision_s=.2), dict(speed=.1)):
            with self.subTest(fields=fields), self.assertRaisesRegex(ValueError, '10 Hz'):
                MoveWaitPlanner(self.local, box(), {**SETTINGS, **fields}, self.policy)
        self.policy.side = 64
        with self.assertRaisesRegex(ValueError, '5x48x48'):
            MoveWaitPlanner(self.local, box(), SETTINGS, self.policy)

    def test_blocked_final_connector_is_not_authorized_by_the_planner(self):
        data = shared_snapshot(2)
        states = np.ones((48, 48, 24), np.uint8)
        states[19, :, :] = 2  # Starts at X=4.75, outside the root's .35 m envelope.
        data['states'] = base64.b64encode(states.tobytes()).decode()
        self.local.ingest(data, 100.)
        self.policy.move = 1
        result = self.plan(1., goal=(4.9, 4., 3.))
        self.assertEqual(result.reason, 'ppo_step')
        self.assertNotEqual(result.path[-1], (4.9, 4., 3.))

    def test_missing_velocity_wrong_grid_and_backwards_clock_hold(self):
        self.plan(1.)
        self.assertEqual(self.plan(.9).reason, 'invalid_simulation_time')
        legacy = OccupancyMap()
        legacy.ingest(snapshot(), 100.)
        self.planner.map = legacy
        self.assertEqual(self.plan(1.2).reason, 'candidate_sensing_unavailable')

    def test_visual_payload_exposes_move_wait_softmax_and_pre_turn_heading(self):
        class DistPilot(ScriptedPolicy):
            def __init__(self):
                super().__init__(move=0, turn=-.5)
                self.probs = (.75, .25)
                self.mu = -1.5
                self.log_sigma = math.log(.6)

            def predict_distribution(self, observations):
                turn, move = self(observations)
                return (turn, move, np.array([[self.mu]], np.float32),
                        np.array([[self.log_sigma]], np.float32),
                        np.array([list(self.probs)], np.float32))

        policy = DistPilot()
        planner = MoveWaitPlanner(self.local, box(), {**SETTINGS, 'visual': True}, policy)
        result = planner.plan(self.start, self.goal, 1., self.local.current)
        self.assertEqual(result.reason, 'ppo_wait')
        self.assertIsNotNone(planner.last_visual)
        self.assertAlmostEqual(planner.last_visual['heading_rad'], 0.)
        self.assertAlmostEqual(planner.last_visual['chosen_turn_deg'], -6.)
        self.assertAlmostEqual(planner.last_visual['wait_prob'], .75, places=6)
        self.assertAlmostEqual(planner.last_visual['move_prob'], .25, places=6)
        self.assertAlmostEqual(sum(planner.last_visual['slice_probs']), 1., places=12)
        self.assertIsNone(self.planner.last_visual)


class CandidateControllerTests(unittest.TestCase):
    def setUp(self):
        self.policy = ScriptedPolicy(1)
        params = {'~destination': [9., 4., 3.], '~algorithm': 'ppo', '~motion_profile': 'constant',
                  '~ppo_contract': 'shared_move_wait_v1', '~ppo': {k: v for k, v in SETTINGS.items() if k != 'speed'}}
        for replacement in (
            patch('drone_sorting.control.motion_controller.PlanningWorker', InlinePlanningWorker),
            patch('drone_sorting.mapping.ppo_move_wait.PilotPolicy', return_value=self.policy),
            patch('rospy.get_param', side_effect=lambda key, default=None: params.get(key, default)),
            patch('rospy.Publisher'), patch('rospy.Subscriber'), patch('rospy.loginfo'),
            patch('rospy.get_time', return_value=100.)):
            replacement.start()
            self.addCleanup(replacement.stop)
        self.node = MotionController()
        self.addCleanup(self.node.close)
        self.node.receive_grid(String(json.dumps(shared_snapshot())))
        self.node.receive_course(String(json.dumps(dict(reset_sequence=0, package_attached=True,
            collision_observed=False, unity_session_id='test'))))
        self.assertEqual(self.node.update(100.), 'awaiting_confirmed_stop')
        self.feedback(1., stopped=True, position=(4., 4., 3.))
        self.assertEqual(self.node.update(100.), 'awaiting_confirmed_stop')
        self.assertEqual(self.node.update(100.), 'MOVING')

    def feedback(self, simulation_time, stopped=False, position=(4., 4., 3.)):
        sequence = self.node.execution.pending_stop_command_number if stopped else self.node.execution.stream.sequence
        self.node.receive_feedback(String(json.dumps(dict(session='test', reset_sequence=0,
            sequence=sequence, stamp_ms=100000, stopped=stopped, constant_chain_v1=True,
            simulation_time=simulation_time, queued_segments=0 if stopped else 2,
            position=dict(zip('xyz', position))))))

    def test_wait_stops_queue_once_and_restart_uses_acknowledged_pose(self):
        self.policy.move = 0
        self.feedback(1.1, position=(4.01, 4., 3.))
        self.assertEqual(self.node.update(100.), 'ppo_wait')
        packet = json.loads(self.node.publisher.publish.call_args.args[0].data)
        self.assertTrue(packet['stop'])
        stop = packet['sequence']
        self.feedback(1.12, stopped=True, position=(4.015, 4., 3.))
        self.assertEqual(self.node.update(100.), 'awaiting_confirmed_stop')
        self.node.publisher.reset_mock()
        self.assertEqual(self.node.update(100.), 'ppo_wait')
        self.node.publisher.publish.assert_not_called()
        self.assertEqual(self.node.planner.decisions, 2)
        self.node.execution.status['simulation_time'] = 1.2
        self.assertEqual(self.node.update(100.), 'ppo_wait')
        self.assertEqual(self.node.planner.decisions, 3)
        self.assertEqual(self.node.execution.stream.sequence, stop)
        self.policy.move = 1
        self.node.execution.status['simulation_time'] = 1.3
        self.assertEqual(self.node.update(100.), 'MOVING')
        first = json.loads(self.node.publisher.publish.call_args_list[0].args[0].data)
        self.assertEqual(first['start'], dict(x=4.015, y=4., z=3.))
        self.assertFalse(first['stop'])

    def test_async_wait_completion_is_consumed_without_canceling_planner_state(self):
        worker = DeferredPlanningWorker(self.node.planning_worker.compute, self.node.wake)
        self.node.planning_worker = worker
        self.policy.move = 0
        self.feedback(1.1)
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        generation = self.node.reactive_generation
        worker.complete()
        self.assertEqual(self.node.update(100.), 'ppo_wait')
        self.assertIsNone(self.node.plan_request)
        self.assertEqual(self.node.reactive_generation, generation)
        self.assertEqual(self.node.planner.decisions, 2)
        self.feedback(1.12, stopped=True)
        self.node.update(100.)
        self.node.execution.status['simulation_time'] = 1.2
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        worker.complete()
        self.assertEqual(self.node.update(100.), 'ppo_wait')
        self.assertEqual(self.node.planner.decisions, 3)
        self.assertEqual(self.node.reactive_generation, generation)

    def test_stale_sensing_contact_and_mission_timeout_override_wait(self):
        self.policy.move = 0
        self.feedback(1.1)
        self.node.update(100.)
        self.node.map.current = None
        self.assertEqual(self.node.update(100.), 'occupancy_unavailable')
        self.node.receive_grid(String(json.dumps(shared_snapshot(2))))
        self.feedback(1.2, stopped=True)
        self.node.update(100.)
        self.node.course[0]['collision_observed'] = True
        self.assertEqual(self.node.update(100.), 'course_invalid_or_contact')
        self.node.course[0]['collision_observed'] = False
        self.node.started -= 601
        self.assertEqual(self.node.update(100.), 'timeout')

    def test_cancelled_wait_proposal_cannot_overwrite_restart(self):
        worker = DeferredPlanningWorker(self.node.planning_worker.compute, self.node.wake)
        self.node.planning_worker = worker
        self.policy.move = 0
        self.feedback(1.1)
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        old = worker.complete()
        self.node.hold(100., 'mission_hold')
        self.feedback(1.12, stopped=True, position=(4.01, 4., 3.))
        self.node.update(100.)
        self.policy.move = 1
        self.node.execution.status['simulation_time'] = 1.2
        self.node.update(100.)
        worker.completed.append(old)
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        worker.complete()
        self.assertEqual(self.node.update(100.), 'MOVING')

    def test_ppo_visual_publishes_move_and_wait_softmax_probs(self):
        from drone_sorting.interfaces import ros_topics

        class DistScriptedPolicy(ScriptedPolicy):
            def predict_distribution(self, observations):
                turn, move = self(observations)
                probs = [[.8, .2]] if self.move == 0 else [[.15, .85]]
                return turn, move, np.array([[self.turn * 3.]], np.float32), np.array([[-.3]], np.float32), np.array(probs, np.float32)

        publishers = {}

        def make_pub(topic, *args, **kwargs):
            pub = unittest.mock.MagicMock()
            publishers[topic] = pub
            return pub

        policy = DistScriptedPolicy(move=1, turn=.25)
        params = {'~destination': [9., 4., 3.], '~algorithm': 'ppo', '~motion_profile': 'constant',
                  '~ppo_visual': True, '~ppo_contract': 'shared_move_wait_v1',
                  '~ppo': {k: v for k, v in SETTINGS.items() if k != 'speed'}}
        with patch('drone_sorting.control.motion_controller.PlanningWorker', InlinePlanningWorker), \
             patch('drone_sorting.mapping.ppo_move_wait.PilotPolicy', return_value=policy), \
             patch('rospy.get_param', side_effect=lambda key, default=None: params.get(key, default)), \
             patch('rospy.Publisher', side_effect=make_pub), patch('rospy.Subscriber'), \
             patch('rospy.loginfo'), patch('rospy.get_time', return_value=100.):
            node = MotionController()
            try:
                node.receive_grid(String(json.dumps(shared_snapshot())))
                node.receive_course(String(json.dumps(dict(
                    reset_sequence=0, package_attached=True, collision_observed=False, unity_session_id='test'))))
                node.update(100.)
                stop = node.execution.pending_stop_command_number
                node.receive_feedback(String(json.dumps(dict(
                    session='test', reset_sequence=0, sequence=stop, stamp_ms=100000, stopped=True,
                    constant_chain_v1=True, simulation_time=1., queued_segments=0, position=dict(x=4., y=4., z=3.)))))
                node.update(100.)
                self.assertEqual(node.update(100.), 'MOVING')
                policy.move = 0
                node.receive_feedback(String(json.dumps(dict(
                    session='test', reset_sequence=0, sequence=node.execution.stream.sequence, stamp_ms=100000,
                    stopped=False, constant_chain_v1=True, simulation_time=1.1, queued_segments=2,
                    position=dict(x=4.01, y=4., z=3.)))))
                self.assertEqual(node.update(100.), 'ppo_wait')
                msgs = [json.loads(c.args[0].data) for c in publishers[ros_topics.PPO_VISUAL].publish.call_args_list]
                move_msg = next(m for m in msgs if m['active'] and m['move_prob'] > .5)
                wait_msg = next(m for m in msgs if m['active'] and m['wait_prob'] > .5)
                self.assertEqual(move_msg['reason'], 'MOVING')
                self.assertEqual(wait_msg['reason'], 'ppo_wait')
                self.assertAlmostEqual(move_msg['move_prob'], .85, places=6)
                self.assertAlmostEqual(wait_msg['wait_prob'], .8, places=6)
                self.assertAlmostEqual(sum(wait_msg['slice_probs']), 1., places=12)
                node.map.current = None
                node.update(100.)
                last_msg = json.loads(publishers[ros_topics.PPO_VISUAL].publish.call_args_list[-1].args[0].data)
                self.assertFalse(last_msg['active'])
                self.assertEqual(last_msg['reason'], 'occupancy_unavailable')
                # Same-distribution Wait/Move transitions still publish immediately via reason key.
                node._last_ppo_visual_stamp = 100.
                node.terminal = None
                node.route = ((4., 4., 3.), (5., 4., 3.))
                node.ppo_visual_state = dict(heading_rad=0., chosen_turn_deg=3.,
                                             slice_probs=[.1, .2, .4, .2, .1],
                                             move_prob=.5, wait_prob=.5)
                node._publish_ppo_visual(100.01, 'MOVING')
                node._publish_ppo_visual(100.02, 'ppo_wait')
                node._publish_ppo_visual(100.03, 'MOVING')
                tail = [json.loads(c.args[0].data)
                        for c in publishers[ros_topics.PPO_VISUAL].publish.call_args_list[-3:]]
                self.assertEqual([m['reason'] for m in tail], ['MOVING', 'ppo_wait', 'MOVING'])
                self.assertTrue(all(m['active'] for m in tail))
            finally:
                node.close()


if __name__ == '__main__':
    unittest.main()
