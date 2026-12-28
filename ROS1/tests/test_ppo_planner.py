"""PPO steering: grid sensors, frame signs, planner pieces and the steering protocol."""
import base64
import json
import math
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np

try:
    import rospy  # noqa: F401
    from std_msgs.msg import String
except ImportError:  # Allow the pure-Python checks to run off ROS (e.g. on Windows).
    rospy = types.ModuleType('rospy')
    for name in ('get_param', 'Publisher', 'Subscriber', 'get_time', 'loginfo', 'is_shutdown', 'Rate'):
        setattr(rospy, name, lambda *a, **k: None)
    sys.modules['rospy'] = rospy
    std_msgs = types.ModuleType('std_msgs')
    msg = types.ModuleType('std_msgs.msg')

    class String:
        def __init__(self, data=''):
            self.data = data

    msg.String = String
    msg.Bool = String
    std_msgs.msg = msg
    sys.modules['std_msgs'] = std_msgs
    sys.modules['std_msgs.msg'] = msg

from drone_sorting.control.approved_trajectory import InsufficientTrajectoryTime
from drone_sorting.control.path_approval import PathApproval  # noqa: E402
from drone_sorting.control.trajectory_execution import TrajectoryExecution  # noqa: E402
from drone_sorting.mapping.local_planner import VehicleEnvelope  # noqa: E402
from drone_sorting.mapping.occupancy import OccupancyMap  # noqa: E402
from drone_sorting.mapping import ppo_planner, ppo_policy, ppo_traffic  # noqa: E402
from drone_sorting.mapping.clearance import ObservedClearance  # noqa: E402
from drone_sorting.mapping.ppo_policy import free_travel, observation  # noqa: E402

SETTINGS = dict(model='unused', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30., speed=1.6)


def grid(occupied=(), origin=(0, 0, 0)):
    """A fresh 32x32x24 snapshot (cells of .25 m) with the given cells occupied."""
    raw = np.ones((32, 32, 24), dtype=np.uint8)
    for cell in occupied:
        raw[tuple(c - o for c, o in zip(cell, origin))] = 2
    data = dict(frame='warehouse', resolution=0.25, shape=[32, 32, 24], origin=list(origin),
                session='test', reset_sequence=0, sequence=1, stamp=100.0, loaded=True,
                geometry=[dict(bounds=[-0.2, -0.2, -0.2, 0.2, 0.2, 0.2])],
                states=base64.b64encode(raw.tobytes()).decode())
    local = OccupancyMap()
    local.ingest(data, 100.0)
    return local


def box(**changes):
    return VehicleEnvelope(**dict(dict(half_x=.35, half_y=.35, below=.35, above=.35), **changes))


def clearance_for(local, envelope):
    view = types.SimpleNamespace(settings=local.settings, bounds=local.current.bounds)
    return ObservedClearance(view, envelope, local.current)


class TravelSensorTests(unittest.TestCase):

    def test_matches_the_controllers_own_volume_check(self):
        rng = np.random.default_rng(3)
        cells = [tuple(int(v) for v in rng.integers((0, 0, 0), (32, 32, 24))) for _ in range(60)]
        clearance = clearance_for(grid(cells), box(half_x=1.55, half_y=1.4))
        points = rng.uniform((-.5, -.5, -.5), (8.5, 8.5, 6.5), (3000, 3))
        # Include positions with a face exactly on a cell edge.
        points = np.vstack((points, np.round(points * 4) / 4, np.round(points * 4) / 4 + (.05, .15, .1)))
        expected = [clearance.volume_free(tuple(p)) for p in points.tolist()]
        self.assertGreater(sum(expected), 100)
        self.assertEqual(ppo_policy.volumes_free(clearance, points).tolist(), expected)

    def test_front_wall_and_clockwise_order(self):
        # Wall cells start at x = 6.0; the .35 m box may travel from x = 4.5 to 5.65.
        clearance = clearance_for(grid([(24, y, z) for y in range(32) for z in range(24)]), box())
        travel = free_travel(clearance, (4.5, 4., 3.), 0.)
        self.assertEqual(travel[0], 1.125)
        self.assertEqual(travel[4], 2.)   # right, -Y
        self.assertEqual(travel[12], 2.)  # left, +Y
        travel = free_travel(clearance, (4.5, 4., 3.), math.pi / 2)  # facing +Y: wall on the right
        self.assertEqual((travel[0], travel[4], travel[12]), (2., 1.125, 2.))

    def test_trained_box_reads_full_range_in_the_open(self):
        # The longest reading must stay inside the snapshot window for any cell offset.
        envelope = VehicleEnvelope(**ppo_planner.VALIDATED_ENVELOPE)
        for offset in (0., .12, .249):
            position = (4. + offset, 4. + offset, 3. + offset)
            travel = free_travel(clearance_for(grid(), envelope), position, .3)
            np.testing.assert_allclose(travel, 2.)

    def test_bearing_sign_follows_unity_clockwise_convention(self):
        # Goal to the ROS left (counter-clockwise) is a negative Unity bearing.
        values = observation(np.full(16, 2.), math.radians(30), 5., 1.3, 0.)
        self.assertEqual(len(values), 21)
        np.testing.assert_allclose(values[:16], 1.)
        self.assertLess(values[16], 0.)
        self.assertGreater(values[17], 0.)
        self.assertAlmostEqual(float(values[19]), .5, places=5)


class TrailMemoryTests(unittest.TestCase):

    def test_remembers_the_way_back_and_lost_progress(self):
        memory, goal = ppo_planner.TrailMemory(), (20., 0.)
        # 10 m towards the goal, then 5 m to the ROS left (+Y).
        for p in [(.1 * i, 0.) for i in range(101)] + [(10., .1 * i) for i in range(1, 51)]:
            memory.record(p, math.dist(p, goal))
        here = (10., 5.)
        seen = memory.features(here, math.pi / 2, math.dist(here, goal))
        self.assertEqual(len(seen), 18)
        self.assertGreater(seen[8], .9)       # behind: just came from there
        self.assertEqual((seen[0], seen[4], seen[12]), (0., 0., 0.))  # ahead, right, left are new
        self.assertAlmostEqual(float(seen[16]), (math.dist(here, goal) - 10.) / 20., places=2)
        self.assertAlmostEqual(float(seen[17]), 5. / 50., places=2)
        # Facing back along -X from the corner, the first leg is ahead and the second to the right.
        seen = memory.features((10., 0.), math.pi, 10.)
        self.assertGreater(seen[0], .8)
        self.assertGreater(seen[4], .9)
        self.assertEqual(seen[12], 0.)


class OnnxPolicyTests(unittest.TestCase):

    def test_missing_onnxruntime_says_how_to_install_it(self):
        # ValueError: the controller holds and reports it instead of dying.
        with patch.dict('sys.modules', onnxruntime=None):
            with self.assertRaisesRegex(ValueError, 'pip3 install onnxruntime'):
                ppo_traffic.TrafficPpoPlanner.load_policy('model.onnx')


    def test_unreadable_model_reports_load_failure(self):
        with patch.object(ppo_policy, 'import_module') as runtime:
            runtime.return_value.InferenceSession.side_effect = RuntimeError('missing file')
            with self.assertRaisesRegex(ValueError, 'Cannot load PPO model'):
                ppo_traffic.TrafficPpoPlanner.load_policy('missing.onnx')

    def test_rejects_missing_turn_output_and_nonfinite_turn(self):
        with patch.object(ppo_policy, 'import_module') as runtime:
            session = runtime.return_value.InferenceSession.return_value
            session.get_inputs.return_value = [types.SimpleNamespace(name='obs_0', shape=[1, ppo_traffic.INPUTS])]
            session.get_outputs.return_value = []
            with self.assertRaisesRegex(ValueError, 'deterministic continuous'):
                ppo_traffic.TrafficPpoPlanner.load_policy('model.onnx')
            session.get_outputs.return_value = [
                types.SimpleNamespace(name='deterministic_continuous_actions', shape=[1, 1])]
            session.run.return_value = [np.array([[np.nan]])]
            policy = ppo_traffic.TrafficPpoPlanner.load_policy('model.onnx')
            with self.assertRaisesRegex(ValueError, 'Invalid PPO turn'):
                policy(np.zeros(ppo_traffic.INPUTS))

    def test_rejects_invalid_output_shapes_and_infinite_actions(self):
        with patch.object(ppo_policy, 'import_module') as runtime:
            session = runtime.return_value.InferenceSession.return_value
            session.get_inputs.return_value = [types.SimpleNamespace(name='obs_0', shape=[1, ppo_traffic.INPUTS])]
            session.get_outputs.return_value = [
                types.SimpleNamespace(name='deterministic_continuous_actions', shape=[1, 1])]
            policy = ppo_traffic.TrafficPpoPlanner.load_policy('model.onnx')
            for action in (np.array([.5]), np.array([[.5, .2]]), np.array([[np.inf]])):
                with self.subTest(action=action):
                    session.run.return_value = [action]
                    with self.assertRaisesRegex(ValueError, 'Invalid PPO turn'):
                        policy(np.zeros(ppo_traffic.INPUTS))
            session.run.side_effect = RuntimeError('runtime failure')
            with self.assertRaisesRegex(ValueError, 'PPO inference failed'):
                policy(np.zeros(ppo_traffic.INPUTS))

    def test_slice_probabilities_symmetry_skew_and_tail_folding(self):
        sym = ppo_policy.slice_probabilities(0., math.log(.8))
        self.assertEqual(len(sym), 5)
        self.assertAlmostEqual(sum(sym), 1., places=12)
        self.assertAlmostEqual(sym[0], sym[4], places=12)
        self.assertAlmostEqual(sym[1], sym[3], places=12)
        self.assertGreater(sym[2], sym[1])
        self.assertGreater(sym[1], sym[0])

        skew = ppo_policy.slice_probabilities(1.5, math.log(.7))
        self.assertAlmostEqual(sum(skew), 1., places=12)
        self.assertGreater(skew[3] + skew[4], .8)
        self.assertGreater(skew[4], skew[0])

        # Saturated clipping tails beyond [-3, 3] fold into edge slices so total == 1.0.
        left_sat = ppo_policy.slice_probabilities(-5., 0.)
        right_sat = ppo_policy.slice_probabilities(5., 0.)
        self.assertAlmostEqual(sum(left_sat), 1., places=12)
        self.assertAlmostEqual(sum(right_sat), 1., places=12)
        self.assertAlmostEqual(left_sat[0], .5 * (1. + math.erf((-1.8 + 5.) / math.sqrt(2.))), places=12)
        self.assertAlmostEqual(right_sat[4], 1. - .5 * (1. + math.erf((1.8 - 5.) / math.sqrt(2.))), places=12)

        sharp = ppo_policy.slice_probabilities(.9, -60.)
        self.assertEqual(sharp, (0., 0., 0., 1., 0.))

    def test_real_traffic_model_distribution_matches_deterministic_output(self):
        from pathlib import Path
        model_path = Path(__file__).resolve().parents[1] / 'package/models/ppo_traffic.onnx'
        plain = ppo_traffic.TrafficPpoPlanner.load_policy(str(model_path))
        inspected = ppo_traffic.TrafficPpoPlanner.load_policy(str(model_path), inspect_distribution=True)
        vec = np.linspace(-.5, .5, plain.size, dtype=np.float32)
        turn = plain(vec)
        dist_turn, mu, log_sigma = inspected.predict_distribution(vec)
        self.assertAlmostEqual(turn, dist_turn, places=6)
        self.assertAlmostEqual(turn, float(np.clip(mu / 3., -1., 1.)), places=6)
        self.assertTrue(math.isfinite(log_sigma))
        probs = ppo_policy.slice_probabilities(mu, log_sigma)
        self.assertAlmostEqual(sum(probs), 1., places=12)
        with self.assertRaisesRegex(ValueError, 'not enabled'):
            plain.predict_distribution(vec)


class PlannerTests(unittest.TestCase):

    def planner(self, turn, local=None):
        local = local or grid()
        return ppo_traffic.TrafficPpoPlanner(local, VehicleEnvelope(.35, .35, .35, .35), SETTINGS,
                          policy=lambda values: turn)

    def test_positive_action_turns_right_in_ros(self):
        planner = self.planner(1.)
        result = planner.plan((2., 4., 3.), (6., 4., 3.), 100., None)
        self.assertEqual(result.state, 'READY')
        start, end = result.path
        self.assertEqual(start[2], end[2])
        self.assertLess(end[1], start[1])  # right of +X is -Y
        self.assertAlmostEqual(math.dist(start, end), .25)

    def test_decides_at_most_once_per_period(self):
        planner = self.planner(.5)
        planner.plan((2., 4., 3.), (6., 4., 3.), 100., None)
        planner.plan((2., 4., 3.), (6., 4., 3.), 100.05, None)
        self.assertEqual(planner.decisions, 1)
        planner.plan((2., 4., 3.), (6., 4., 3.), 100.1, None)
        self.assertEqual(planner.decisions, 2)

    def test_policy_review_preserves_exact_input_and_decision_context(self):
        captured = []
        planner = self.planner(.5)
        planner.policy = lambda values: captured.append(values.copy()) or .5
        start, physical, goal = (2.2, 4., 3.), (2., 4., 3.), (6., 4., 3.)
        planner.queue_seconds = .2
        planner.plan(start, goal, 100., None, physical=physical)
        review = planner.policy_review
        np.testing.assert_array_equal(review['input'], captured[0])
        self.assertEqual(len(review['input']), 61)
        self.assertEqual(review['anchor'], list(start))
        self.assertEqual(review['physical'], list(physical))
        self.assertEqual(review['goal'], list(goal))
        self.assertEqual(review['grid_sequence'], planner.map.sequence)
        self.assertEqual(review['occupancy_stamp'], planner.map.current.stamp)
        self.assertEqual(review['pre_heading_rad'], 0.)
        self.assertEqual(review['action'], .5)
        self.assertEqual(review['queue_seconds'], .2)
        planner.plan(start, goal, 100.05, None, physical=physical)
        self.assertIs(planner.policy_review, review)
        planner.plan(start, goal, 100.1, None, physical=physical)
        self.assertIsNot(planner.policy_review, review)
        self.assertEqual(review['simulation_time'], 100.)
        self.assertEqual(review['pre_heading_rad'], 0.)
        planner.reset()
        self.assertIsNone(planner.policy_review)

    def test_turn_budget_and_trail_follow_feedback_across_pauses_and_trips(self):
        planner = self.planner(1.)
        start, goal = (2., 4., 3.), (6., 4., 3.)
        planner.plan(start, goal, 1., None)
        planner.plan((2.1, 4., 3.), goal, 1., None, physical=start)
        self.assertAlmostEqual(math.degrees(planner.heading), -12.)
        planner.plan((2.2, 4., 3.), goal, 3., None, physical=(2.05, 4., 3.))
        self.assertAlmostEqual(planner.memory.flown, .05)
        self.assertAlmostEqual(math.degrees(planner.heading), -24.)
        planner.plan(start, (2., 7., 3.), 3., None)
        self.assertEqual(planner.decisions, 1)
        self.assertEqual(planner.memory.flown, 0.)
        self.assertAlmostEqual(math.degrees(planner.heading), 78.)

    def test_above_training_speed_has_identical_policy_input(self):
        def features(speed):
            return observation(np.ones(16), 0., 2., speed, 0.)
        np.testing.assert_array_equal(features(2.), features(2.5))

    def test_final_metre_is_a_straight_approach(self):
        result = self.planner(1.).plan((5.3, 4., 3.), (6., 4.5, 3.), 100., None)
        self.assertEqual(result.reason, 'ppo_final_approach')
        self.assertEqual(result.path[1], (6., 4.5, 3.))

    def test_blocked_final_approach_still_requests_a_policy_decision(self):
        planner = self.planner(1., grid([(24, 16, 12)]))
        result = planner.plan((5.3, 4., 3.), (6., 4., 3.), 100., None)
        self.assertEqual(result.reason, 'ppo_step')
        self.assertEqual(planner.decisions, 1)

    def test_reset_clears_trip_and_decision_state_but_keeps_the_policy(self):
        planner = self.planner(.5)
        planner.plan((2., 4., 3.), (6., 4., 3.), 100., None)
        policy = planner.policy
        planner.reset()
        self.assertIs(planner.policy, policy)
        self.assertEqual(planner.decisions, 0)
        self.assertIsNone(planner.last_inputs)
        self.assertIsNone(planner.last_decision)
        self.assertIsNone(planner.heading)
        self.assertEqual(planner.last_turn, 0.)
        self.assertEqual(planner.memory.points, [])
        self.assertIsNone(planner.anchor)
        self.assertIsNone(planner.last_call)

    def test_fails_after_thirty_seconds_in_one_place(self):
        planner = self.planner(0.)
        start, goal = (2., 4., 3.), (6., 4., 3.)
        states = [planner.plan(start, goal, 100. + .5 * i, None).state for i in range(63)]
        self.assertEqual(states.index('FAILED'), 61)  # 30.5 s

    def test_a_pause_elsewhere_is_not_a_stall(self):
        planner = self.planner(0.)
        start, goal = (2., 4., 3.), (6., 4., 3.)
        planner.plan(start, goal, 100., None)
        self.assertEqual(planner.plan(start, goal, 200., None).state, 'READY')

    def test_refuses_a_box_larger_than_validated(self):
        with self.assertRaises(ValueError):
            ppo_traffic.TrafficPpoPlanner(grid(), box(half_x=1.7), SETTINGS, policy=lambda values: 0.)

    def test_holds_when_start_is_not_free(self):
        local = grid([(8, 16, 12)])
        result = self.planner(0., local).plan((2.1, 4.1, 3.1), (6., 4., 3.), 100., None)
        self.assertEqual(result.state, 'HOLD')

    def test_visual_payload_uses_pre_turn_heading_and_clears_on_final_approach(self):
        class DistStub:
            def __call__(self, values):
                return .5

            def predict_distribution(self, values):
                return .5, 1.5, math.log(.6)

        planner = ppo_traffic.TrafficPpoPlanner(grid(), box(), {**SETTINGS, 'visual': True}, policy=DistStub())
        planner.plan((2., 4., 3.), (6., 4., 3.), 100., None)
        self.assertIsNotNone(planner.last_visual)
        self.assertAlmostEqual(planner.last_visual['heading_rad'], 0.)
        self.assertAlmostEqual(planner.last_visual['chosen_turn_deg'], 6.)
        self.assertAlmostEqual(math.degrees(planner.heading), -6.)
        self.assertAlmostEqual(sum(planner.last_visual['slice_probs']), 1., places=12)
        self.assertIsNone(self.planner(0.).last_visual)
        planner.plan((5.3, 4., 3.), (6., 4., 3.), 100.1, None)
        self.assertIsNone(planner.last_visual)


class SteeringProtocolTests(unittest.TestCase):

    def execution(self):
        execution = TrajectoryExecution()
        execution.reset(0)
        execution.stream.clock = lambda: 100.0
        execution.needs_confirmed_stop = False  # as after a confirmed STOP
        return execution

    def test_steering_packet_is_flagged_and_blocks_axial_join(self):
        execution = self.execution()
        approval = PathApproval(100., 100., 0)
        payload = execution.prepare_movement((1., 1., 3.), (1., 1., 3.), (1.015, 1.015, 3.), .4,
                                             100., approval, steering=True)
        self.assertTrue(json.loads(payload)['steering'])
        with self.assertRaises(ValueError):
            execution.prepare_movement((1.015, 1.015, 3.), (1.015, 1.015, 3.), (1.035, 1.015, 3.),
                                       .4, 100., approval, axial=True)

    def test_queued_turn_checks_the_corner_and_accounts_for_its_distance(self):
        execution = self.execution()
        approval = PathApproval(100., 100., 0)
        start = (4.136, 4.154, 3.)
        bend = (4.154, 4.154, 3.)
        end = (4.154, 4.136, 3.)
        execution.prepare_movement(start, start, bend, .4, 100., approval, steering=True)
        execution.prepare_movement(bend, start, end, .4, 100., approval, steering=True)
        # The first segment is in Unity's queue and the next is still in transit.
        execution.status = dict(sequence=1, queued_segments=1)
        path = execution.steering_path(start, end)
        self.assertEqual(path, [start, bend, end])
        clearance = clearance_for(grid([(18, 18, 12)]), box())
        self.assertTrue(clearance.sweep_free(start, end))
        self.assertFalse(clearance.sweep_free(start, bend))
        with self.assertRaises(InsufficientTrajectoryTime):
            execution.prepare_movement(end, start, (4.154, 4.12, 3.), .4, 100., approval, steering=True)
        execution.status = dict(sequence=2, queued_segments=1)
        self.assertEqual(execution.steering_path(bend, end), [bend, end])
        execution.request_stop(0, 100.)
        self.assertEqual(execution.steering_queue, [])

    def test_steering_must_stay_level(self):
        with self.assertRaises(ValueError):
            self.execution().prepare_movement((1., 1., 3.), (1., 1., 3.), (1.01, 1.01, 3.01), .4,
                                              100., PathApproval(100., 100., 0), steering=True)


class ControllerTests(unittest.TestCase):

    def moving_controller(self):
        from test_occupancy import snapshot
        from drone_sorting.control.motion_controller import MotionController
        params = {'~destination': [6.0, 6.0, 3.0], '~algorithm': 'ppo', '~motion_profile': 'constant',
                  '~ppo': dict(model='unused', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)}
        from planning_fixtures import InlinePlanningWorker
        patches = [patch('drone_sorting.control.motion_controller.PlanningWorker', InlinePlanningWorker), patch('rospy.get_param', side_effect=lambda name, default=None: params.get(name, default)),
                   patch('rospy.Publisher'), patch('rospy.Subscriber'), patch('rospy.loginfo'),
                   patch('rospy.get_time', return_value=100.0),
                   patch.object(ppo_traffic, 'OnnxPolicy', return_value=lambda values: 0.)]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        node = MotionController()
        node.receive_grid(String(json.dumps(snapshot())))
        node.receive_course(String(json.dumps(dict(reset_sequence=0, package_attached=True,
                                                   collision_observed=False, unity_session_id='test'))))
        self.assertEqual(node.update(100.0), 'awaiting_confirmed_stop')
        stop = node.execution.pending_stop_command_number
        node.receive_feedback(String(json.dumps(dict(
            session='test', simulation_time=1., constant_chain_v1=True, reset_sequence=0, sequence=stop, stopped=True, stamp_ms=100000,
            queued_segments=0, position=dict(x=4.0, y=4.0, z=3.0)))))
        node.update(100.0)
        node.publisher.reset_mock()
        self.assertEqual(node.update(100.0), 'MOVING')
        self.addCleanup(node.close)
        return node

    def test_refill_does_not_wait_for_search_memory(self):
        from test_occupancy import snapshot

        node = self.moving_controller()
        first = json.loads(node.publisher.publish.call_args_list[0].args[0].data)
        node.execution.receive_status(json.dumps(dict(
            node.execution.status, simulation_time=1.04, stamp_ms=100040,
            stopped=False, sequence=node.execution.stream.sequence, queued_segments=2,
            position=first['end'])), 100.04, session='test')
        node.receive_grid(String(json.dumps(snapshot(2, stamp=100.04))))
        node.publisher.reset_mock()
        # Model a 140 ms stall without sleeping or relying on host scheduling.
        with patch('rospy.get_time', return_value=100.04) as clock:
            def slow_search_memory(*args):
                clock.return_value += .14

            with patch.object(node.map, '_update_memory', side_effect=slow_search_memory):
                self.assertEqual(node.update(), 'MOVING')
        self.assertEqual(node.map.sequence, 2)
        self.assertFalse(json.loads(node.publisher.publish.call_args.args[0].data)['stop'])

    def test_ppo_controller_issues_a_level_diagonal(self):
        node = self.moving_controller()
        packet = json.loads(node.publisher.publish.call_args[0][0].data)
        self.assertTrue(packet['steering'])
        self.assertEqual(packet['start']['z'], packet['end']['z'])
        self.assertGreater(packet['end']['x'], packet['start']['x'])
        self.assertGreater(packet['end']['y'], packet['start']['y'])
        # Consuming a short route before the next decision must not reset its clock.
        node.route = ()
        # Report the first queued leg completed, keeping the chain live.
        first = json.loads(node.publisher.publish.call_args_list[0].args[0].data)
        node.execution.receive_status(json.dumps(dict(
            node.execution.status, simulation_time=1.08, stamp_ms=100115,
            stopped=False, sequence=node.execution.stream.sequence, queued_segments=2,
            position=first['end'])), 100.12, session='test')
        node.update(100.12)
        self.assertEqual(node.planner.decisions, 1)
        node.execution.status['simulation_time'] = 1.1
        node.update(100.14)
        self.assertEqual(node.planner.decisions, 2)
        node.execution.status['simulation_time'] = .5
        self.assertEqual(node.update(100.15), 'invalid_simulation_time')

    def test_ppo_visual_gating_and_trajectory_parity(self):
        from drone_sorting.interfaces import ros_topics
        from test_occupancy import snapshot
        from drone_sorting.control.motion_controller import MotionController
        from planning_fixtures import InlinePlanningWorker

        class StubPolicy:
            def __call__(self, values):
                return .25

            def predict_distribution(self, values):
                return .25, .75, -.5

        def run_sequence(ppo_visual, algorithm='ppo'):
            publishers = {}

            def make_pub(topic, *args, **kwargs):
                pub = unittest.mock.MagicMock()
                publishers[topic] = pub
                return pub

            params = {
                '~destination': [6.0, 6.0, 3.05],
                '~algorithm': algorithm,
                '~motion_profile': 'constant',
                '~ppo_visual': ppo_visual,
                '~ppo': dict(model='unused', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.),
            }
            with patch('drone_sorting.control.motion_controller.PlanningWorker', InlinePlanningWorker), \
                 patch('rospy.get_param', side_effect=lambda name, default=None: params.get(name, default)), \
                 patch('rospy.Publisher', side_effect=make_pub), \
                 patch('rospy.Subscriber'), patch('rospy.loginfo'), \
                 patch('rospy.get_time', return_value=100.0), \
                 patch.object(ppo_traffic, 'OnnxPolicy', return_value=StubPolicy()):
                node = MotionController()
                try:
                    node.execution.stream.clock = lambda: 100.0
                    node.receive_grid(String(json.dumps(snapshot())))
                    node.receive_course(String(json.dumps(dict(
                        reset_sequence=0, package_attached=True, collision_observed=False, unity_session_id='test'))))
                    self.assertEqual(node.update(100.0), 'awaiting_confirmed_stop')
                    stop = node.execution.pending_stop_command_number
                    node.receive_feedback(String(json.dumps(dict(
                        session='test', simulation_time=1., constant_chain_v1=True, reset_sequence=0,
                        sequence=stop, stopped=True, stamp_ms=100000, queued_segments=0,
                        position=dict(x=4.0, y=4.0, z=3.0)))))
                    self.assertEqual(node.update(100.0), 'awaiting_confirmed_stop')
                    # Vertical climb from z=3.0 to z=3.05 before level PPO motion.
                    self.assertEqual(node.update(100.0), 'MOVING')
                    climb_seq = node.execution.stream.sequence
                    node.receive_feedback(String(json.dumps(dict(
                        session='test', simulation_time=1.2, constant_chain_v1=True, reset_sequence=0,
                        sequence=climb_seq, stopped=True, stamp_ms=100000, queued_segments=0,
                        position=dict(x=4.0, y=4.0, z=3.05)))))
                    self.assertEqual(node.update(100.0), 'awaiting_confirmed_stop')
                    stop2 = node.execution.pending_stop_command_number
                    node.receive_feedback(String(json.dumps(dict(
                        session='test', simulation_time=1.25, constant_chain_v1=True, reset_sequence=0,
                        sequence=stop2, stopped=True, stamp_ms=100000, queued_segments=0,
                        position=dict(x=4.0, y=4.0, z=3.05)))))
                    self.assertEqual(node.update(100.0), 'awaiting_confirmed_stop')
                    self.assertEqual(node.update(100.0), 'MOVING')  # First horizontal PPO move
                    # Trigger hold via stale occupancy, then reset sequence.
                    node.map.current = None
                    self.assertEqual(node.update(100.0), 'occupancy_unavailable')
                    node.receive_grid(String(json.dumps(snapshot(sequence=2, reset_sequence=1))))
                    node.update(100.0)
                finally:
                    node.close()
                traj = [json.loads(c.args[0].data) for c in publishers[ros_topics.APPROVED_TRAJECTORY].publish.call_args_list]
                vis = ([json.loads(c.args[0].data) for c in publishers[ros_topics.PPO_VISUAL].publish.call_args_list]
                       if ros_topics.PPO_VISUAL in publishers else None)
                return publishers, traj, vis

        pubs_off, traj_off, vis_off = run_sequence(False)
        self.assertNotIn(ros_topics.PPO_VISUAL, pubs_off)
        self.assertIsNone(vis_off)

        pubs_astar, _, vis_astar = run_sequence(True, algorithm='astar')
        self.assertNotIn(ros_topics.PPO_VISUAL, pubs_astar)
        self.assertIsNone(vis_astar)

        pubs_on, traj_on, vis_on = run_sequence(True)
        self.assertIn(ros_topics.PPO_VISUAL, pubs_on)
        self.assertEqual(traj_on, traj_off)
        self.assertIsNotNone(vis_on)
        # First messages during stop/vertical climb are inactive; horizontal PPO step is active.
        self.assertFalse(vis_on[0]['active'])
        self.assertEqual(vis_on[0]['reason'], 'awaiting_confirmed_stop')
        active_msgs = [m for m in vis_on if m['active']]
        self.assertGreaterEqual(len(active_msgs), 1)
        self.assertEqual(active_msgs[0]['reason'], 'MOVING')
        self.assertAlmostEqual(sum(active_msgs[0]['slice_probs']), 1., places=12)
        self.assertAlmostEqual(active_msgs[0]['chosen_turn_deg'], 3., places=6)
        # Trailing hold and reset deactivate the fan.
        self.assertFalse(vis_on[-1]['active'])
        self.assertEqual(vis_on[-1]['reset_sequence'], 1)
        self.assertEqual(vis_on[-1]['reason'], 'shutdown')


if __name__ == '__main__':
    unittest.main()
