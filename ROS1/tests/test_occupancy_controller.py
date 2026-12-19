"""Transport-boundary checks for the sole occupancy movement owner."""
import json
import unittest
from unittest.mock import Mock, patch
from std_msgs.msg import String
from test_occupancy import snapshot
from drone_sorting.control.motion_controller import MotionController
from drone_sorting.control.diagnostics import Diagnostics
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.interfaces.movement_request import MovementRequest

class OccupancyControllerTests(unittest.TestCase):
    algorithm = 'astar'

    def setUp(self):
        self.patches = [patch('rospy.get_param', side_effect=lambda name, default: [4.0, 5.0, 3.0] if name == '~destination' else self.algorithm if name == '~algorithm' else default), patch('rospy.Publisher'), patch('rospy.Subscriber'), patch('rospy.get_time', return_value=100.0)]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)
        self.node = MotionController()
        self.node.receive_grid(String(json.dumps(snapshot())))
        self.node.receive_course(String(json.dumps(dict(reset_sequence=0, package_attached=True, collision_observed=False, unity_session_id='test'))))
        self.assertEqual(self.node.update(100.0), 'awaiting_confirmed_stop')
        stop = self.node.execution.pending_stop_command_number
        self.node.receive_feedback(String(json.dumps(dict(session='test', constant_chain_v1=True, reset_sequence=0, sequence=stop, stopped=True, stamp_ms=100000, queued_segments=0, position=dict(x=4.0, y=4.0, z=3.0)))))
        self.node.update(100.0)
        self.node.publisher.reset_mock()

    def test_axis_aligned_goal_keeps_straight_heading_and_pins_session(self):
        self.assertEqual(self.node.update(100.0), 'MOVING')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertEqual(packet['session'], 'test')
        self.assertEqual(packet['start']['x'], packet['end']['x'])
        self.assertEqual(packet['start']['z'], packet['end']['z'])
        self.assertGreater(packet['end']['y'], packet['start']['y'])
        self.assertLessEqual(packet['expires_ms'] - packet['issued_ms'], 200)

    def test_diagnostics_report_a_rejected_sweep_without_authorizing_motion(self):
        self.node.publisher.reset_mock()
        with patch.object(self.node, 'sweep_clear', return_value=False):
            reason = self.node.update(100.)
        self.assertEqual(reason, 'fresh_stopping_sweep_blocked')
        issued = self.node.publisher.publish.call_args_list.copy()
        for call in issued:
            self.assertTrue(json.loads(call.args[0].data)['stop'])
        with patch('rospy.Publisher') as publisher:
            feed = Diagnostics()
            feed.publish(self.node, 100., reason)
            feed.publish(self.node, 100.1, 'MOVING')
            publisher.return_value.publish.assert_called_once()
            payload = json.loads(publisher.return_value.publish.call_args.args[0].data)
        self.assertEqual(payload['reason'], reason)
        self.assertEqual(payload['session'], 'test')
        self.assertEqual(payload['proposed'], [])
        self.assertEqual(len(payload['current']['cells']), 32)
        self.assertEqual(issued, self.node.publisher.publish.call_args_list)

    def test_grid_route_stats_match_the_issued_diagonal(self):
        if self.algorithm == 'heuristic':
            self.assertEqual(self.node.update(100.), 'MOVING')
            self.assertIsNone(self.node.planner_stats)
            return
        self.node.goal = (4.5, 5., 3.)
        self.assertEqual(self.node.update(100.), 'MOVING')
        stats = self.node.planner_stats
        self.assertEqual(stats['call'], 1)
        self.assertGreater(len(stats['raw_path']), 2)
        self.assertEqual(stats['smoothed_path'], ((4., 4., 3.), self.node.goal))
        self.assertLessEqual(stats['smoothing_seconds'], self.node.planning_seconds)
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertGreater(packet['end']['x'], packet['start']['x'])
        self.assertGreater(packet['end']['y'], packet['start']['y'])

    def test_planning_totals_count_calls_including_hold_but_not_route_reuse(self):
        self.assertEqual(self.node.planning_calls, 0)
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.planner = Mock()
        self.node.planner.plan.return_value = PlanResult(
            'READY', 'test_route', ((4., 4., 3.), (4., 5., 3.)))
        with patch('drone_sorting.control.motion_controller.time.perf_counter', side_effect=[10., 10.02]):
            self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertEqual(self.node.planning_calls, 1)
        self.assertAlmostEqual(self.node.planning_total_seconds, .02)
        self.assertEqual(self.node.planning_results, dict(READY=1, HOLD=0, FAILED=0))
        self.node.update(100.)
        self.assertEqual(self.node.planning_calls, 1)
        self.node.route = ()
        with patch.object(self.node.planner, 'plan', return_value=PlanResult('HOLD', 'test_blocked')), patch(
                'drone_sorting.control.motion_controller.time.perf_counter', side_effect=[20., 20.03]):
            self.assertEqual(self.node.update(100.), 'test_blocked')
        self.assertEqual(self.node.planning_calls, 2)
        self.assertAlmostEqual(self.node.planning_total_seconds, .05)
        self.assertAlmostEqual(self.node.planning_maximum_seconds, .03)
        self.assertEqual(self.node.planning_results, dict(READY=1, HOLD=1, FAILED=0))

    def test_planner_refusing_the_geometry_keeps_reporting_why(self):
        self.node.geometry = self.node.planner = None
        with patch('drone_sorting.control.motion_controller.VehicleEnvelope',
                   side_effect=ValueError('box too large')):
            for _ in range(3):  # not hidden behind geometry_unavailable after the first try
                self.assertEqual(self.node.update(100.), 'invalid_input: box too large')

    def test_incompatible_executor_cannot_start(self):
        del self.node.execution.status['constant_chain_v1']
        self.assertEqual(self.node.update(100.), 'constant_chain_unavailable')
        self.node.publisher.publish.assert_not_called()

    def test_full_speed_refill_includes_diagonal_and_reversal_without_shortcut(self):
        self.node.speed = 2.
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.45, .45, .45, .45)
        self.node.planner = Mock()
        self.node.route = (self.node.command, (4.048, 4.064, 3.), (4., 4., 3.), self.node.goal)
        self.assertEqual(self.node.update(100.), 'MOVING')
        packets = [json.loads(call.args[0].data) for call in self.node.publisher.publish.call_args_list]
        self.assertEqual(len(packets), 3)
        self.assertEqual([p['restart'] for p in packets], [True, False, False])
        self.assertEqual(packets[0]['end'], packets[1]['start'])
        self.assertEqual(packets[1]['end'], packets[0]['start'])
        self.assertAlmostEqual(packets[2]['end']['y'], 4.08)
        for packet in packets:
            self.assertTrue(packet['steering'])
            self.assertEqual(packet['speed'], 2.)
            self.assertNotIn('profile', packet)
        self.assertEqual(self.node.update(100.02), 'waiting_for_queue')

    def test_altitude_change_finishes_before_horizontal_restart(self):
        self.node.goal = (4., 5., 3.02)
        self.assertEqual(self.node.update(100.), 'MOVING')
        last = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(last['finish'])
        self.assertNotIn('steering', last)
        self.assertEqual(self.node.update(100.02), 'waiting_for_queue')
        feedback = self.node.execution.status
        feedback.update(sequence=last['sequence'], position=last['end'])
        self.assertEqual(self.node.update(100.06), 'awaiting_confirmed_stop')
        stop = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(stop['stop'])
        feedback.update(sequence=stop['sequence'])
        self.assertEqual(self.node.update(100.08), 'awaiting_confirmed_stop')
        self.assertEqual(self.node.update(100.1), 'MOVING')
        restart = json.loads(self.node.publisher.publish.call_args_list[-3].args[0].data)
        self.assertTrue(restart['restart'] and restart['steering'])
        self.assertEqual(restart['start'], last['end'])

    def test_lost_first_batch_forces_stop_even_with_fresh_stationary_feedback(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertEqual(self.node.update(100.21), 'awaiting_confirmed_stop')
        self.assertTrue(json.loads(self.node.publisher.publish.call_args[0][0].data)['stop'])

    def test_tiny_remaining_corner_is_completed_before_changing_axis(self):
        self.node.geometry = self.node.map.boxes
        self.node.planner = Mock()
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.command = (4.125 - .000007, 4., 3.)
        self.node.execution.status['position']['x'] = self.node.command[0]
        self.node.route = (self.node.command, (4.125, 4., 3.), (4.125, 5., 3.))
        self.node.last_plan = 100.
        self.assertEqual(self.node._update(100.), 'MOVING')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertGreater(packet['end']['x'], packet['start']['x'])
        self.assertEqual(packet['end']['y'], packet['start']['y'])

    def test_retains_checked_search_route_until_consumed(self):
        self.node.geometry = self.node.map.boxes
        self.node.planner = Mock()
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.route = ((4., 4., 3.), (4., 5., 3.))
        self.node.last_plan = 99.
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.planner.plan.assert_not_called()

    def test_launch_speed_accepts_two_and_rejects_invalid_values(self):
        for speed in (2., 2.01, 0., -.1, True, float('inf'), float('nan')):
            with self.subTest(speed=speed), patch('rospy.get_param', side_effect=lambda name, default:
                    speed if name == '~speed' else default), patch('rospy.Publisher') as publisher:
                if speed == 2.:
                    self.assertEqual(MotionController().speed, 2.)
                else:
                    with self.assertRaises(ValueError):
                        MotionController()
                    publisher.assert_not_called()

    def test_plan_outlasting_queue_deadline_stops_even_with_fresh_grid(self):
        self.assertEqual(self.node._update(100.), 'MOVING')
        self.node.route = ()
        self.node.publisher.reset_mock()
        with patch('rospy.get_time', side_effect=[100.02, 100.23, 100.23]):
            self.assertEqual(self.node.update(), 'awaiting_confirmed_stop')
        self.node.publisher.publish.assert_called_once()
        self.assertTrue(json.loads(self.node.publisher.publish.call_args.args[0].data)['stop'])

    def test_delayed_plan_requires_fresh_inputs_and_measured_restart(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        tip = self.node.command
        self.node.route = ()
        self.node.publisher.reset_mock()
        # Simulate a synchronous call outlasting both the queue and the grid.
        with patch('rospy.get_time', side_effect=[100.02, 100.6]):
            self.assertEqual(self.node.update(), 'authorization_inputs_expired_during_planning')
        self.node.publisher.publish.assert_called_once()
        stop = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(stop['stop'])
        self.assertEqual(self.node.update(100.6), 'occupancy_unavailable')
        self.node.receive_grid(String(json.dumps(snapshot(2, stamp=100.6))))
        course, _ = self.node.course
        self.node.course = (course, 100.6)
        self.assertEqual(self.node.update(100.6), 'awaiting_confirmed_stop')
        measured = dict(x=tip[0], y=tip[1] - .001, z=tip[2])
        with patch('rospy.get_time', return_value=100.6):
            self.node.receive_feedback(String(json.dumps(dict(
                self.node.execution.status, position=measured, sequence=stop['sequence'],
                stamp_ms=100600, stopped=True, queued_segments=0))))
        self.assertEqual(self.node.update(100.6), 'awaiting_confirmed_stop')
        self.node.publisher.reset_mock()
        with patch.object(self.node, 'sweep_clear', wraps=self.node.sweep_clear) as sweep:
            self.assertEqual(self.node.update(100.6), 'MOVING')
            self.assertTrue(sweep.called)
        restart = json.loads(self.node.publisher.publish.call_args_list[0][0][0].data)
        self.assertTrue(restart['restart'])
        self.assertEqual(restart['start'], measured)

    def test_bad_grid_invalidates_authorization_until_a_new_valid_snapshot(self):
        self.node.receive_grid(String('{broken'))
        self.assertTrue(self.node.update(100.0).startswith('invalid_input'))
        self.assertIsNone(self.node.map.current)
        self.assertEqual(self.node.update(100.0), 'occupancy_unavailable')

    def test_lost_load_and_stale_course_hold(self):
        self.node.course[0]['package_attached'] = False
        self.assertEqual(self.node.update(100.0), 'package_not_attached')
        self.node.course[0]['package_attached'] = True
        self.assertEqual(self.node.update(100.6), 'occupancy_unavailable')

    def test_reset_ends_an_active_trial(self):
        self.node.receive_grid(String(json.dumps(snapshot(2, reset_sequence=1))))
        self.node.course[0]['reset_sequence'] = 1
        self.node.update(100.0)
        self.assertEqual(self.node.terminal, 'course_reset')

    def test_float32_altitude_does_not_prevent_exact_horizontal_goal(self):
        altitude = 2.799999952316284
        self.node.command = (4.0, 4.0, altitude)
        self.node.goal = (4.0, 5.0, 2.8)
        self.node.execution.status['position']['z'] = altitude
        self.assertEqual(self.node.update(100.0), 'MOVING')
        self.assertEqual(self.node.route[-1], (4.0, 5.0, altitude))

    def test_arrival_requires_stopped_feedback_and_an_empty_queue(self):
        self.node.command = (4.0, 5.0, 3.0)
        self.node.execution.status['position']['y'] = 5.0
        self.node.execution.status['stopped'] = False
        self.assertEqual(self.node.update(100.0), 'stopping_at_goal')
        self.assertIsNone(self.node.terminal)
        self.node.execution.status['stopped'] = True
        self.node.execution.status['queued_segments'] = 0
        self.assertEqual(self.node.update(100.0), 'ARRIVED')
        self.assertEqual(self.node.terminal, 'ARRIVED')

    def test_low_speed_segments_fit_inside_the_execution_deadline(self):
        self.node.speed = .1
        self.assertEqual(self.node.update(100.), 'MOVING')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertAlmostEqual(packet['end']['y'] - packet['start']['y'], .004)

    def assert_assembly_stop(self, data):
        if not self.node.execution.stream.in_motion:
            self.assertEqual(self.node.update(100.0), 'MOVING')
        self.node.receive_grid(String(json.dumps(data)))
        self.assertEqual(self.node.update(100.0), 'assembly_changed')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(packet['stop'])
        self.assertFalse(self.node.route)
        self.assertEqual(self.node.update(100.0), 'awaiting_confirmed_stop')
        self.node.receive_feedback(String(json.dumps(dict(
            session='test', constant_chain_v1=True, reset_sequence=0, sequence=packet['sequence'],
            stopped=True, stamp_ms=100000, queued_segments=0,
            position=dict(x=4., y=4., z=3.)))))
        self.assertEqual(self.node.update(100.0), 'awaiting_confirmed_stop')
        self.assertEqual(self.node.command, (4., 4., 3.))

    def test_geometry_change_cancels_queue_before_replanning(self):
        data = snapshot(2)
        data['geometry'][0]['bounds'][3] += .1
        self.assert_assembly_stop(data)
        self.assertEqual(self.node.update(100.0), 'MOVING')

    def test_load_change_requires_stop_even_when_boxes_are_unchanged(self):
        self.node.loaded_trial = False
        self.node.request = MovementRequest('TRAVEL', self.node.goal, .4, 100., reset_sequence=0)
        self.assert_assembly_stop(snapshot(2, loaded=False))
        self.assertEqual(self.node.update(100.0), 'MOVING')

    def test_invalid_algorithm_is_rejected_before_publishers_are_created(self):
        with patch('rospy.get_param', side_effect=lambda name, default: 'invalid' if name == '~algorithm' else default), patch('rospy.Publisher') as publisher:
            with self.assertRaisesRegex(ValueError, 'algorithm'):
                MotionController()
            publisher.assert_not_called()

    def test_heuristic_selection_is_fixed_at_startup(self):
        with patch('rospy.get_param', side_effect=lambda name, default: 'heuristic' if name == '~algorithm' else default):
            node = MotionController()
        self.assertEqual(node.algorithm, 'heuristic')
        with patch('rospy.get_param', return_value='astar'):
            node.update(100.)
        self.assertEqual(node.algorithm, 'heuristic')

    def test_invalid_heuristic_tuning_is_rejected_before_publishers(self):
        invalid = dict(step_m=.25, opening_m=.5, divergence_m=2.5,
                       recovery_s=float('nan'), maximum_recoveries=4)
        with patch('rospy.get_param', side_effect=lambda name, default: 'heuristic' if name == '~algorithm' else invalid if name == '~heuristic' else default), patch('rospy.Publisher') as publisher:
            with self.assertRaisesRegex(ValueError, 'tuning'):
                MotionController()
            publisher.assert_not_called()


class HeuristicControllerTests(OccupancyControllerTests):
    """Exercise shared movement safeguards with the longer heuristic routes."""
    algorithm = 'heuristic'

    def test_heuristic_steers_on_goal_bearing_without_exceeding_speed(self):
        self.node.goal = (4.6, 4.8, 3.)
        self.assertEqual(self.node.update(100.), 'MOVING')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(packet['steering'])
        self.assertEqual(self.node.route[-1], self.node.goal)
        for axis, component in zip('xyz', (.6, .8, 0.)):
            self.assertAlmostEqual(packet['end'][axis] - packet['start'][axis],
                                   component * self.node.speed * .04)

    def test_long_route_uses_bounded_lead_and_stale_input_stops(self):
        self.node.goal = (4., 7., 3.)
        self.node.speed = 2.
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertEqual(self.node.route[-1], self.node.goal)
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(packet['steering'])
        self.assertLess(packet['end']['y'] - packet['start']['y'], .081)
        self.assertEqual(self.node.update(100.6), 'occupancy_unavailable')
        stop = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(stop['stop'])


class DStarControllerTests(OccupancyControllerTests):
    """Run the existing command-boundary regressions through D* Lite too."""
    algorithm = 'dstar_lite'

    def test_selected_planner_does_not_call_astar(self):
        from drone_sorting.mapping.dstar_lite import DStarLite
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertIsInstance(self.node.planner.planner, DStarLite)
        with patch('drone_sorting.mapping.local_planner.LocalPlanner.plan', side_effect=AssertionError('A* invoked')):
            self.assertEqual(self.node.update(100.), 'waiting_for_queue')
        self.assertIn('expanded', self.node.planner_stats)

    def test_load_change_with_identical_boxes_resets_search(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        inner = self.node.planner.planner
        self.assertTrue(inner.g)
        self.node.loaded_trial = False
        self.node.request = MovementRequest('TRAVEL', self.node.goal, .4, 100., reset_sequence=0)
        self.assert_assembly_stop(snapshot(2, loaded=False))
        self.assertFalse(inner.g)
        self.assertEqual(inner.pending_reset_reason, 'assembly_changed')

    def test_invalid_dstar_tuning_is_rejected_before_publishers(self):
        for tuning in ({}, {'max_expansions': True}, {'max_expansions': 0},
                       {'max_expansions': 1.5}, {'max_expansions': 2, 'extra': 1}, None):
            with self.subTest(tuning=tuning), patch('rospy.get_param', side_effect=lambda name, default: 'dstar_lite' if name == '~algorithm' else tuning if name == '~dstar_lite' else default), patch('rospy.Publisher') as publisher:
                with self.assertRaisesRegex(ValueError, 'tuning'):
                    MotionController()
                publisher.assert_not_called()

    def test_budget_exhaustion_only_publishes_stop(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.planner.planner.max_expansions = 1
        self.node.planner.reset()
        self.node.route = ()
        self.assertEqual(self.node.update(100.), 'dstar_search_limit')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(packet['stop'])
        self.assertFalse(self.node.route)

    def test_selection_stays_fixed_after_parameter_change(self):
        with patch('rospy.get_param', return_value='astar'):
            self.node.update(100.)
        self.assertEqual(self.node.algorithm, 'dstar_lite')

    def test_routine_stop_and_stale_hold_preserve_search(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        inner = self.node.planner.planner
        costs = inner.g
        self.assertEqual(self.node.update(100.6), 'occupancy_unavailable')
        sequence = self.node.execution.pending_stop_command_number
        self.node.receive_feedback(String(json.dumps(dict(
            session='test', constant_chain_v1=True, reset_sequence=0, sequence=sequence, stopped=True,
            stamp_ms=100000, queued_segments=0, position=dict(x=4., y=4., z=3.)))))
        self.node.receive_grid(String(json.dumps(snapshot(2))))
        self.node.update(100.)
        self.node.update(100.)
        self.assertIs(inner.g, costs)
        self.assertTrue(costs)
