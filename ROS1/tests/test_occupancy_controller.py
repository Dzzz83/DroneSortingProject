"""Transport-boundary checks for the sole occupancy movement owner."""
import json
import math
import threading
import time
import unittest
from drone_sorting.control.trajectory_execution import QueuedPiece
from unittest.mock import Mock, patch
from std_msgs.msg import String
from test_occupancy import snapshot, occluded_snapshot
from planning_fixtures import DeferredPlanningWorker, InlinePlanningWorker
from drone_sorting.control.planning_worker import PlanningWorker
from drone_sorting.control.motion_controller import MotionController
from drone_sorting.control.diagnostics import Diagnostics
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.interfaces.movement_request import MovementRequest


class SharedControllerChecks:
    """Movement contracts exercised with each planner."""

    def setUp(self):
        parameters = {'~destination': [4., 5., 3.], '~algorithm': self.algorithm}
        for replacement in (
            patch('drone_sorting.control.motion_controller.PlanningWorker', InlinePlanningWorker),
            patch('rospy.get_param', side_effect=parameters.get),
            patch('rospy.Publisher'),
            patch('rospy.Subscriber'),
            patch('rospy.get_time', return_value=100.),
        ):
            replacement.start()
            self.addCleanup(replacement.stop)
        self.node = MotionController()
        self.addCleanup(self.node.close)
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

    def test_refill_fits_remaining_lead_instead_of_dropping_a_full_piece(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.speed = 2.
        self.node.command = (4., 4.160000807, 3.)
        self.node.route = (self.node.command, self.node.goal)
        sequence = self.node.execution.stream.sequence
        self.node.execution.steering_queue = [
            QueuedPiece(sequence - 1, (4., 4.08, 3.), 100.2, 2., 100.),
            QueuedPiece(sequence, self.node.command, 100.2, 2., 100.)]
        self.node.execution.status.update(sequence=sequence, queued_segments=2, stopped=False,
                                          position=dict(x=4., y=4., z=3.))
        self.node.publisher.reset_mock()
        self.assertEqual(self.node.update(100.), 'MOVING')
        packets = [json.loads(call.args[0].data)
                   for call in self.node.publisher.publish.call_args_list]
        self.assertEqual(len(packets), 1)
        packet = packets[0]
        self.assertFalse(packet['stop'])
        length = math.dist(tuple(packet['start'][a] for a in 'xyz'),
                           tuple(packet['end'][a] for a in 'xyz'))
        self.assertGreater(length, .07999)
        self.assertLess(length, .08)
        self.assertLessEqual(.160000807 + length, .24 + 1e-9)
        # Without newer feedback, the same update must not keep adding pieces.
        self.assertEqual(self.node.update(100.), 'waiting_for_queue')
        self.assertEqual(self.node.publisher.publish.call_count, 1)

    def test_slow_planner_allows_feedback_refill_and_stop(self):
        entered, release = threading.Event(), threading.Event()
        def plan(start, *args):
            entered.set()
            release.wait(2.)
            return PlanResult('READY', 'fixture', (start, self.node.goal))
        if self.algorithm == 'heuristic':
            self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.planning_worker = PlanningWorker(self.node.planning_worker.compute, self.node.wake)
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.route_target = self.node.goal
        self.node.route = (self.node.command, (4., 4.12, 3.))
        callback = None
        with patch('drone_sorting.mapping.local_goals.LocalGoalPlanner.plan', side_effect=plan), patch(
                'drone_sorting.mapping.heuristic_planner.HeuristicPlanner.plan', side_effect=plan):
            # Grid modes prefetch. Reactive modes wait until their boundary.
            if self.algorithm == 'heuristic':
                self.node.route = ()
                self.assertEqual(self.node.update(100.), 'waiting_for_plan')
                self.node.route = (self.node.command, (4., 4.12, 3.))
            else:
                self.assertEqual(self.node.update(100.), 'MOVING')
            try:
                self.assertTrue(entered.wait(1.))
                before = self.node.command
                status = dict(self.node.execution.status, stopped=False,
                              sequence=self.node.execution.stream.sequence, queued_segments=1,
                              position=dict(x=4., y=4.02, z=3.), stamp_ms=100020)
                applied = threading.Event()
                def feedback():
                    with patch('rospy.get_time', return_value=100.02):
                        self.node.receive_feedback(String(json.dumps(status)))
                    applied.set()
                callback = threading.Thread(target=feedback)
                callback.start()
                self.assertTrue(applied.wait(.2), 'feedback waited for the planner')
                self.assertEqual(self.node.execution.status['position']['y'], 4.02)
                if self.algorithm == 'heuristic':
                    self.assertEqual(self.node.update(100.02), 'waiting_for_plan')
                    self.assertEqual(self.node.command, before)
                else:
                    self.assertEqual(self.node.update(100.02), 'MOVING')
                    self.assertGreater(self.node.command[1], before[1])
                self.node.course[0]['collision_observed'] = True
                self.assertEqual(self.node.update(100.02), 'course_invalid_or_contact')
                self.assertTrue(json.loads(self.node.publisher.publish.call_args.args[0].data)['stop'])
            finally:
                release.set()
                if callback is not None:
                    callback.join(1.)
                self.node.planning_worker.close()

    def defer_planning(self):
        self.node.planning_worker = DeferredPlanningWorker(self.node.planning_worker.compute, self.node.wake)
        return self.node.planning_worker

    def test_proposal_uses_immutable_map_and_is_rechecked_against_current_sweep(self):
        worker = self.defer_planning()
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        request = worker.pending
        self.node.receive_grid(String(json.dumps(snapshot(2, stamp=100.1))))
        self.node.update(100.1)
        self.assertEqual(request.local_map.stamp, 100.)
        self.assertEqual(self.node.map.stamp, 100.1)
        self.assertIsNot(request.local_map.current, self.node.map.current)
        worker.complete()
        with patch.object(self.node, 'sweep_clear', return_value=False):
            self.assertEqual(self.node.update(100.1), 'fresh_stopping_sweep_blocked')
        self.node.publisher.publish.assert_not_called()
        self.assertFalse(self.node.route)

    def test_remembered_free_space_cannot_authorize_occluded_sweep(self):
        self.node.receive_grid(String(json.dumps(occluded_snapshot(2, 100.))))
        self.assertNotEqual(self.node.update(100.), "MOVING")
        self.assertEqual(self.node.map.memory().get((16, 16, 12)), "free")
        self.assertIsNone(self.node.map.current.get((16, 16, 12)))
        self.assertFalse(self.node.sweep_clear((4., 4., 3.), (4., 4.25, 3.)))

    def test_old_proposal_expires_even_with_fresh_inputs(self):
        worker = self.defer_planning()
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        worker.complete()
        self.node.receive_grid(String(json.dumps(snapshot(2, stamp=100.4))))
        course, _ = self.node.course
        self.node.course = (course, 100.4)
        status = dict(self.node.execution.status, stamp_ms=100400)
        with patch('rospy.get_time', return_value=100.4):
            self.node.receive_feedback(String(json.dumps(status)))
        self.assertEqual(self.node.update(100.4), 'planner_proposal_expired')
        self.node.publisher.publish.assert_not_called()
        self.assertIsNone(self.node.plan_request)

    def test_late_proposal_cannot_cross_stop_and_measured_restart(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        worker = self.defer_planning()
        self.node.route = ()
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        late = worker.complete()
        self.node.hold(100., 'fixture_stop')
        stop = self.node.execution.pending_stop_command_number
        measured = dict(x=4., y=4.01, z=3.)
        self.node.receive_feedback(String(json.dumps(dict(
            self.node.execution.status, position=measured, sequence=stop, stopped=True, queued_segments=0))))
        self.assertEqual(self.node.update(100.), 'awaiting_confirmed_stop')
        self.node.publisher.reset_mock()
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        worker.completed.append(late)
        self.assertEqual(self.node.update(100.), 'waiting_for_plan')
        self.node.publisher.publish.assert_not_called()
        planner = worker.compute.planner
        if self.algorithm != 'heuristic':
            with patch.object(planner, 'reset', wraps=planner.reset) as reset:
                worker.complete()
                reset.assert_any_call('canceled_proposal')
        else:
            worker.complete()
        self.assertEqual(self.node.update(100.), 'MOVING')
        first = json.loads(self.node.publisher.publish.call_args_list[0].args[0].data)
        self.assertTrue(first['restart'])
        self.assertEqual(first['start'], measured)

    def test_changed_target_stops_and_discards_pending_proposal(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        worker = self.defer_planning()
        self.node.route = ()
        self.node.update(100.)
        worker.complete()
        self.node.goal = (5., 5., 3.)
        self.assertEqual(self.node.update(100.), 'target_changed')
        self.assertTrue(json.loads(self.node.publisher.publish.call_args.args[0].data)['stop'])
        self.assertFalse(self.node.route)
        self.assertIsNone(self.node.plan_request)

    def test_missing_feedback_never_creates_refill_budget(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        tip = self.node.command
        self.node.publisher.reset_mock()
        for stamp in (100.02, 100.08, 100.099):
            self.assertEqual(self.node.update(stamp), 'waiting_for_queue')
            self.assertEqual(self.node.command, tip)
        self.node.publisher.publish.assert_not_called()
        self.assertEqual(self.node.update(100.101), 'awaiting_confirmed_stop')
        self.assertEqual(self.node.update(100.21), 'awaiting_confirmed_stop')
        self.node.publisher.publish.assert_called_once()
        self.assertTrue(json.loads(self.node.publisher.publish.call_args.args[0].data)['stop'])

    def test_repeated_and_old_feedback_do_not_wake_or_authorize_extension(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.wake.clear()
        previous = dict(self.node.execution.status)
        count = self.node.execution_metrics['feedback_updates']
        self.node.receive_feedback(String(json.dumps(previous)))
        self.node.receive_feedback(String(json.dumps(dict(previous, stamp_ms=99999))))
        self.assertFalse(self.node.wake.is_set())
        self.assertEqual(self.node.execution_metrics['feedback_updates'], count)
        self.assertEqual(self.node.update(100.08), 'waiting_for_queue')

    def test_reset_discards_late_plans_without_movement(self):
        worker = self.defer_planning()
        self.node.update(100.)
        worker.complete()
        self.node.receive_grid(String(json.dumps(snapshot(2, reset_sequence=1))))
        self.node.course[0]['reset_sequence'] = 1
        self.node.update(100.)
        self.assertIsNone(self.node.plan_request)
        self.assertIsNone(self.node.planner)
        self.assertEqual(self.node.terminal, 'course_reset')
        for call in self.node.publisher.publish.call_args_list:
            self.assertTrue(json.loads(call.args[0].data)['stop'])

    def test_feedback_wakes_owner_before_periodic_tick_without_extra_status(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        initial_tip = self.node.command
        self.node.status = Mock()
        stopped = threading.Event()
        node = self.node
        class FeedbackWake:
            waits = 0
            def clear(self):
                pass
            def set(self):
                pass
            def wait(self, timeout):
                self.waits += 1
                self_outer.assertAlmostEqual(timeout, .02)
                if self.waits == 1:
                    status = dict(node.execution.status, sequence=node.execution.stream.sequence,
                                  stopped=False, queued_segments=2, position=dict(x=4., y=4.016, z=3.))
                    node.receive_feedback(String(json.dumps(status)))
                else:
                    stopped.set()
        self_outer = self
        self.node.wake = FeedbackWake()
        self.node.publisher.reset_mock()
        with patch('rospy.is_shutdown', side_effect=stopped.is_set), patch(
                'drone_sorting.control.motion_controller.time.monotonic', return_value=1000.):
            # No wall time passes before the feedback-triggered update. A periodic
            # loop would need to wait until 1000.02 to issue this eligible piece.
            self.node._run()
        self.assertGreater(self.node.command[1], initial_tip[1])
        packets = [json.loads(call.args[0].data) for call in self.node.publisher.publish.call_args_list]
        self.assertTrue(packets)
        self.assertLessEqual(len(packets), 4)
        self.assertEqual(len({packet['sequence'] for packet in packets}), len(packets))
        self.node.status.publish.assert_called_once()

    def test_worker_failure_stops_without_publishing_a_route(self):
        self.node.planning_worker = PlanningWorker(self.node.planning_worker.compute, self.node.wake)
        self.node.wake.clear()
        with patch('drone_sorting.mapping.local_goals.LocalGoalPlanner.plan', side_effect=RuntimeError('fixture')), patch(
                'drone_sorting.mapping.heuristic_planner.HeuristicPlanner.plan', side_effect=RuntimeError('fixture')):
            self.node.update(100.)
            self.assertTrue(self.node.wake.wait(1.))
            self.assertEqual(self.node.update(100.), 'planner_error: fixture')
        self.assertEqual(self.node.planning_results['FAILED'], 1)
        self.node.publisher.publish.assert_not_called()
        self.assertFalse(self.node.route)

    def test_recorded_feedback_gaps_require_stop_and_measured_recovery(self):
        self.node.speed = 1.2
        now = 100.
        self.assertEqual(self.node.update(now), 'MOVING')
        for gap in (.08335, .107, .25):
            with self.subTest(gap=gap):
                tip = self.node.command
                self.node.publisher.reset_mock()
                self.assertEqual(self.node.update(now + min(.02, gap / 2)), 'waiting_for_queue')
                self.node.publisher.publish.assert_not_called()
                now += gap
                # Model Unity exhausting finite authorization during a status gap.
                # This callback fixture verifies recovery, not physical execution.
                status = dict(self.node.execution.status, sequence=self.node.execution.stream.sequence,
                              stamp_ms=round(now * 1000), stopped=True, queued_segments=0,
                              position=dict(zip('xyz', tip)), stop_reason='command_starvation')
                # Match the millisecond source stamp without putting it in the future.
                now = max(now, status['stamp_ms'] / 1000.)
                with patch('rospy.get_time', return_value=now):
                    self.node.receive_feedback(String(json.dumps(status)))
                self.assertEqual(self.node.update(now), 'awaiting_confirmed_stop')
                stop = self.node.execution.pending_stop_command_number
                status.update(sequence=stop, stop_reason='requested_stop')
                with patch('rospy.get_time', return_value=now):
                    self.node.receive_feedback(String(json.dumps(status)))
                self.assertEqual(self.node.update(now), 'awaiting_confirmed_stop')
                self.assertEqual(self.node.command, tip)
                self.node.receive_grid(String(json.dumps(snapshot(self.node.map.sequence + 1, stamp=now))))
                course, _ = self.node.course
                self.node.course = (course, now)
                self.node.publisher.reset_mock()
                self.assertEqual(self.node.update(now), 'MOVING')
                packet = json.loads(self.node.publisher.publish.call_args_list[0].args[0].data)
                self.assertTrue(packet['restart'])
                self.assertEqual(packet['start'], status['position'])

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

    def test_full_speed_refill_includes_diagonal_and_reversal_without_shortcut(self):
        self.node.speed = 2.
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.45, .45, .45, .45)
        self.node.planner = Mock()
        self.node.last_plan = 100.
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

    def test_split_leaves_a_representable_last_piece_and_exact_turn(self):
        node = self.node
        node.speed = 2.
        node.geometry = node.map.boxes
        node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        corner = (4.08000064, 4., 3.)
        node.route = (node.command, corner, (corner[0], 5., 3.))
        node.last_plan = 100.
        self.assertEqual(node.update(100.), 'MOVING')
        first, last, turn = [json.loads(call.args[0].data) for call in node.publisher.publish.call_args_list[:3]]
        self.assertEqual(first['end'], last['start'])
        self.assertEqual(last['end'], dict(zip('xyz', corner)))
        self.assertEqual(last['end'], turn['start'])
        self.assertGreater(last['end']['x'] - last['start']['x'], .00001)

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

    def test_float32_altitude_does_not_prevent_exact_horizontal_goal(self):
        altitude = 2.799999952316284
        self.node.command = (4.0, 4.0, altitude)
        self.node.goal = (4.0, 5.0, 2.8)
        self.node.execution.status['position']['z'] = altitude
        self.assertEqual(self.node.update(100.0), 'MOVING')
        self.assertEqual(self.node.route[-1], (4.0, 5.0, altitude))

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


class GridControllerChecks(SharedControllerChecks):
    def test_cpu_bound_planner_does_not_hold_feedback_lock(self):
        entered, release = threading.Event(), threading.Event()
        measured = {}
        def plan(start, *args):
            entered.set()
            begin = time.perf_counter()
            iterations = 0
            while not release.is_set() and time.perf_counter() - begin < 1.:
                iterations += 1
            measured['planner_s'] = time.perf_counter() - begin
            measured['iterations'] = iterations
            return PlanResult('READY', 'fixture', (start, self.node.goal))
        self.node.planning_worker = PlanningWorker(self.node.planning_worker.compute, self.node.wake)
        with patch('drone_sorting.mapping.local_goals.LocalGoalPlanner.plan', side_effect=plan):
            self.assertEqual(self.node.update(100.), 'waiting_for_plan')
            try:
                self.assertTrue(entered.wait(1.))
                begin = time.perf_counter()
                status = dict(self.node.execution.status, stamp_ms=100001)
                with patch('rospy.get_time', return_value=100.001):
                    self.node.receive_feedback(String(json.dumps(status)))
                measured['callback_s'] = time.perf_counter() - begin
                self.assertLess(measured['callback_s'], .1)
                self.assertTrue(self.node.planning_worker.thread.is_alive())
            finally:
                release.set()
                self.node.planning_worker.close()
        self.assertGreater(measured['iterations'], 0)

    def test_grid_prefetch_joins_only_at_exact_endpoint_without_stop(self):
        worker = self.defer_planning()
        anchor = (4., 4.032, 3.)
        self.node.route_target = self.node.goal
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.route = (self.node.command, anchor)
        self.assertEqual(self.node._update(100.), 'MOVING')
        self.assertEqual(worker.pending.anchor, anchor)
        worker.complete()
        self.assertEqual(self.node._update(100.), 'MOVING')
        self.assertEqual(self.node.command, anchor)
        self.node.execution.status.update(
            stopped=False, sequence=self.node.execution.stream.sequence, queued_segments=1,
            position=dict(x=4., y=4.016, z=3.))
        self.assertEqual(self.node._update(100.), 'MOVING')
        self.assertGreater(self.node.command[1], anchor[1])
        packets = [json.loads(call.args[0].data) for call in self.node.publisher.publish.call_args_list]
        self.assertEqual([packet['restart'] for packet in packets], [True, False, False])
        self.assertEqual(packets[-1]['start'], dict(zip('xyz', anchor)))
        self.assertEqual(self.node.planning_calls, 1)

    def test_grid_route_stats_match_the_issued_diagonal(self):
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

    def test_retains_checked_search_route_until_consumed(self):
        self.node.geometry = self.node.map.boxes
        self.node.planner = Mock()
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.route = ((4., 4., 3.), (4., 5., 3.))
        self.node.last_plan = 99.
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.planner.plan.assert_not_called()


class OccupancyControllerTests(GridControllerChecks, unittest.TestCase):
    """Use A* for checks independent of planner selection."""
    algorithm = 'astar'

    def test_approach_interrupts_queue_and_restarts_escape_from_ack(self):
        node = self.node
        node.dynamic = True
        node.speed = 2.
        node.execution.status.update(shared_motion_v1=True)
        self.assertEqual(node.update(100.), 'MOVING')
        grid = occluded_snapshot(2, 100.01, [(Ellipsis, 1, 0), ((10, 16, 12), 2, 2)])
        node.receive_grid(String(json.dumps(grid)))
        self.assertEqual(node.update(100.01), 'hazard_escape_stop')
        stop = node.execution.pending_stop_command_number
        self.assertEqual(node.update(100.02), 'awaiting_confirmed_stop')
        status = dict(node.execution.status, sequence=stop, stamp_ms=100030,
                      position=dict(x=4., y=4.02, z=3.))
        node.execution.receive_status(json.dumps(status), 100.03, session='test')
        self.assertEqual(node.update(100.03), 'awaiting_confirmed_stop')
        node.publisher.reset_mock()
        self.assertEqual(node.update(100.04), 'MOVING')
        packet = json.loads(node.publisher.publish.call_args_list[0].args[0].data)
        self.assertEqual(packet['start'], status['position'])
        self.assertTrue(packet['restart'] and packet['emergency'])
        # Re-evaluate a second snapshot before resuming from a new measured altitude.
        first_grid = node.escape_grid
        node.receive_grid(String(json.dumps(dict(grid, sequence=3, stamp=100.045))))
        self.assertEqual(node.update(100.045), 'waiting_for_queue')
        self.assertIsNot(node.escape_grid, first_grid)
        node.receive_grid(String(json.dumps(snapshot(4, stamp=100.05))))
        self.assertEqual(node.update(100.05), 'escape_clear')
        self.assertIsNotNone(node.execution.pending_stop_command_number)
        status.update(sequence=node.execution.pending_stop_command_number, stamp_ms=100060,
                      position=dict(x=4., y=4.02, z=3.2))
        node.execution.receive_status(json.dumps(status), 100.06, session='test')
        node.update(100.06)
        node.publisher.reset_mock()
        self.assertEqual(node.update(100.07), 'MOVING')
        packet = json.loads(node.publisher.publish.call_args_list[0].args[0].data)
        self.assertTrue(packet['restart'])
        self.assertNotIn('emergency', packet)
        self.assertEqual(packet['start']['y'], packet['end']['y'])
        self.assertLess(packet['end']['z'], packet['start']['z'])

    def test_safe_hover_does_not_authorize_return_into_approaching_traffic(self):
        from test_movement_safety import scene
        node = self.node
        node.speed = 2.
        node.traffic, _ = scene([((10, 19, 12), (1., 0., 0.))])
        node.traffic_grid = node.map.current
        self.assertFalse(node.traffic.threatened(node.command, 0., (), 1.33))
        self.assertEqual(node.update(100.), 'predicted_crossing')
        packets = [json.loads(call.args[0].data) for call in node.publisher.publish.call_args_list]
        self.assertTrue(packets[-1]['stop'])
        self.assertTrue(all(p['end']['y'] < 4.16 for p in packets[:-1]))
        node.receive_grid(String(json.dumps(snapshot(2, stamp=100.05))))
        status = dict(node.execution.status, sequence=packets[-1]['sequence'], stamp_ms=100050)
        node.execution.receive_status(json.dumps(status), 100.05, session='test')
        node.update(100.05)
        self.assertEqual(node.update(100.06), 'MOVING')

    def test_immediate_escape_conflict_holds_until_new_evidence(self):
        node = self.node
        node.dynamic = True
        node.execution.status.update(shared_motion_v1=True)
        grid = occluded_snapshot(2, 100., [(Ellipsis, 1, 0), ((13, 16, 12), 2, 2)])
        node.receive_grid(String(json.dumps(grid)))
        for now in (100., 100.02):
            self.assertEqual(node.update(now), 'no_legal_escape')
        node.publisher.publish.assert_not_called()
        node.receive_grid(String(json.dumps(snapshot(3, stamp=100.04))))
        self.assertEqual(node.update(100.04), 'MOVING')

    def test_unsafe_escape_piece_never_enters_the_queue(self):
        node = self.node
        node.dynamic = True
        node.speed = 2.
        node.execution.status.update(shared_motion_v1=True)
        grid = occluded_snapshot(2, 100., [(Ellipsis, 1, 0), ((12, 16, 12), 2, 2)])
        grid['velocities'][2]['x'] = 3.
        node.receive_grid(String(json.dumps(grid)))
        with patch('drone_sorting.control.motion_controller.Traffic.escape',
                   return_value=((3., 4., 3.), 2., True)):
            self.assertEqual(node.update(100.), 'unsafe_escape_proposal')
        node.publisher.publish.assert_not_called()

    def test_threat_overrides_wait_before_planner_selection(self):
        self.node.dynamic = True
        self.node.execution.status.update(shared_motion_v1=True)
        grid = occluded_snapshot(2, 100., [(Ellipsis, 1, 0), ((10, 16, 12), 2, 2)])
        self.node.receive_grid(String(json.dumps(grid)))
        self.node.algorithm = 'ppo'
        self.node.hold(100., 'ppo_wait')
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertTrue(self.node._escape_mode)
        self.assertEqual(self.node.planning_calls, 0)

    def test_planning_totals_count_calls_including_hold_but_not_route_reuse(self):
        self.assertEqual(self.node.planning_calls, 0)
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.planner = Mock()
        self.node.planning_worker.compute.planner = self.node.planner
        self.node.planning_worker.compute.assembly = ('test', 0, self.node.map.loaded, self.node.map.boxes)
        self.node.planner.plan.return_value = PlanResult(
            'READY', 'test_route', ((4., 4., 3.), (4., 5., 3.)))
        with patch('drone_sorting.control.planning_worker.time.perf_counter', side_effect=[10., 10.02]):
            self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertEqual(self.node.planning_calls, 1)
        self.assertAlmostEqual(self.node.planning_total_seconds, .02)
        self.assertEqual(self.node.planning_results, dict(READY=1, HOLD=0, FAILED=0))
        self.node.update(100.)
        self.assertEqual(self.node.planning_calls, 1)
        self.node.route = ()
        with patch.object(self.node.planning_worker.compute.planner, 'plan', return_value=PlanResult('HOLD', 'test_blocked')), patch(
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


class HeuristicControllerTests(SharedControllerChecks, unittest.TestCase):
    algorithm = 'heuristic'

    def test_clear_route_refreshes_at_quarter_second(self):
        worker = self.defer_planning()
        self.node.route = (self.node.command, self.node.goal)
        self.node.geometry = self.node.map.boxes
        self.node.envelope = VehicleEnvelope(.35, .35, .35, .35)
        self.node.last_plan = 99.76
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertIsNone(worker.pending)
        self.assertEqual(self.node.update(100.01), 'waiting_for_plan')
        self.assertEqual(worker.pending.anchor, self.node.command)

    def test_blocked_sides_keep_accumulating_recovery_time(self):
        self.node.started = 1000.
        with patch('drone_sorting.mapping.heuristic_planner.HeuristicPlanner.plan',
                   return_value=PlanResult('HOLD', 'heuristic_sides_blocked')), patch(
                'drone_sorting.control.motion_controller.time.monotonic', return_value=1000.) as clock:
            self.assertEqual(self.node.update(100.), 'heuristic_sides_blocked')
            planner = self.node.planning_worker.compute.planner
            self.assertEqual(planner.last_time, 1000.)
            self.assertFalse(self.node.plan_paused)
            clock.return_value = 1000.1
            self.assertEqual(self.node.update(100.), 'heuristic_sides_blocked')
            self.assertAlmostEqual(planner.elapsed, .1)

    def test_heuristic_steers_on_goal_bearing_without_exceeding_speed(self):
        self.node.goal = (4.6, 4.8, 3.)
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.assertIsNone(self.node.planner_stats)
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


class DStarControllerTests(GridControllerChecks, unittest.TestCase):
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
        self.assertIsNone(self.node.planner)
        self.assertIsNone(self.node.plan_request)

    def test_invalid_dstar_tuning_is_rejected_before_publishers(self):
        for tuning in ({}, {'max_expansions': True}, {'max_expansions': 0},
                       {'max_expansions': 1.5}, {'max_expansions': 2, 'extra': 1}, None):
            with self.subTest(tuning=tuning), patch('rospy.get_param', side_effect=lambda name, default: 'dstar_lite' if name == '~algorithm' else tuning if name == '~dstar_lite' else default), patch('rospy.Publisher') as publisher:
                with self.assertRaisesRegex(ValueError, 'tuning'):
                    MotionController()
                publisher.assert_not_called()

    def test_budget_exhaustion_only_publishes_stop(self):
        self.assertEqual(self.node.update(100.), 'MOVING')
        self.node.planning_worker.compute.planner.planner.max_expansions = 1
        self.node.planning_worker.compute.planner.reset()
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
