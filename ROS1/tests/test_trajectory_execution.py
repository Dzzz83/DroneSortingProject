"""Unity execution protocol decisions with explicit clocks and no ROS transport."""

import json
import math
import unittest
from drone_sorting.control.trajectory_execution import QueuedPiece

from drone_sorting.control.approved_trajectory import InsufficientTrajectoryTime
from drone_sorting.control.path_approval import PathApproval
from drone_sorting.control.trajectory_execution import TrajectoryExecution


class TrajectoryExecutionTests(unittest.TestCase):
    def setUp(self):
        self.execution = TrajectoryExecution()
        self.execution.reset(1)

    def report(self, command_number, now=100, **overrides):
        status = dict(reset_sequence=1, sequence=command_number, stopped=True,
                      stamp_ms=now * 1000, queued_segments=0, position=dict(x=.03, y=0, z=3))
        status.update(overrides)
        self.execution.receive_status(json.dumps(status), now)

    def start_moving(self):
        stop = self.execution.check_readiness(1, 100)
        self.report(json.loads(stop.stop_message)["sequence"])
        self.execution.check_readiness(1, 100)
        return json.loads(self.execution.prepare_movement(
            (.03, 0, 3), (.03, 0, 3), (.05, 0, 3), 1, 100, PathApproval(100, 100, 1)))

    def test_stop_requires_matching_fresh_ack_and_reanchors_only_once(self):
        first = self.execution.check_readiness(1, 100)
        stop = json.loads(first.stop_message)
        self.assertTrue(stop["stop"])
        self.report(stop["sequence"] - 1)
        self.assertIsNone(self.execution.check_readiness(1, 100).confirmed_stop_position)
        self.report(stop["sequence"], stopped=False)
        self.assertFalse(self.execution.check_readiness(1, 100).is_ready)
        self.report(stop["sequence"])
        confirmed = self.execution.check_readiness(1, 100)
        self.assertFalse(confirmed.is_ready)
        self.assertEqual(confirmed.confirmed_stop_position, (.03, 0, 3))
        ready = self.execution.check_readiness(1, 100)
        self.assertTrue(ready.is_ready)
        self.assertIsNone(ready.confirmed_stop_position)

    def test_axial_chain_rejects_turn_and_reversal_until_matching_empty_stop(self):
        execution = self.execution
        execution.check_readiness(1, 100)
        self.report(1)
        execution.check_readiness(1, 100)
        approval = PathApproval(100, 100, 1)
        with self.assertRaises(InsufficientTrajectoryTime):
            execution.prepare_movement((.03, 0, 3), (-.09, 0, 3), (.04, 0, 3), 1, 100, approval, axial=True)
        execution.prepare_movement((.03, 0, 3), (.03, 0, 3), (.04, 0, 3), 1, 100, approval, axial=True)
        for end in ((.03, 0, 3), (.04, .01, 3), (.05, .01, 3)):
            with self.assertRaises(ValueError):
                execution.prepare_movement((.04, 0, 3), (.04, 0, 3), end, 1, 100, approval, axial=True)
        stop = json.loads(execution.request_stop(1, 100))
        for session, queued in [('other', 0), ('run', 1), ('run', 0)]:
            status = dict(stop, session=session, queued_segments=queued, stopped=True,
                          position=dict(x=.04, y=0, z=3), stamp_ms=100000)
            execution.receive_status(json.dumps(status), 100, session='run')
            confirmation = execution.check_readiness(1, 100).confirmed_stop_position
            self.assertEqual(confirmation is not None, session == 'run' and queued == 0)
        message = execution.prepare_movement((.04, 0, 3), (.04, 0, 3), (.04, .01, 3),
                                             1, 100, approval, axial=True)
        self.assertTrue(json.loads(message)['restart'])

    def test_lost_stop_retries_same_message_at_interval(self):
        first = self.execution.check_readiness(1, 100).stop_message
        self.assertIsNone(self.execution.check_readiness(1, 100.24).stop_message)
        self.assertEqual(self.execution.check_readiness(1, 100.25).stop_message, first)
        self.assertEqual(self.execution.check_readiness(1, 101).stop_message, first)

    def test_stale_or_old_run_ack_does_not_confirm_stop(self):
        self.execution.check_readiness(1, 100)
        self.report(1, reset_sequence=0)
        self.assertFalse(self.execution.check_readiness(1, 100).is_ready)
        self.report(1)
        expired = self.execution.check_readiness(1, 100.51)
        self.assertIsNone(expired.confirmed_stop_position)
        self.assertIsNotNone(expired.stop_message)

    def test_invalid_reports_do_not_replace_last_valid_status(self):
        self.report(1)
        valid = self.execution.status
        for payload in ("null", "[]", "{}", "bad json",
                        '{"reset_sequence":true,"sequence":1}',
                        '{"reset_sequence":1,"sequence":-1}'):
            with self.subTest(payload=payload):
                self.execution.receive_status(payload, 100)
                self.assertIs(self.execution.status, valid)
        for overrides in ({"stamp_ms": 101000}, {"stamp_ms": 99000},
                          {"stopped": "true"}, {"position": dict(x=float("nan"), y=0, z=3)}):
            self.report(1, **overrides)
            self.assertIs(self.execution.status, valid)

    def test_unexpected_unity_stop_requires_new_confirmation(self):
        movement = self.start_moving()
        self.report(movement["sequence"])
        update = self.execution.check_readiness(1, 100)
        self.assertFalse(update.is_ready)
        stop = json.loads(update.stop_message)
        self.assertTrue(stop["stop"])
        self.assertGreater(stop["sequence"], movement["sequence"])

    def test_reset_discards_old_ack_and_restarts_command_numbers(self):
        self.start_moving()
        self.execution.reset(2)
        self.report(1)  # Previous course's report.
        update = self.execution.check_readiness(2, 100)
        self.assertIsNone(update.confirmed_stop_position)
        self.assertEqual(json.loads(update.stop_message)["reset_sequence"], 2)
        self.report(1, reset_sequence=2)
        self.assertIsNotNone(self.execution.check_readiness(2, 100).confirmed_stop_position)

    def test_short_window_waits_without_advancing_or_cancelling(self):
        movement = self.start_moving()
        with self.assertRaises(InsufficientTrajectoryTime):
            self.execution.prepare_movement(
                (.05, 0, 3), (.03, 0, 3), (.10, 0, 3), 1, 100.3, PathApproval(100, 100, 1))
        next_message = json.loads(self.execution.prepare_movement(
            (.05, 0, 3), (.03, 0, 3), (.10, 0, 3), 1, 100.3, PathApproval(100.3, 100.3, 1)))
        self.assertEqual(next_message["sequence"], movement["sequence"] + 1)
        self.assertFalse(next_message["restart"])

    def test_required_time_includes_outstanding_movement_and_transport(self):
        # 0.1 m outstanding + 0.05 m new at 1 m/s + 0.05 s transport = 0.2 s.
        with self.assertRaises(InsufficientTrajectoryTime):
            self.execution.prepare_movement(
                (.1, 0, 3), (0, 0, 3), (.15, 0, 3), 1, 100.2, PathApproval(100, 100, 1))

    def test_available_lead_uses_recorded_float32_pose_and_all_bends(self):
        physical = (44.312904357910156, 109.88540649414062, 2.8)
        bend = (44.35307430020944, 109.95459106511065, 2.8)
        tip = (44.39324519900196, 110.02377414750947, 2.8)
        self.execution.status = dict(sequence=1205, queued_segments=2)
        self.execution.steering_queue = [QueuedPiece(1204, bend, 100.2, 2., 100.), QueuedPiece(1205, tip, 100.2, 2., 100.)]
        available = self.execution.available_lead(physical, tip)
        self.assertLess(available, .08)
        self.assertGreater(available, .07999)
        self.assertAlmostEqual(available + math.dist(physical, bend) + math.dist(bend, tip), .24)
        # A folded queue cannot use the shorter direct distance to its tip.
        self.execution.steering_queue[0] = QueuedPiece(1204, (44.5, 110., 2.8), 100.2, 2., 100.)
        self.assertEqual(self.execution.available_lead(physical, tip), 0.)

    def test_approval_from_previous_run_cannot_reset_execution_backwards(self):
        self.execution.reset(2)
        with self.assertRaises(ValueError):
            self.execution.prepare_movement(
                (0, 0, 3), (0, 0, 3), (.1, 0, 3), 1, 100, PathApproval(100, 100, 1))
        self.assertEqual(json.loads(self.execution.request_stop(2, 100, force=True))["reset_sequence"], 2)

    def test_delayed_astar_feedback_cannot_resume_a_drained_chain(self):
        execution = self.execution
        execution.stream.sequence = 777
        execution.stream.in_motion = True
        execution.needs_confirmed_stop = False
        speed = .11542885149
        tip = (.03 + .005086475 + .04 * speed, 0., 3.)
        execution.steering_queue = [QueuedPiece(777, tip, 100.609, speed, 100.409)]
        self.report(776, 100.409, stopped=False, stamp_ms=100402, queued_segments=1)
        self.assertAlmostEqual(execution.refill_duration(100.409, (.03, 0., 3.), True), .036, places=3)
        self.assertTrue(execution.check_readiness(1, 100.46).is_ready)
        self.report(777, 100.489, stopped=False, stamp_ms=100475, queued_segments=1,
                    position=dict(x=tip[0] - .00127, y=0., z=3.))
        self.report(777, 100.489, stopped=False, stamp_ms=100447, queued_segments=1)
        stop = json.loads(execution.check_readiness(1, 100.489).stop_message)
        self.assertTrue(stop['stop'])
        self.assertEqual(stop['sequence'], 778)
        self.assertFalse(execution.check_readiness(1, 100.5).is_ready)
        self.report(778, 100.562)
        self.assertEqual(execution.check_readiness(1, 100.562).confirmed_stop_position, (.03, 0, 3))

    def test_transformer_collapsed_piece_does_not_consume_sequence(self):
        stream = self.execution.stream
        start = (36.75374596731372, 94.36852399912269, 2.8)
        end = (36.75374659971175, 94.36852393265498, 2.8)
        with self.assertRaises(ValueError):
            stream.move(start, end, 1, 2., 100., dict(stamp=100., observation_stamp=100.))
        self.assertEqual(stream.sequence, 0)

    def test_dynamic_queue_uses_each_speed_and_requires_capability(self):
        execution = self.execution
        execution.check_readiness(1, 100.)
        self.report(1)
        execution.check_readiness(1, 100.)
        def move(start, end, speed):
            return execution.prepare_movement(
                start, (.03, 0., 3.), end, speed, 100., PathApproval(100., 100., 1),
                dynamic=True, steering=True)
        start, bend = (.03, 0., 3.), (.07, 0., 3.)
        with self.assertRaises(ValueError):
            move(start, bend, .5)
        self.report(1, shared_motion_v1=True)
        self.assertTrue(json.loads(move(start, bend, .5))['dynamic'])
        # 80 ms at .5 m/s leaves only 40 ms at the new speed.
        with self.assertRaises(InsufficientTrajectoryTime):
            move(bend, (.07, .10, 3.), 2.)
        move(bend, (.07, .08, 3.), 2.)
        self.assertAlmostEqual(sum(t for _, _, t in execution.queued_legs(start)), .12)
        self.report(3, 100.1, queued_segments=1, stopped=False, shared_motion_v1=True)
        self.assertAlmostEqual(execution.response_s, .1)
        with self.assertRaises(InsufficientTrajectoryTime):
            move((.07, .08, 3.), (.07, .15, 3.), 1.)

    def test_delayed_stop_recovers_only_after_fresh_feedback(self):
        execution = self.execution
        execution.check_readiness(1, 100.)
        self.report(1, 100.3)
        execution.check_readiness(1, 100.3)
        self.assertAlmostEqual(execution.response_time(100.3), .3)
        self.report(1, 100.2)  # reordering cannot retire the delay
        self.assertAlmostEqual(execution.response_time(100.3), .3)
        self.report(1, 100.55)
        self.assertAlmostEqual(execution.response_time(100.55), .08)

    def test_dynamic_stall_reduces_refill_after_confirmed_stop_then_recovers(self):
        execution = self.execution
        execution.dynamic = True
        self.report(0)
        self.report(0, 100.095)
        self.assertAlmostEqual(execution.response_time(100.095), .115)
        self.report(0, 100.25)
        self.assertAlmostEqual(execution.response_time(100.25), .12)
        execution.request_stop(1, 100.25, force=True)
        self.report(1, 100.26)
        self.assertIsNotNone(execution.check_readiness(1, 100.26).confirmed_stop_position)
        self.assertAlmostEqual(execution.refill_duration(100.26, (.03, 0., 3.), True), .08)
        for i in range(1, 31):
            self.report(1, 100.26 + i * .02)
        self.assertAlmostEqual(execution.response_time(100.86), .08)

    def test_dynamic_queue_stops_before_stale_feedback_or_head_expiry(self):
        for age, deadline in ((.065, .2), (.01, .025)):
            with self.subTest(age=age):
                execution = self.execution
                execution.reset(1)
                execution.stream.sequence = 2
                execution.stream.in_motion = True
                execution.needs_confirmed_stop = False
                execution.dynamic = True
                execution.steering_queue = [QueuedPiece(2, (.27, 0., 3.), 100 + deadline, 2., 100.)]
                self.report(2, stopped=False, queued_segments=1)
                stop = execution.check_readiness(1, 100 + age)
                self.assertTrue(json.loads(stop.stop_message)['stop'])
                self.assertFalse(execution.check_readiness(1, 100.1).is_ready)
                self.report(3, 100.12)
                self.assertIsNotNone(execution.check_readiness(1, 100.12).confirmed_stop_position)

    def test_invalid_speed_is_rejected_before_execution_time_division(self):
        for speed in (0, -1, float('nan'), float('inf')):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                self.execution.prepare_movement(
                    (0, 0, 3), (0, 0, 3), (.1, 0, 3), speed, 100, PathApproval(100, 100, 1))

    def test_positioning_uses_request_deadline_without_a_planner_approval(self):
        from drone_sorting.interfaces.movement_request import MovementRequest
        self.start_moving()
        request = MovementRequest("POSITION", (.1, 0, 3), 1, 100, reset_sequence=1)
        packet = json.loads(self.execution.prepare_positioning(
            (.05, 0, 3), (.05, 0, 3), (.1, 0, 3), 1, 100.35, request))
        self.assertFalse(packet["restart"])
        self.assertLessEqual(packet["expires_ms"] - packet["issued_ms"], 150)
        with self.assertRaises(InsufficientTrajectoryTime):
            self.execution.prepare_positioning(
                (.1, 0, 3), (.05, 0, 3), (.15, 0, 3), 1, 100.4, request)
        with self.assertRaises(ValueError):
            self.execution.prepare_positioning(
                (.1, 0, 3), (.1, 0, 3), (.15, 0, 3), 1, 100.501, request)

    def test_travel_or_previous_run_request_cannot_authorize_positioning(self):
        from drone_sorting.interfaces.movement_request import MovementRequest
        self.execution.reset(2)
        for mode, epoch in (("TRAVEL", 2), ("POSITION", 1)):
            with self.subTest(mode=mode, epoch=epoch), self.assertRaises(ValueError):
                self.execution.prepare_positioning(
                    (0, 0, 3), (0, 0, 3), (.1, 0, 3), 1, 100,
                    MovementRequest(mode, (.1, 0, 3), 1, 100, reset_sequence=epoch))


if __name__ == "__main__":
    unittest.main()
