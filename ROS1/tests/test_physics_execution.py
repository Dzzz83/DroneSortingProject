"""Freshness, source ownership and measured STOP handshake without a ROS master."""

import json
import unittest

from drone_sorting.control.physics_execution import FlightRequest, PhysicsExecution


def vector(x=0, y=0, z=0):
    return dict(x=x, y=y, z=z)


def request(now=100, mode="VELOCITY", **changes):
    data = dict(schema_version=1, issued_utc_s=now, mode=mode, target=vector(-200, -200, 10),
                velocity=vector(.5), heading=vector(0, -1))
    data.update(changes)
    return json.dumps(data)


def state(now=100, **changes):
    data = dict(schema_version=1, unity_session_id="fixture", reset_sequence=0,
                stamp_utc_s=now, position=vector(-200, -200, 10), linear_velocity=vector(),
                angular_velocity=vector(), accepted_sequence=0, stop_sequence=0,
                stopped=False, state="INITIALIZING")
    data.update(changes)
    return json.dumps(data)


class PhysicsExecutionTests(unittest.TestCase):
    def ready(self):
        execution = PhysicsExecution()
        execution.receive_state(state(), 100)
        command = json.loads(execution.next_command(100))
        self.assertEqual(command["mode"], "HOLD")
        execution.receive_state(state(100.01, stopped=True, state="HOVER_READY",
                                      stop_sequence=command["stop_sequence"]), 100.01)
        return execution, command

    def test_no_feedback_never_commands(self):
        execution = PhysicsExecution()
        execution.receive_request(request(), 100)
        self.assertIsNone(execution.next_command(100))

    def test_matching_stop_required_before_first_travel(self):
        execution = PhysicsExecution()
        execution.receive_state(state(), 100)
        execution.receive_request(request(), 100)
        hold = json.loads(execution.next_command(100))
        execution.receive_state(state(100.01, stopped=True, state="HOVER_READY", stop_sequence=999), 100.01)
        self.assertEqual(json.loads(execution.next_command(100.01))["mode"], "HOLD")
        execution.receive_state(state(100.02, stopped=True, state="HOVER_READY", stop_sequence=hold["stop_sequence"]), 100.02)
        move = json.loads(execution.next_command(100.02))
        self.assertEqual(move["mode"], "VELOCITY")
        self.assertEqual(move["restart_stop_sequence"], hold["stop_sequence"])
        self.assertAlmostEqual(move["expires_utc_s"] - move["issued_utc_s"], .2)

    def test_source_loss_and_recovery_require_a_new_stop(self):
        execution, initial = self.ready()
        execution.receive_request(request(100.02), 100.02)
        self.assertEqual(json.loads(execution.next_command(100.02))["mode"], "VELOCITY")
        execution.receive_state(state(100.4, state="TRACKING"), 100.4)
        hold = json.loads(execution.next_command(100.6))
        self.assertEqual(hold["mode"], "HOLD")
        self.assertNotEqual(hold["stop_sequence"], initial["stop_sequence"])
        execution.receive_request(request(100.61), 100.61)
        self.assertEqual(json.loads(execution.next_command(100.61))["mode"], "HOLD")

    def test_feedback_loss_sends_nothing_and_requires_new_handshake(self):
        execution, _ = self.ready()
        execution.receive_request(request(100.02), 100.02)
        execution.next_command(100.02)
        self.assertIsNone(execution.next_command(100.6))
        execution.receive_state(state(100.61, state="BRAKING"), 100.61)
        execution.receive_request(request(100.61), 100.61)
        self.assertEqual(json.loads(execution.next_command(100.61))["mode"], "HOLD")

    def test_reset_discards_old_requests_and_identity(self):
        execution, _ = self.ready()
        execution.receive_request(request(100.02), 100.02)
        execution.receive_state(state(100.03, reset_sequence=1), 100.03)
        command = json.loads(execution.next_command(100.03))
        self.assertEqual(command["reset_sequence"], 1)
        self.assertEqual(command["mode"], "HOLD")
        self.assertIsNone(execution.request)

    def test_local_expiry_requires_new_handshake_even_when_braking_was_missed(self):
        for physical_state in ("BRAKING", "HOVER_READY"):
            with self.subTest(physical_state=physical_state):
                execution, initial = self.ready()
                execution.receive_request(request(100.02), 100.02)
                move = json.loads(execution.next_command(100.02))
                execution.receive_state(state(103, state=physical_state,
                    stopped=physical_state == "HOVER_READY", accepted_sequence=move["sequence"],
                    stop_sequence=move["sequence"]), 103)
                execution.receive_request(request(103), 103)
                hold = json.loads(execution.next_command(103))
                self.assertEqual(hold["mode"], "HOLD")
                self.assertNotEqual(hold["stop_sequence"], initial["stop_sequence"])
                self.assertNotEqual(hold["stop_sequence"], move["sequence"])
                execution.receive_state(state(103.01, state="HOVER_READY", stopped=True,
                    accepted_sequence=hold["sequence"], stop_sequence=hold["stop_sequence"]), 103.01)
                restarted = json.loads(execution.next_command(103.01))
                self.assertEqual(restarted["mode"], "VELOCITY")
                self.assertEqual(restarted["restart_stop_sequence"], hold["stop_sequence"])

    def test_reordered_requests_cannot_cancel_new_travel(self):
        execution, _ = self.ready()
        execution.receive_request(request(100.2), 100.2)
        execution.receive_request(request(100.1, mode="HOLD"), 100.2)
        execution.receive_request(request(99, mode="HOLD"), 100.2)
        self.assertEqual(json.loads(execution.next_command(100.2))["mode"], "VELOCITY")

    def test_ros_restart_continues_observed_sequence_and_detects_other_publisher(self):
        execution = PhysicsExecution()
        execution.receive_state(state(accepted_sequence=100), 100)
        self.assertEqual(json.loads(execution.next_command(100))["sequence"], 101)
        execution.receive_state(state(100.1, accepted_sequence=102), 100.1)
        self.assertEqual(execution.failure, "unexpected_command_publisher")

    def test_fresh_continuous_travel_does_not_start_a_stop_timeout(self):
        execution, initial = self.ready()
        for tick in range(1, 81):
            now = 100.01 + tick * .1
            execution.receive_request(request(now), now)
            command = json.loads(execution.next_command(now))
            self.assertEqual(command["mode"], "VELOCITY")
            execution.receive_state(state(now + .001, state="TRACKING", accepted_sequence=command["sequence"],
                                          stop_sequence=initial["stop_sequence"]), now + .001)
        self.assertIsNone(execution.failure)

    def test_invalid_current_request_still_brakes_if_replaced_before_update(self):
        execution, _ = self.ready()
        execution.receive_request(request(100.02), 100.02)
        execution.next_command(100.02)
        execution.receive_request(request(100.03, heading=vector()), 100.03)
        execution.receive_request(request(100.04), 100.04)
        self.assertEqual(json.loads(execution.next_command(100.04))["mode"], "HOLD")

    def test_two_sources_latch_failure_until_reset(self):
        execution, _ = self.ready()
        execution.receive_request(request(100.1), 100.1, "first")
        execution.receive_request(request(100.2), 100.2, "second")
        self.assertEqual(execution.failure, "multiple_request_sources")
        self.assertEqual(json.loads(execution.next_command(100.2))["mode"], "HOLD")

    def test_false_stopped_feedback_cannot_authorize_travel(self):
        execution = PhysicsExecution()
        execution.receive_state(state(), 100)
        command = json.loads(execution.next_command(100))
        execution.receive_state(state(100.1, stopped=True, state="HOVER_READY", stop_sequence=command["stop_sequence"],
                                      linear_velocity=vector(.1)), 100.1)
        execution.receive_request(request(100.1), 100.1)
        self.assertEqual(json.loads(execution.next_command(100.1))["mode"], "HOLD")

    def test_wall_stop_timeout_and_fault_never_restart(self):
        execution = PhysicsExecution()
        execution.receive_state(state(), 100)
        execution.next_command(100)
        execution.receive_state(state(105.01, state="BRAKING"), 105.01)
        execution.receive_request(request(105.01), 105.01)
        self.assertEqual(json.loads(execution.next_command(105.01))["mode"], "HOLD")
        self.assertEqual(execution.failure, "stop_timeout")

    def test_invalid_boundary_inputs(self):
        for changes in (dict(issued_utc_s=99.49), dict(issued_utc_s=100.001), dict(schema_version=True),
                        dict(heading=vector(1, 1)), dict(heading=vector(0, 0, 1)),
                        dict(velocity=vector(2.001)), dict(velocity=vector(0, 0, .501)),
                        dict(target=vector(float("nan"))), dict(target=vector(2 ** 2000)),
                        dict(target=vector(True)), dict(mode="DISARM")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                FlightRequest.decode(request(**changes), 100)
        FlightRequest.decode(request(velocity=vector(2, 0, .5)), 100)


if __name__ == "__main__":
    unittest.main()
