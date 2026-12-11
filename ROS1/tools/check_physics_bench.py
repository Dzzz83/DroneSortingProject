#!/usr/bin/env python3
"""Bounded live ROS bench checks. Publishes intent/reset, never Unity flight commands."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import threading
import time
import xmlrpc.client

import rosgraph
import rosnode
import rospy
from std_msgs.msg import String

from drone_sorting.control.physics_execution import FlightRequest
from drone_sorting.interfaces import ros_topics as topics


def coordinates(value):
    return [value[axis] for axis in ("x", "y", "z")]


def heading_error(state, heading):
    # ROS body +X is forward; orientation maps body axes into ROS world axes.
    q = state["orientation"]
    x, y, z, w = (q[axis] for axis in ("x", "y", "z", "w"))
    forward = [1 - 2 * (y*y + z*z), 2 * (x*y + w*z), 2 * (x*z - w*y)]
    dot = sum(a*b for a, b in zip(forward, heading))
    return math.degrees(math.acos(max(-1, min(1, dot))))


class BenchCheck:
    def __init__(self, output):
        self.output = output
        self.lock = threading.Lock()
        self.state = None
        self.received = 0.0
        self.closed = False
        self.results = []
        self.owns_bench = False
        self.mode = "HOLD"
        self.target = [-200.0, -200.0, 10.0]
        self.velocity = [0.0, 0.0, 0.0]
        self.heading = [0.0, -1.0, 0.0]
        self.trace = (output / "ros-feedback.jsonl").open("x")
        self.publisher = rospy.Publisher(topics.FLIGHT_REQUEST, String, queue_size=1)
        self.reset = rospy.Publisher(topics.COURSE_RESET, String, queue_size=1)
        self.subscriber = rospy.Subscriber(topics.FLIGHT_STATE, String, self.receive, queue_size=20)

    def receive(self, message):
        state = json.loads(message.data)
        now = time.time()
        with self.lock:
            if self.closed:
                return
            self.state = state
            self.received = now
            self.trace.write(json.dumps(dict(received_utc_s=now, state=state)) + "\n")
            self.trace.flush()

    def sample(self):
        with self.lock:
            state, received = self.state, self.received
        if state is None or not 0 <= time.time() - state["stamp_utc_s"] <= .5:
            raise RuntimeError("Missing/stale physical feedback")
        if time.time() - received > .5 or state["state"] == "FAULT":
            raise RuntimeError("Physical feedback fault: " + state.get("reason", "unknown"))
        return state

    def publish(self):
        issued = time.time()
        data = dict(schema_version=1, issued_utc_s=issued, mode=self.mode,
                    target=dict(zip(("x", "y", "z"), self.target)),
                    velocity=dict(zip(("x", "y", "z"), self.velocity)),
                    heading=dict(zip(("x", "y", "z"), self.heading)))
        payload = json.dumps(data, allow_nan=False)
        FlightRequest.decode(payload, issued)
        self.publisher.publish(String(data=payload))

    def wait(self, name, predicate, timeout, publish=True):
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if publish:
                self.publish()
            state = self.sample()
            if predicate(state):
                result = dict(check=name, state=state)
                self.results.append(result)
                print("PASS " + name, flush=True)
                return state
            time.sleep(.05)
        raise RuntimeError("Timed out: " + name)

    def hold(self):
        self.mode = "HOLD"
        return self.wait("measured HOLD", lambda state: (
            state["stopped"] and state["stop_sequence"] > 0), 5)

    def travel(self, seconds=2):
        self.mode = "VELOCITY"
        self.velocity = [.5, 0, 0]
        started = time.monotonic()
        origin = coordinates(self.sample()["position"])
        self.wait("velocity tracking", lambda state: (
            time.monotonic() - started >= seconds
            and coordinates(state["position"])[0] - origin[0] > .2), seconds + 5)

    def graph_check(self):
        master = rosgraph.Master(rospy.get_name())
        publishers, _, _ = master.getSystemState()
        owners = dict(publishers)
        if owners.get(topics.FLIGHT_COMMAND) != ["/motion_controller"]:
            raise RuntimeError("Unexpected flight-command publishers: " + str(owners.get(topics.FLIGHT_COMMAND)))
        if owners.get(topics.FLIGHT_REQUEST) != [rospy.get_name()]:
            raise RuntimeError("Competing bench intent source")
        if rospy.get_param("/motion_controller/flight_profile") != "physics_bench":
            raise RuntimeError("Controller is not the isolated physics profile")
        self.owns_bench = True
        self.results.append(dict(check="single source/controller", publishers=publishers))

    def run(self):
        deadline = time.monotonic() + 90
        ready_path = self.output / "unity-ready"
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                state = self.state
            if ready_path.exists() and state is not None and 0 <= time.time() - state["stamp_utc_s"] <= .5:
                if ready_path.read_text().strip() != state["unity_session_id"]:
                    raise RuntimeError("Unity observer and ROS feedback belong to different sessions")
                break
            if (self.output / "unity-observer.txt").exists():
                raise RuntimeError("Unity observer ended before readiness")
            time.sleep(.1)
        else:
            if rospy.is_shutdown():
                raise RuntimeError("Unity observer readiness interrupted by ROS shutdown")
            raise RuntimeError("Timed out waiting for matching Unity observer readiness")
        self.graph_check()
        self.hold()
        origin = coordinates(self.sample()["position"])
        simulation_start = self.sample()["simulation_time_s"]

        def hover(state):
            if math.dist(coordinates(state["position"]), origin) > .1 or heading_error(state, self.heading) > 2:
                raise RuntimeError("Hover position/heading limit exceeded")
            return state["simulation_time_s"] - simulation_start >= 20

        self.wait("20 simulated seconds hover", hover, 30)
        self.target = [origin[0] + 5, origin[1], origin[2]]
        self.mode = "POSITION"
        settled_since = None

        def arrived(state):
            nonlocal settled_since
            close = math.dist(coordinates(state["position"]), self.target) <= .1
            slow = math.dist(coordinates(state["linear_velocity"]), [0, 0, 0]) < .05
            if close and slow:
                if settled_since is None:
                    settled_since = state["simulation_time_s"]
            else:
                settled_since = None
            return settled_since is not None and state["simulation_time_s"] - settled_since >= .5

        self.wait("5 m position step", arrived, 20)
        self.hold()
        self.heading = [1, 0, 0]
        self.mode = "YAW"
        settled_since = None

        def yaw_arrived(state):
            nonlocal settled_since
            aligned = heading_error(state, self.heading) < 2
            slow = math.dist(coordinates(state["angular_velocity"]), [0, 0, 0]) <= math.radians(2)
            if aligned and slow:
                if settled_since is None:
                    settled_since = state["simulation_time_s"]
            else:
                settled_since = None
            return settled_since is not None and state["simulation_time_s"] - settled_since >= .5

        self.wait("90 degree settled physical yaw", yaw_arrived, 5)
        self.hold()
        self.travel()
        # Silence only this intent publisher; MotionController must request a new stop.
        self.wait("intent-source loss brakes", lambda state: state["stopped"], 5, publish=False)
        self.hold()
        self.travel()
        # Pause only the bench controller owned by this isolated graph; always resume it.
        master = rosgraph.Master(rospy.get_name())
        uri = rosnode.get_api_uri(master, "/motion_controller")
        code, _, pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
        if code != 1 or not isinstance(pid, int) or pid <= 1:
            raise RuntimeError("Cannot identify bench controller for command-loss check")
        os.kill(pid, signal.SIGSTOP)
        try:
            self.wait("command expiry brakes locally", lambda state: (
                state["stopped"] and state["reason"] == "command_expired"), 5, publish=False)
        finally:
            os.kill(pid, signal.SIGCONT)
        self.hold()
        self.travel()
        before_reset = self.sample()["reset_sequence"]
        self.reset.publish(String(data="RESET"))
        self.mode = "HOLD"
        state = self.wait("moving reset invalidates commands", lambda item: (
            item["reset_sequence"] == before_reset + 1 and item["stopped"]
            and math.dist(coordinates(item["position"]), [-200, -200, 10]) < .1), 8)
        self.heading = [0, -1, 0]
        self.target = coordinates(state["position"])
        self.hold()

    def close(self):
        self.subscriber.unregister()
        with self.lock:
            self.closed = True
            self.trace.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rospy.init_node("physics_bench_checks")
    checker = BenchCheck(args.output)
    result = dict(passed=False, error="interrupted", checks=checker.results)
    try:
        checker.run()
        result = dict(passed=True, checks=checker.results)
    except Exception as error:
        result = dict(passed=False, error=str(error), checks=checker.results)
        raise
    finally:
        if not result["passed"] and checker.owns_bench:
            # Completion tells the independent observer to inspect the final stop.
            # Request it first, while retaining the original failed outcome.
            try:
                checker.hold()
                result["failure_shutdown"] = "measured HOLD"
            except Exception as stop_error:
                result["failure_shutdown_error"] = str(stop_error)
        checker.close()
        (args.output / "ros-checks.json").write_text(json.dumps(result, indent=2) + "\n")
        (args.output / "ros-checks.done").write_text("complete\n")


if __name__ == "__main__":
    main()
