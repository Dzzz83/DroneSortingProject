#!/usr/bin/env python3
"""Bounded bench intent source. Never publishes actuator or Unity movement commands."""

import json
import math
import time
from typing import Dict

import rospy
from std_msgs.msg import String

from drone_sorting.interfaces import ros_topics
from drone_sorting.control.physics_execution import FlightRequest


def finite_number(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name + " must be a finite number")
    try:
        number = float(value)
    except OverflowError as error:
        raise ValueError(name + " must be a finite number") from error
    if not math.isfinite(number):
        raise ValueError(name + " must be a finite number")
    return number


def coordinate_vector(value: object, name: str) -> Dict[str, float]:
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(name + " must contain exactly three ROS coordinates")
    return {axis: finite_number(component, name) for axis, component in zip(("x", "y", "z"), value)}


def main():
    rospy.init_node("physics_demo")
    mode = rospy.get_param("~mode", "HOLD")
    if not isinstance(mode, str) or mode not in ("HOLD", "POSITION", "VELOCITY", "YAW"):
        raise ValueError("mode must be HOLD, POSITION, VELOCITY or YAW")
    target = coordinate_vector(rospy.get_param("~target", [-200.0, -200.0, 10.0]), "target")
    velocity = coordinate_vector(rospy.get_param("~velocity", [0.0, 0.0, 0.0]), "velocity")
    heading = coordinate_vector(rospy.get_param("~heading", [0.0, -1.0, 0.0]), "heading")
    duration = finite_number(rospy.get_param("~duration", 10.0), "duration")
    if not 0 < duration <= 30:
        raise ValueError("duration must be in (0,30] wall seconds")
    # Validate the complete contract before creating a publisher or starting its timer.
    issued = time.time()
    initial = dict(schema_version=1, issued_utc_s=issued, mode=mode,
                   target=target, velocity=velocity, heading=heading)
    FlightRequest.decode(json.dumps(initial, allow_nan=False), issued)
    publisher = rospy.Publisher(ros_topics.FLIGHT_REQUEST, String, queue_size=1)
    started = time.monotonic()
    while not rospy.is_shutdown():
        issued = time.time()
        data = dict(schema_version=1, issued_utc_s=issued,
                    mode=mode if time.monotonic() - started <= duration else "HOLD",
                    target=target, velocity=velocity, heading=heading)
        payload = json.dumps(data, allow_nan=False)
        FlightRequest.decode(payload, issued)
        publisher.publish(String(data=payload))
        time.sleep(.05)


if __name__ == "__main__":
    main()
