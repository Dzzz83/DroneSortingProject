"""ROS transport for the full camera-guided warehouse delivery mission."""

import json
import math
import threading

import rospy
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import Float32, String

from drone_sorting.interfaces import ros_topics
from drone_sorting.mission.delivery_guidance import DeliveryGuidance
from drone_sorting.mission.physical_delivery import CourseFeedback, DeliveryPhase, PhysicalDelivery
from drone_sorting.mission.mission_settings import (
    _load_pickup_settings, _load_delivery_settings, _load_access_settings,
    _read_float_parameter,
)
from drone_sorting.interfaces.movement_request import MovementRequest
from drone_sorting.interfaces.run_observation import RunObservation


def horizontal_heading(position, target):
    """Return a unit direction in ROS X/Y; vertical or zero travel has no heading."""
    delta_x = target[0] - position[0]
    delta_y = target[1] - position[1]
    horizontal_distance = math.hypot(delta_x, delta_y)
    if horizontal_distance > 0:
        return Vector3(delta_x / horizontal_distance, delta_y / horizontal_distance, 0)
    return Vector3(0, 0, 0)


class DeliveryMission:
    def __init__(self):
        stop_after_pickup = rospy.get_param("~stop_after_pickup", False)
        if not isinstance(stop_after_pickup, bool):
            raise ValueError("~stop_after_pickup must be true or false")
        navigate_after_pickup = rospy.get_param("~navigate_after_pickup", False)
        if not isinstance(navigate_after_pickup, bool):
            raise ValueError("~navigate_after_pickup must be true or false")
        self.require_delivery_confirmation = rospy.get_param("~require_delivery_confirmation", False)
        if type(self.require_delivery_confirmation) is not bool:
            raise ValueError("~require_delivery_confirmation must be true or false")
        if self.require_delivery_confirmation and (stop_after_pickup or navigate_after_pickup):
            raise ValueError("Delivery confirmation requires the full ordinary delivery sequence")
        delivery_confirmation_timeout = _read_float_parameter(
            "delivery_confirmation_timeout", 10.0, positive=True)
        delivery_settings = _load_delivery_settings()
        self.guidance = DeliveryGuidance(
            pickup_settings=_load_pickup_settings(),
            delivery_settings=delivery_settings,
            access_settings=_load_access_settings(),
            stop_after_pickup=stop_after_pickup,
            navigate_after_pickup=navigate_after_pickup,
            require_delivery_confirmation=self.require_delivery_confirmation,
            delivery_confirmation_timeout=delivery_confirmation_timeout,
        )
        self.navigation = self.guidance.navigation
        self.run_observation = RunObservation("delivery", (
            delivery_settings.dropoff_x, delivery_settings.dropoff_y, delivery_settings.carry_height),
            avoidance_mode=rospy.get_param("~avoidance_mode", None))
        self.physical = PhysicalDelivery()
        self.lock = threading.Lock()
        self.position = None
        self.position_received_time = None
        self.position_timeout = 0.5
        self.last_action = ""
        self.last_phase = None
        self.go_to_pickup_published = False
        self.go_to_dropoff_published = False
        self.target = rospy.Publisher(ros_topics.TARGET_POSITION, Point, queue_size=1)
        self.heading = rospy.Publisher(ros_topics.TRAVEL_HEADING, Vector3, queue_size=1)
        self.speed = rospy.Publisher(ros_topics.COMMAND_SPEED, Float32, queue_size=1)
        self.action = rospy.Publisher(ros_topics.PACKAGE_ACTION, String, queue_size=1, latch=True)
        self.state = rospy.Publisher(ros_topics.MISSION_STATE, String, queue_size=1, latch=True)
        self.movement = rospy.Publisher(ros_topics.MOVEMENT_REQUEST, String, queue_size=1)
        self.status = rospy.Publisher(ros_topics.PICKUP_TRIAL_STATUS, String, queue_size=1)
        rospy.Subscriber(ros_topics.CURRENT_POSITION, Point, self.receive_position, queue_size=1)
        rospy.Subscriber(ros_topics.PACKAGE_CANDIDATES, String, self.receive_candidates, queue_size=1)
        rospy.Subscriber(ros_topics.PACKAGE_ACTION_STATUS, String, self.receive_status, queue_size=1)
        rospy.Subscriber(ros_topics.COURSE_OBSERVATIONS, String, self.receive_course, queue_size=1)
        self.action.publish(String(data=""))
        self.state.publish(String(data="IDLE"))

    def receive_position(self, message):
        position = (message.x, message.y, message.z)
        if not all(math.isfinite(value) for value in position):
            return
        with self.lock:
            self.position = position
            self.position_received_time = rospy.get_time()
            if self.navigation is not None:
                self.navigation.receive_position(position, self.position_received_time)

    def receive_course(self, message):
        with self.lock:
            navigation = self.navigation
            try:
                data = json.loads(message.data)
                feedback = CourseFeedback.decode(data, require_confirmation=self.require_delivery_confirmation)
                sequence = feedback.reset_sequence
            except (ValueError, TypeError, KeyError):
                if self.require_delivery_confirmation:
                    failure = self.physical.invalidate_feedback()
                    if failure:
                        self.guidance.fail(failure)
                return
            now = rospy.get_time()
            self.run_observation.bind(data)
            previous_sequence = self.physical.course_run_number
            failure = self.physical.receive_course(
                feedback, now, self.phase_snapshot(), require_confirmation=self.require_delivery_confirmation)
            if navigation is not None:
                navigation.receive_course(sequence, data.get("collision_observed") is True, now)
            if previous_sequence is not None and previous_sequence != sequence:
                self.physical.startup_ready_since = None
                # Reset releases the package. Never resume travel with an old pickup result.
                if not self.require_delivery_confirmation:
                    self.position = None
                self.position_received_time = None
                if not self.require_delivery_confirmation or self.physical.mission_started:
                    self.guidance.fail("course_reset_during_mission")
            elif navigation is not None and navigation.has_collision:
                self.guidance.fail("contact_detected")
            if failure:
                self.guidance.fail(failure)

    def receive_candidates(self, message):
        with self.lock:
            try:
                self.guidance.observe(json.loads(message.data), rospy.get_time())
            except (ValueError, TypeError, KeyError, AttributeError):
                self.guidance.invalidate_observation()

    def receive_status(self, message):
        with self.lock:
            status, now = message.data.strip().upper(), rospy.get_time()
            if (self.require_delivery_confirmation
                    and not self.physical.accept_status(status, now, self.phase_snapshot())):
                return
            self.guidance.acknowledge(status, now)

    def report_phase(self, phase, reason):
        if phase == self.last_phase:
            return

        rospy.loginfo("Camera pickup phase: %s (%s)", phase, reason or "")
        if phase in ("ASCEND_TO_OBSERVATION", "GO_TO_OBSERVATION", "APPROACH"):
            # Access and visual approach both belong to GO_TO_PICKUP.
            if not self.go_to_pickup_published:
                self.state.publish(String(data="GO_TO_PICKUP"))
                self.go_to_pickup_published = True
        elif phase == "WAIT_FOR_PICKUP":
            self.state.publish(String(data="WAIT_FOR_PICKUP"))
        elif phase in ("CARRY_ASCEND", "CARRY", "NAVIGATE_TO_DROPOFF"):
            if not self.go_to_dropoff_published:
                self.state.publish(String(data="GO_TO_DROPOFF"))
                self.go_to_dropoff_published = True
        elif phase == "WAIT_FOR_DROP":
            self.state.publish(String(data="WAIT_FOR_DROP"))
        elif phase == "COMPLETE":
            self.state.publish(String(data="COMPLETE"))
        elif phase == "FAILED":
            self.state.publish(String(data="FAILED"))
        self.last_phase = phase

    def publish_command(self, command, position, center, now):
        request = MovementRequest(
            command["movement"], tuple(command["target"]), command["speed"], now,
            command["requires_package"],
            command["reset_sequence"])
        self.movement.publish(String(data=request.encode()))
        self.speed.publish(Float32(data=command["speed"]))
        self.target.publish(Point(*command["target"]))

        heading = horizontal_heading(position, command["target"])
        self.heading.publish(heading)

        if command["action"] != self.last_action:
            self.action.publish(String(data=command["action"]))
            self.physical.action_published(command["action"], now)
            self.last_action = command["action"]

        status = {
            "phase": command["phase"],
            "reason": command["reason"],
            "center": center,
            "target": command["target"],
            "speed": command["speed"],
            "stamp": now,
            "run": self.run_observation.snapshot(
                self.guidance.stage,
                self.physical.mission_started if self.require_delivery_confirmation else True, now),
        }
        self.status.publish(String(data=json.dumps(status, allow_nan=False)))

    def select_command(self, position, now):
        """Validate live combined-mission feedback, then delegate mission sequencing."""
        if self.require_delivery_confirmation:
            return self._select_confirmed_delivery_command(position, now)
        if (self.navigation is not None
                and self.guidance.stage in ("TRAVEL_TO_DROPOFF", "HOLD_AT_DROPOFF")
                and (not self.physical.package_attached or self.physical.package_received_time is None
                     or not 0 <= now - self.physical.package_received_time <= 0.5)):
            self.guidance.fail("attached_package_feedback_unavailable")
        # Snapshot the run alongside the command while the feedback lock is held.
        return dict(self.guidance.update_command(position, now), reset_sequence=self.physical.course_run_number)

    def _select_confirmed_delivery_command(self, position, now):
        guidance = self.guidance
        if guidance.stage in ("FAILED", "COMPLETE"):
            return dict(guidance.update_command(position, now), reset_sequence=self.physical.course_run_number)
        reason = self.physical.startup_reason(now, self.position_received_time, self.position_timeout)
        if reason:
            return {"target": position, "speed": 0.0, "action": "", "movement": "HOLD",
                    "requires_package": False, "phase": "WAITING_FOR_FRESH_TRIAL",
                    "reason": reason, "reset_sequence": self.physical.course_run_number}
        failure = self.physical.feedback_failure(now)
        if failure:
            guidance.fail(failure)
        failure, acknowledge = self.physical.pickup_decision(now, self.phase_snapshot())
        if failure:
            guidance.fail(failure)
        elif acknowledge:
            guidance.acknowledge("PICKUP_DONE", now)
        if self.physical.requires_attachment(self.phase_snapshot()) and not self.physical.package_attached:
            guidance.fail("attached_package_feedback_unavailable")
        command = guidance.update_command(position, now, delivery_confirmed=self.physical.delivery_confirmed)
        return dict(command, reset_sequence=self.physical.mission_course_run_number)

    def phase_snapshot(self):
        guidance = self.guidance
        return DeliveryPhase(guidance.stage, guidance.pickup.phase, guidance.dropoff.phase,
                             guidance.pickup.settings.pickup_timeout, guidance.delivery.drop_timeout)

    def run(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            command = None
            with self.lock:
                now = rospy.get_time()
                position = self.position
                position_received_time = self.position_received_time
                if position is not None:
                    is_guidance_finished = self.guidance.phase in ("FAILED", "COMPLETE")
                    fresh_position = (
                        position_received_time is not None
                        and 0 <= now - position_received_time <= self.position_timeout
                    )
                    needs_position = not is_guidance_finished or (
                        self.navigation is not None and self.guidance.stage != "FAILED"
                    )
                    if (needs_position and not fresh_position
                            and (not self.require_delivery_confirmation or self.physical.mission_started)):
                        self.guidance.fail("position_feedback_unavailable")
                    command = self.select_command(position, now)
                center = self.guidance.center
                if command is not None:
                    # Keep selection, action publication and request timestamps
                    # atomic with callbacks, including a physical reset at DROP.
                    self.report_phase(command["phase"], command["reason"])
                    self.publish_command(command, position, center, now)
            rate.sleep()
