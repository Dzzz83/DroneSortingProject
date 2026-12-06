"""ROS transport for the full camera-guided warehouse delivery mission."""

import json
import math
import threading

import rospy
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import Float32, String

from drone_sorting.interfaces import ros_topics
from drone_sorting.mission.delivery_guidance import (
    DeliveryGuidance,
    DeliverySettings,
    ObservationAccessSettings,
)
from drone_sorting.mission.pickup_guidance import PickupSettings
from drone_sorting.interfaces.movement_request import MovementRequest
from drone_sorting.interfaces.run_observation import RunObservation


def _read_float_parameter(name: str, default: float, *, positive: bool = False) -> float:
    value = rospy.get_param("~" + name, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("Parameter ~" + name + " must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Parameter ~" + name + " must be finite")
    if positive and number <= 0:
        raise ValueError("Parameter ~" + name + " must be positive")
    return number


def _read_positive_integer_parameter(name: str, default: int) -> int:
    value = rospy.get_param("~" + name, default)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError("Parameter ~" + name + " must be a positive integer")
    return value


def _load_pickup_settings() -> PickupSettings:
    defaults = PickupSettings()
    arrival_tolerance = _read_float_parameter("arrival_tolerance", defaults.arrival_tolerance, positive=True)
    return PickupSettings(
        mount_offset=_read_float_parameter("mount_offset", defaults.mount_offset, positive=True),
        approach_clearance=_read_float_parameter("approach_clearance", defaults.approach_clearance, positive=True),
        lift_clearance=_read_float_parameter("lift_clearance", defaults.lift_clearance, positive=True),
        arrival_tolerance=arrival_tolerance,
        grasp_tolerance=_read_float_parameter("grasp_tolerance", arrival_tolerance, positive=True),
        association_radius=_read_float_parameter("association_radius", defaults.association_radius, positive=True),
        stability_tolerance=_read_float_parameter("stability_tolerance", defaults.stability_tolerance, positive=True),
        required_observations=_read_positive_integer_parameter("required_observations", defaults.required_observations),
        maximum_age=_read_float_parameter("maximum_age", defaults.maximum_age, positive=True),
        observation_timeout=_read_float_parameter("observation_timeout", defaults.observation_timeout, positive=True),
        loss_timeout=_read_float_parameter("loss_timeout", defaults.loss_timeout, positive=True),
        phase_timeout=_read_float_parameter("phase_timeout", defaults.phase_timeout, positive=True),
        pickup_timeout=_read_float_parameter("pickup_timeout", defaults.pickup_timeout, positive=True),
        approach_speed=_read_float_parameter("approach_speed", defaults.approach_speed, positive=True),
        descent_speed=_read_float_parameter("descent_speed", defaults.descent_speed, positive=True),
        lift_speed=_read_float_parameter("lift_speed", defaults.lift_speed, positive=True),
    )


def _load_delivery_settings() -> DeliverySettings:
    defaults = DeliverySettings()
    return DeliverySettings(
        dropoff_x=_read_float_parameter("dropoff_x", defaults.dropoff_x),
        dropoff_y=_read_float_parameter("dropoff_y", defaults.dropoff_y),
        release_height=_read_float_parameter("release_height", defaults.release_height),
        carry_height=_read_float_parameter("carry_height", defaults.carry_height),
        carry_speed=_read_float_parameter("carry_speed", defaults.carry_speed),
        lowering_speed=_read_float_parameter("lowering_speed", defaults.lowering_speed),
        travel_timeout=_read_float_parameter("travel_timeout", defaults.travel_timeout),
        drop_timeout=_read_float_parameter("drop_timeout", defaults.drop_timeout),
        settle_time=_read_float_parameter("settle_time", defaults.settle_time),
    )


def _load_access_settings() -> ObservationAccessSettings:
    defaults = ObservationAccessSettings()
    return ObservationAccessSettings(
        observation_x=_read_float_parameter("observation_x", defaults.observation_x),
        observation_y=_read_float_parameter("observation_y", defaults.observation_y),
        observation_height=_read_float_parameter("observation_height", defaults.observation_height),
        access_speed=_read_float_parameter("access_speed", defaults.access_speed),
        access_timeout=_read_float_parameter("access_timeout", defaults.access_timeout),
        hover_time=_read_float_parameter("hover_time", defaults.hover_time),
    )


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
        self.course_run_number = None
        self.package_attached = False
        self.package_received_time = None
        self.course_received_time = None
        self.collision_observed = False
        self.delivered = False
        self.delivery_confirmed = False
        self.mission_started = False
        self.startup_ready_since = None
        self.mission_course_run_number = None
        self.rejected_course_run_number = None
        self.pickup_request_time = None
        self.pickup_acknowledged_time = None
        self.drop_request_time = None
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
                sequence = data["reset_sequence"]
                if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
                    raise ValueError("invalid reset sequence")
                if self.require_delivery_confirmation and any(
                        type(data.get(field)) is not bool
                        for field in ("package_attached", "delivered", "collision_observed")):
                    raise ValueError("invalid physical feedback")
            except (ValueError, TypeError, KeyError):
                if self.require_delivery_confirmation:
                    self.course_received_time = None
                    self.startup_ready_since = None
                    self.delivery_confirmed = False
                    if self.mission_started:
                        self.guidance.fail("course_feedback_unavailable")
                return
            now = rospy.get_time()
            self.run_observation.bind(data)
            previous_sequence = self.course_run_number
            self.course_run_number = sequence
            self.course_received_time = now
            if self.require_delivery_confirmation:
                if previous_sequence != sequence:
                    self.collision_observed = False
                self.collision_observed |= data["collision_observed"]
                self.delivered = data["delivered"]
                if not self.mission_started and (
                        data["package_attached"] or self.delivered or self.collision_observed):
                    self.rejected_course_run_number = sequence
                # This callback must follow our release publication; receipt time
                # alone can equal an earlier callback in the same ROS clock tick.
                self.delivery_confirmed = (
                    self.drop_request_time is not None
                    and now >= self.drop_request_time
                    and sequence == self.mission_course_run_number
                    and not data["package_attached"] and self.delivered)
            if navigation is not None:
                navigation.receive_course(sequence, data.get("collision_observed") is True, now)
            if previous_sequence is not None and previous_sequence != sequence:
                self.startup_ready_since = None
                # Reset releases the package. Never resume travel with an old pickup result.
                if not self.require_delivery_confirmation:
                    self.position = None
                self.position_received_time = None
                if not self.require_delivery_confirmation or self.mission_started:
                    self.guidance.fail("course_reset_during_mission")
            elif navigation is not None and navigation.has_collision:
                self.guidance.fail("contact_detected")
            if self.require_delivery_confirmation and self.mission_started and self.collision_observed:
                self.guidance.fail("contact_detected")
            attached = data.get("package_attached")
            self.package_attached = attached is True
            self.package_received_time = now if type(attached) is bool else None
            if (self.require_delivery_confirmation and self.mission_started
                    and self._requires_attachment() and not self.package_attached):
                self.guidance.fail("attached_package_feedback_unavailable")

    def receive_candidates(self, message):
        with self.lock:
            try:
                self.guidance.observe(json.loads(message.data), rospy.get_time())
            except (ValueError, TypeError, KeyError, AttributeError):
                self.guidance.invalidate_observation()

    def receive_status(self, message):
        with self.lock:
            status, now = message.data.strip().upper(), rospy.get_time()
            if self.require_delivery_confirmation:
                # Bare action statuses have no run or acquisition timestamp. Only
                # accept them in the requested phase with current same-run feedback.
                if (not self.mission_started or self.course_received_time is None
                        or not 0 <= now - self.course_received_time <= 0.5
                        or self.course_run_number != self.mission_course_run_number):
                    return
                if (status == "PICKUP_DONE" and self.guidance.stage == "PICKUP"
                        and self.guidance.pickup.phase == "WAIT_FOR_PICKUP"
                        and self.pickup_request_time is not None
                        and 0 <= now - self.pickup_request_time <= self.guidance.pickup.settings.pickup_timeout):
                    if self.pickup_acknowledged_time is None:
                        self.pickup_acknowledged_time = now
                    return
                if (status != "DROP_DONE" or self.guidance.stage != "DROPOFF"
                        or self.guidance.dropoff.phase != "WAIT_FOR_DROP"
                        or self.drop_request_time is None
                        or not 0 <= now - self.drop_request_time <= self.guidance.delivery.drop_timeout):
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
            if command["action"] == "PICKUP":
                self.pickup_request_time = now
            elif command["action"] == "DROP":
                self.drop_request_time = now
                self.delivery_confirmed = False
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
                self.mission_started if self.require_delivery_confirmation else True, now),
        }
        self.status.publish(String(data=json.dumps(status, allow_nan=False)))

    def select_command(self, position, now):
        """Validate live combined-mission feedback, then delegate mission sequencing."""
        if self.require_delivery_confirmation:
            return self._select_confirmed_delivery_command(position, now)
        if (self.navigation is not None
                and self.guidance.stage in ("TRAVEL_TO_DROPOFF", "HOLD_AT_DROPOFF")
                and (not self.package_attached or self.package_received_time is None
                     or not 0 <= now - self.package_received_time <= 0.5)):
            self.guidance.fail("attached_package_feedback_unavailable")
        # Snapshot the run alongside the command while the feedback lock is held.
        return dict(self.guidance.update_command(position, now), reset_sequence=self.course_run_number)

    def _select_confirmed_delivery_command(self, position, now):
        guidance = self.guidance
        if guidance.stage in ("FAILED", "COMPLETE"):
            return dict(guidance.update_command(position, now), reset_sequence=self.course_run_number)
        fresh_course = (self.course_received_time is not None
                        and 0 <= now - self.course_received_time <= 0.5)
        if not self.mission_started:
            fresh_position = (self.position_received_time is not None
                              and 0 <= now - self.position_received_time <= self.position_timeout)
            if not fresh_course or not fresh_position:
                reason = "awaiting_fresh_position_and_course"
            elif (self.package_attached or self.delivered or self.collision_observed
                  or self.course_run_number == self.rejected_course_run_number):
                self.rejected_course_run_number = self.course_run_number
                reason = "physical_reset_required"
            else:
                reason = None
            if reason:
                self.startup_ready_since = None
            else:
                # Initial Play/camera warmup can stall after the first feedback.
                # Hold until the streams stay fresh; active failures remain latched.
                if self.startup_ready_since is None:
                    self.startup_ready_since = now
                if now - self.startup_ready_since < 1.0:
                    reason = "awaiting_stable_startup_feedback"
            if reason:
                return {"target": position, "speed": 0.0, "action": "", "movement": "HOLD",
                        "requires_package": False, "phase": "WAITING_FOR_FRESH_TRIAL",
                        "reason": reason, "reset_sequence": self.course_run_number}
            self.mission_started = True
            self.mission_course_run_number = self.course_run_number

        if not fresh_course:
            guidance.fail("course_feedback_unavailable")
        elif self.course_run_number != self.mission_course_run_number:
            guidance.fail("course_reset_during_mission")
        elif self.collision_observed:
            guidance.fail("contact_detected")

        pickup = guidance.pickup
        if (guidance.stage == "PICKUP" and pickup.phase == "WAIT_FOR_PICKUP"
                and self.pickup_acknowledged_time is not None):
            if (self.pickup_request_time is None
                    or not 0 <= now - self.pickup_request_time <= pickup.settings.pickup_timeout):
                guidance.fail("pickup_attachment_timeout")
            elif self.package_attached:
                guidance.acknowledge("PICKUP_DONE", now)

        if self._requires_attachment() and not self.package_attached:
            guidance.fail("attached_package_feedback_unavailable")
        command = guidance.update_command(position, now, delivery_confirmed=self.delivery_confirmed)
        return dict(command, reset_sequence=self.mission_course_run_number)

    def _requires_attachment(self):
        """Release ends the attachment requirement; lowering still carries a load."""
        guidance = self.guidance
        return ((guidance.stage == "PICKUP" and guidance.pickup.phase in ("LIFT", "VERIFIED"))
                or guidance.stage == "TRAVEL_TO_DROPOFF"
                or (guidance.stage == "DROPOFF" and self.drop_request_time is None))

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
                            and (not self.require_delivery_confirmation or self.mission_started)):
                        self.guidance.fail("position_feedback_unavailable")
                    command = self.select_command(position, now)
                center = self.guidance.center
                if command is not None:
                    # Keep selection, action publication and request timestamps
                    # atomic with callbacks, including a physical reset at DROP.
                    self.report_phase(command["phase"], command["reason"])
                    self.publish_command(command, position, center, now)
            rate.sleep()
