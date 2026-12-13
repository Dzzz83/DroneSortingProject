"""ROS movement coordinator: receive feedback, select navigation, publish commands.

Start reading at _update_command(). PositionNavigation owns ordinary steps and
heuristic travel decisions; DepthNavigation supplies approved travel steps.
Precise positioning is explicitly requested. TrajectoryExecution owns stop/restart
and expiry rules. This node alone publishes movement.
"""

import json
import math
import time

import rospy
from geometry_msgs.msg import Point
from std_msgs.msg import Float32, Float32MultiArray, String

from drone_sorting.interfaces import ros_topics
from drone_sorting.control.approved_trajectory import InsufficientTrajectoryTime
from drone_sorting.control.axial_motion import stopping_speed
from drone_sorting.control.motion_settings import load_motion_settings
from drone_sorting.control.position_navigation import PositionNavigation
from drone_sorting.interfaces.movement_request import MovementRequest
from drone_sorting.control.trajectory_execution import TrajectoryExecution


class MotionController:
    POSITION_PROGRESS_DISTANCE = 0.002
    MOVEMENT_STALL_TIMEOUT = 0.25
    TARGET_CHANGE_TOLERANCE = 0.1
    COMMAND_LEAD_TOLERANCE = 1e-9

    def __init__(self):
        self.settings = load_motion_settings()
        self.surround = rospy.get_param("~surround_course", False) is True
        self.first_stop = rospy.get_param("~first_stop", False) is True
        self.trial_speed = 0.
        if self.first_stop and not (self.surround and self.settings.use_approved_trajectories):
            raise ValueError("First stop requires approved surround trajectories")
        self.speed = 0.0 if self.settings.enable_dynamic_speed else self.settings.maximum_speed
        self.current_position = None
        self.target_position = None
        self.command_position = None
        self.last_position_message_time = None
        self.last_detected_movement_time = None
        self.last_target_message_time = None
        self.last_speed_message_time = None
        self.obstacle_distances = None
        self.last_obstacle_message_time = None
        self.course_feedback = None
        self.movement_request = None
        self.active_request = None
        self.last_request_issued_time = -math.inf
        self.active_movement_mode = "TRAVEL"
        self.mode_change_started_time = None
        self.movement_failure_reason = None
        self.current_yaw = 0.0
        self.current_course_run_number = None
        self.status_log_interval = 0.5
        self.last_status_log_time = 0.0

        self.position_navigation = PositionNavigation(
            enable_heuristic=self.settings.avoidance_mode == "heuristic")
        self.trajectory_execution = (TrajectoryExecution()
                                     if self.settings.use_approved_trajectories else None)
        self.depth_navigation = None
        if self.settings.avoidance_mode == "depth":
            from drone_sorting.control.depth_navigation import DepthNavigation
            self.depth_navigation = DepthNavigation()

        self.command_publisher = rospy.Publisher(
            ros_topics.COMMAND_POSITION, Point,
            queue_size=1 if self.settings.enable_dynamic_speed else 10)
        self.trajectory_publisher = (rospy.Publisher(
            ros_topics.APPROVED_TRAJECTORY, String, queue_size=20)
            if self.trajectory_execution is not None else None)
        rospy.Subscriber(ros_topics.CURRENT_POSITION, Point, self._current_position_callback)
        rospy.Subscriber(ros_topics.TARGET_POSITION, Point, self._target_position_callback)
        if self.settings.use_movement_requests:
            rospy.Subscriber(ros_topics.MOVEMENT_REQUEST, String, self._movement_request_callback)
        rospy.Subscriber(ros_topics.OBSTACLE_DISTANCES, Float32MultiArray, self._obstacle_callback)
        if self.settings.require_course_feedback:
            rospy.Subscriber(ros_topics.COURSE_OBSERVATIONS, String, self._course_callback)
        if self.settings.enable_dynamic_speed:
            rospy.Subscriber(ros_topics.COMMAND_SPEED, Float32, self._speed_callback)
        if self.trajectory_execution is not None:
            rospy.Subscriber(ros_topics.TRAJECTORY_STATUS, String, self._trajectory_status_callback)
        rospy.loginfo("Motion Controller started (avoidance mode: %s)", self.settings.avoidance_mode)

    def run(self):
        rate = rospy.Rate(self.settings.update_rate)

        while not rospy.is_shutdown():
            self._update_command()
            rate.sleep()

    def _movement_request_callback(self, message):
        try:
            request = MovementRequest.decode(message.data, rospy.get_time(), self.settings.maximum_speed)
        except ValueError:
            self.movement_request = None
            return
        if request.issued_time < self.last_request_issued_time:
            return
        self.last_request_issued_time = request.issued_time
        self.movement_request = request

    def _apply_movement_request(self, now):
        """Accept one coherent instruction; status messages never select movement."""
        request = self.movement_request
        if (request is None or not 0 <= now - request.issued_time <= 0.5
                or self.movement_failure_reason is not None):
            self._stop_trajectory(now=now)
            return False
        navigation = self.depth_navigation
        if self.settings.require_course_feedback:
            course = self.course_feedback
            if (course is None or not 0 <= now - course["received_time"] <= 0.5
                    or request.reset_sequence != course["reset_sequence"]
                    or course["collision_observed"]
                    or (request.requires_package and not course["package_attached"])):
                return False
        if navigation is not None:
            if (request.reset_sequence != navigation.reset_sequence
                    or navigation.reset_sequence is None or navigation.contact_detected):
                self._stop_trajectory(now=now)
                return False
            if (navigation.course_received_time is None
                    or not 0 <= now - navigation.course_received_time <= 0.5):
                self._stop_trajectory(now=now)
                return False
            if request.requires_package and (
                    not navigation.package_attached or navigation.package_received_time is None
                    or not 0 <= now - navigation.package_received_time <= 0.5):
                self.movement_failure_reason = "attached_package_feedback_unavailable"
                rospy.logwarn("Movement stopped: %s", self.movement_failure_reason)
                self._stop_trajectory(now=now)
                return False
        self.active_request = request
        self.speed = request.speed
        self._set_target_position(Point(*request.target))
        self.last_target_message_time = request.issued_time
        self.last_speed_message_time = request.issued_time
        if request.mode == "HOLD" or request.speed == 0:
            self._stop_trajectory(now=now)
            return False
        if request.mode != self.active_movement_mode:
            if self.mode_change_started_time is None:
                self.mode_change_started_time = now
                self.position_navigation.reset()
                if navigation is not None:
                    navigation.discard_previous_path()
                self._stop_trajectory(force=True, now=now)
            if now - self.mode_change_started_time > 5.0:
                self.movement_failure_reason = "movement_change_stop_timeout"
                rospy.logwarn("Movement stopped: %s", self.movement_failure_reason)
                self._stop_trajectory(now=now)
                return False
            if not self._trajectory_ready(now):
                return False
            self.active_movement_mode = request.mode
            self.mode_change_started_time = None
        else:
            # A newer request may cancel a change while its STOP is pending.
            # Readiness still waits for that STOP, but no old change timer survives.
            self.mode_change_started_time = None
        return True

    def _current_position_callback(self, message):
        if not all(math.isfinite(value) for value in (message.x, message.y, message.z)):
            return
        received_at = rospy.get_time()
        if (self.current_position is None or math.dist(
                (message.x, message.y, message.z),
                (self.current_position.x, self.current_position.y, self.current_position.z)) > self.POSITION_PROGRESS_DISTANCE):
            self.last_detected_movement_time = received_at
        self.last_position_message_time = received_at
        self.current_position = Point(x=message.x, y=message.y, z=message.z)
        if self.command_position is None:
            self.command_position = Point(x=message.x, y=message.y, z=message.z)

    def _trajectory_status_callback(self, message):
        if self.trajectory_execution is not None:
            if self.first_stop:
                if self.depth_navigation is None or not self.depth_navigation.session:
                    return
                self.trajectory_execution.receive_status(message.data, rospy.get_time(),
                                                         session=self.depth_navigation.session)
            else:
                self.trajectory_execution.receive_status(message.data, rospy.get_time())

    def _trajectory_ready(self, now):
        execution = self.trajectory_execution
        if execution is None:
            return True
        navigation = self.depth_navigation
        if navigation is None:
            return False
        readiness = execution.check_readiness(navigation.reset_sequence, now)
        if readiness.stop_message is not None and self.trajectory_publisher is not None:
            self.trajectory_publisher.publish(String(data=readiness.stop_message))
        if readiness.confirmed_stop_position is not None:
            self.trial_speed = 0.
            self.command_position = Point(*readiness.confirmed_stop_position)
        return readiness.is_ready

    def _target_position_callback(self, message):
        if self.settings.use_movement_requests:
            return
        if not all(math.isfinite(value) for value in (message.x, message.y, message.z)):
            return

        self.last_target_message_time = rospy.get_time()
        self._set_target_position(Point(x=message.x, y=message.y, z=message.z))

    def _set_target_position(self, incoming_target):
        # Reset bypass memory on new target goal
        if self.target_position is None or (
            abs(self.target_position.x - incoming_target.x) > self.TARGET_CHANGE_TOLERANCE
            or abs(self.target_position.y - incoming_target.y) > self.TARGET_CHANGE_TOLERANCE
        ):
            self.position_navigation.reset()

        self.target_position = incoming_target

    def _obstacle_callback(self, message):
        distances = tuple(message.data[:7])
        if len(distances) != 7 or any(
                not math.isfinite(value) or (value < 0 and value != -1) for value in distances):
            self.last_obstacle_message_time = None
            return
        self.obstacle_distances = distances
        self.last_obstacle_message_time = rospy.get_time()

    def _course_callback(self, message):
        """Guard point-command delivery without starting a depth navigation stack."""
        try:
            data = json.loads(message.data)
            sequence = data["reset_sequence"]
            if type(sequence) is not int or sequence < 0 or any(
                    type(data.get(field)) is not bool
                    for field in ("collision_observed", "package_attached")):
                raise ValueError("invalid course feedback")
            self.course_feedback = dict(
                reset_sequence=sequence, collision_observed=data["collision_observed"],
                package_attached=data["package_attached"], received_time=rospy.get_time())
        except (ValueError, TypeError, KeyError):
            self.course_feedback = None

    def _speed_callback(self, message):
        if self.settings.use_movement_requests:
            return
        if not math.isfinite(message.data) or not 0 <= message.data <= self.settings.maximum_speed:
            self.speed = 0.0
            self.last_speed_message_time = None
            return
        self.speed = message.data
        self.last_speed_message_time = rospy.get_time()

    @staticmethod
    def _feedback_expired(received_time, timeout, now):
        return timeout > 0 and (received_time is None or not 0 <= now - received_time <= timeout)

    def _within_feedback_limit(self, point):
        reported_position = self.current_position
        if reported_position is None:
            return False
        lead = math.dist(
            (point.x, point.y, point.z),
            (reported_position.x, reported_position.y, reported_position.z),
        )
        return lead <= self.settings.maximum_command_lead + self.COMMAND_LEAD_TOLERANCE

    def _update_command(self):
        self._handle_course_reset()
        now = rospy.get_time()
        if self.settings.use_movement_requests and not self._apply_movement_request(now):
            self.position_navigation.heuristic_avoidance.pause_progress()
            return
        if not self._trajectory_ready(now):
            self.position_navigation.heuristic_avoidance.pause_progress()
            return
        if not self._can_update_movement(now):
            self.position_navigation.heuristic_avoidance.pause_progress()
            return
        self._observe_heuristic_progress(now)
        if not self._within_feedback_limit(self.command_position):
            self._wait_for_position_feedback(now, stop_if_stalled=self.trajectory_execution is not None)
            return
        if self.surround and (not self.first_stop or self.active_movement_mode != "TRAVEL"):
            # Exercise the mission and STOP handshake without authorizing positioning or travel.
            if self.depth_navigation is not None and self.target_position is not None:
                self.depth_navigation.goal_publisher.publish(self.target_position)
            return
        if self.active_movement_mode == "TRAVEL" and self.settings.avoidance_mode == "depth":
            self._update_depth_command(now)
        else:
            self._update_position_command()

    def _observe_heuristic_progress(self, now):
        avoidance = self.position_navigation.heuristic_avoidance
        physical = self.current_position
        target = self.target_position
        if (self.settings.avoidance_mode != "heuristic" or self.active_movement_mode != "TRAVEL"
                or physical is None or target is None
                or self._feedback_expired(self.last_position_message_time, 0.5, now)
                or self._feedback_expired(self.last_obstacle_message_time, 0.5, now)):
            avoidance.pause_progress()
            return
        previous_preference = avoidance.preferred_direction
        if self.position_navigation.observe_progress(
                (physical.x, physical.y, physical.z), (target.x, target.y, target.z), time.monotonic()):
            rospy.loginfo(
                "Heuristic recovery %s -> %s after %.1f s without 0.5 m progress; "
                "credited=%.3f m current=%.3f m position=(%.3f, %.3f, %.3f)",
                previous_preference, avoidance.preferred_direction, avoidance.last_switch_elapsed_seconds,
                avoidance.credited_distance, math.hypot(target.x - physical.x, target.y - physical.y),
                physical.x, physical.y, physical.z)

    def _handle_course_reset(self):
        navigation = self.depth_navigation
        if navigation is not None:
            course_run_number = navigation.reset_sequence
        elif self.course_feedback is not None:
            course_run_number = self.course_feedback["reset_sequence"]
        else:
            return
        if course_run_number is None or course_run_number == self.current_course_run_number:
            return
        # Initial feedback initializes the run; later resets invalidate all old commands.
        if self.current_course_run_number is not None:
            self.movement_request = None
            self.active_request = None
            self.last_request_issued_time = -math.inf
            self.mode_change_started_time = None
            self.position_navigation.reset()
            self.obstacle_distances = None
            self.last_obstacle_message_time = None
            self.command_position = None
            self.current_position = None
            self.last_position_message_time = None
            self.last_detected_movement_time = None
            self.target_position = None
            self.last_target_message_time = None
        self.current_course_run_number = course_run_number
        if self.trajectory_execution is not None:
            self.trajectory_execution.reset(course_run_number)

    def _can_update_movement(self, now):
        """Check feedback and command limits, requesting a stop or wait as needed."""
        if self.command_position is None or self.target_position is None or self.current_position is None:
            return False
        if (self._feedback_expired(self.last_position_message_time, self.settings.position_timeout, now)
                or self._feedback_expired(self.last_target_message_time, self.settings.target_timeout, now)):
            self._stop_trajectory(now=now)
            return False
        if self.settings.enable_dynamic_speed and (self.last_speed_message_time is None
                or self._feedback_expired(self.last_speed_message_time, self.settings.speed_timeout, now)):
            self._stop_trajectory(now=now)
            return False
        # Unity holds its last applied position. Do not publish lagging feedback
        # as a hold command, which could move the drone backward.
        if self.speed == 0:
            self._stop_trajectory(now=now)
            return False
        if (self.active_movement_mode == "TRAVEL" and self.settings.avoidance_mode == "heuristic"
                and self._feedback_expired(
                    self.last_obstacle_message_time, self.settings.obstacle_timeout, now)):
            self._log_status("HOLD: obstacle_feedback_unavailable")
            return False
        return True

    def _wait_for_position_feedback(self, now, *, stop_if_stalled):
        if (stop_if_stalled and self.last_detected_movement_time is not None
                and now - self.last_detected_movement_time > self.MOVEMENT_STALL_TIMEOUT):
            self._stop_trajectory(now=now)
        self._log_status("WAIT_FOR_FEEDBACK")

    def _update_position_command(self):
        command_position = self.command_position
        target_position = self.target_position
        if command_position is None or target_position is None:
            return
        movement = self.position_navigation.next_movement(
            (command_position.x, command_position.y, command_position.z),
            (target_position.x, target_position.y, target_position.z),
            self.obstacle_distances, self.speed / self.settings.update_rate,
            use_obstacle_avoidance=self.active_movement_mode == "TRAVEL",
        )
        next_position = Point(*movement.next_position)
        if not self._within_feedback_limit(next_position):
            self._wait_for_position_feedback(rospy.get_time(), stop_if_stalled=self.trajectory_execution is not None)
            return
        if self.trajectory_execution is not None:
            if next_position == command_position:
                return
            if not self._send_positioning_movement(command_position, next_position):
                return
        else:
            self._publish_commands(next_position)
        self.command_position = next_position
        if movement.heading is not None:
            self.current_yaw = movement.heading
        self._log_status(movement.action)

    def _update_depth_command(self, now):
        """Advance only along a fresh, epoch-matched approved path."""
        navigation = self.depth_navigation
        if navigation is None:
            return
        command_position = self.command_position
        reported_position = self.current_position
        target_position = self.target_position
        if command_position is None or reported_position is None or target_position is None:
            self._stop_trajectory(now=now)
            return
        if self.first_stop:
            # Ramp on issued commands only. Keep a full braking distance within the approved line.
            remaining = .1 if navigation.local_goal is None else math.dist(
                (command_position.x, command_position.y, command_position.z), navigation.local_goal)
            self.speed = min(self.speed, stopping_speed(remaining, self.trial_speed, self.settings.update_rate))
            if self.speed < .001:
                if math.dist((reported_position.x, reported_position.y, reported_position.z),
                             (command_position.x, command_position.y, command_position.z)) < .0001:
                    self._stop_trajectory(now=now)
                return
        navigation_decision = navigation.update(
            (command_position.x, command_position.y, command_position.z),
            (reported_position.x, reported_position.y, reported_position.z),
            (target_position.x, target_position.y, target_position.z), now, self.speed/self.settings.update_rate)
        if navigation_decision.state != "MOVE":
            # The command frontier can reach a waypoint before Unity applies its
            # queued segments. Let those existing approvals finish; stopping here
            # cancels the last part of every local leg and forces a restart.
            if navigation_decision.reason != "local_goal_reached":
                self._stop_trajectory(now=now)
            self._log_status("DEPTH_HOLD: " + navigation_decision.reason)
            return
        approved_position = Point(*navigation_decision.next_position)
        if not self._within_feedback_limit(approved_position):
            self._wait_for_position_feedback(now, stop_if_stalled=True)
            return
        if not self._send_depth_movement(
            command_position, reported_position, approved_position, now, navigation_decision.approval
        ):
            return
        if self.first_stop:
            self.trial_speed = self.speed
        self.command_position = approved_position
        self._log_status("DEPTH_APPROVED")

    def _send_positioning_movement(self, command_position, next_position):
        """Keep Unity's ordered executor active during precise package positioning."""
        request = self.active_request
        execution = self.trajectory_execution
        reported = self.current_position
        publisher = self.trajectory_publisher
        if request is None or execution is None or reported is None or publisher is None:
            return False
        now = rospy.get_time()
        try:
            message = execution.prepare_positioning(
                (command_position.x, command_position.y, command_position.z),
                (reported.x, reported.y, reported.z),
                (next_position.x, next_position.y, next_position.z),
                self.speed, now, request)
        except InsufficientTrajectoryTime:
            self._log_status("WAIT_FOR_POSITIONING_WINDOW")
            return False
        except ValueError:
            self._stop_trajectory(now=now)
            return False
        publisher.publish(String(data=message))
        return True

    def _send_depth_movement(self, command_position, reported_position, approved_position, now, approval):
        execution = self.trajectory_execution
        if execution is None:
            self._publish_commands(approved_position)
            return True
        publisher = self.trajectory_publisher
        if publisher is None:
            return False
        if approval is None:
            self._stop_trajectory(now=now)
            return False
        try:
            message = execution.prepare_movement(
                (command_position.x, command_position.y, command_position.z),
                (reported_position.x, reported_position.y, reported_position.z),
                (approved_position.x, approved_position.y, approved_position.z),
                self.speed, now, approval, axial=self.first_stop,
            )
        except InsufficientTrajectoryTime:
            self._log_status("WAIT_FOR_APPROVAL_WINDOW")
            return False
        except ValueError:
            self._stop_trajectory(now=now)
            return False
        if self.first_stop and self.depth_navigation is not None:
            packet = json.loads(message)
            packet["session"] = self.depth_navigation.session
            message = json.dumps(packet, allow_nan=False)
        publisher.publish(String(data=message))
        return True

    def _stop_trajectory(self, force=False, now=None):
        self.trial_speed = 0.
        execution = self.trajectory_execution
        navigation = self.depth_navigation
        if execution is None or navigation is None or self.trajectory_publisher is None:
            return
        now = rospy.get_time() if now is None else now
        message = execution.request_stop(navigation.reset_sequence, now, force=force)
        if message is not None:
            self.trajectory_publisher.publish(String(data=message))

    def _publish_commands(self, point_msg):
        """Publish the absolute ROS position consumed by Unity."""
        self.command_publisher.publish(point_msg)

    def _log_status(self, decision):
        now = rospy.get_time()
        if now - self.last_status_log_time < self.status_log_interval:
            return
        self.last_status_log_time = now

        if self.current_position is None or self.target_position is None or self.command_position is None:
            return

        yaw_deg = math.degrees(self.current_yaw)
        status = (
            f"\n--- DRONE MOTION ---"
            f"\nTarget : x={self.target_position.x:.2f}, y={self.target_position.y:.2f}, z={self.target_position.z:.2f}"
            f"\nPhase  : {self.active_movement_mode}"
            f"\nAction : {decision} (Latched: {self.position_navigation.heuristic_avoidance.bypass_direction})"
            f"\nHdng   : {yaw_deg:.1f}°"
            f"\nPos    : x={self.command_position.x:.2f}, y={self.command_position.y:.2f}, z={self.command_position.z:.2f}\n"
        )
        rospy.loginfo(status)
