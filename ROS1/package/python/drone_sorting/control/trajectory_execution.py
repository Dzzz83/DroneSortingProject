"""ROS-independent stop confirmation, restart and expiry rules for Unity motion.

This component produces messages; MotionController alone publishes them. All
positions use ROS warehouse axes. Durations and reception times are seconds;
the wire protocol retains its millisecond timestamps.
"""

from dataclasses import dataclass
import json
import math
from typing import Optional, Tuple

from drone_sorting.control.axial_motion import axial_direction
from drone_sorting.control.approved_trajectory import ApprovedTrajectoryStream, InsufficientTrajectoryTime
from drone_sorting.control.path_approval import PathApproval
from drone_sorting.control.speed_profile import SpeedSegment
from drone_sorting.interfaces.movement_request import MovementRequest


@dataclass(frozen=True)
class TrajectoryReadiness:
    is_ready: bool = False
    stop_message: Optional[str] = None
    confirmed_stop_position: Optional[Tuple[float, float, float]] = None


@dataclass(frozen=True)
class QueuedPiece:
    sequence: int
    end: tuple
    deadline: float
    speed: float
    sent: float


class TrajectoryExecution:
    EMERGENCY = "emergency"
    STATUS_TIMEOUT = 0.5
    STEERING = "steering"  # direction marker for a level chain
    STOP_RETRY_INTERVAL = 0.25
    TRANSPORT_ALLOWANCE = 0.05
    CHAIN_ALLOWANCE = 0.08
    CONTROL_CYCLE = .020  # 50 Hz
    GAP_MEMORY = .5
    MAX_LEAD = 0.24
    MAX_PIECES = 8
    # Short ramps can wait for receipt and another rendered frame before they
    # start. Reserve 80 ms inside the same 200 ms expiry rather than extending it.
    PROFILE_TRANSPORT_ALLOWANCE = 0.08

    def __init__(self):
        self.stream = ApprovedTrajectoryStream()
        self.reset(None)

    def reset(self, course_run_number):
        self.stream.reset(course_run_number)
        self.direction = None
        self.dynamic = False
        self.response_s = 0.0
        self.recent_gap = 0.
        self.gap_until = 0.
        self.confirmed_time = 0.0
        self.status = None
        self.status_received_time = None
        self.needs_confirmed_stop = True
        self.profile_queue = []
        self.steering_queue = []
        self.chain_finished = False
        self.profile_speed = 0.0
        self._clear_stop_tracking()

    def _clear_stop_tracking(self):
        self.pending_stop_command_number = None
        self.pending_stop_message = None
        self.last_stop_sent_time = None
        self.stop_started = None
        self.first_movement_command_number = None

    def receive_status(self, payload, now, *, session=None):
        """Ignore malformed, future or old Unity status, retaining the last valid report."""
        try:
            status = json.loads(payload)
            if not isinstance(status, dict):
                return
            if session is not None and status.get('session') != session:
                return
            count = status.get('queued_segments')
            if type(count) is not int or not 0 <= count <= self.MAX_PIECES or (status['stopped'] and count):
                return
            if self.stream.reset_sequence is not None and status["reset_sequence"] != self.stream.reset_sequence:
                return
            if self.status is not None and status["reset_sequence"] == self.status["reset_sequence"]:
                if status["stamp_ms"] < self.status["stamp_ms"] or status["sequence"] < self.status["sequence"]:
                    return
            for key in ("reset_sequence", "sequence"):
                if type(status[key]) is not int or status[key] < 0:
                    return
            if session is not None and status["sequence"] > self.stream.sequence:
                return
            if type(status["stopped"]) is not bool:
                return
            position = status["position"]
            if not all(type(position[key]) in (int, float) and math.isfinite(position[key])
                       for key in ("x", "y", "z")):
                return
            if not 0 <= now - status["stamp_ms"] / 1000.0 <= self.STATUS_TIMEOUT:
                return
        except (ValueError, KeyError, TypeError, OverflowError):
            return
        if status["reset_sequence"] == self.stream.reset_sequence:
            # A fast STOP acknowledgement can hide a preceding frame stall.
            # Remember it across restarts, but only for a bounded interval.
            if self.status and self.dynamic:
                gap = (status['stamp_ms'] - self.status['stamp_ms']) / 1000.
                if gap + self.CONTROL_CYCLE > self.CHAIN_ALLOWANCE:
                    if now >= self.gap_until:
                        self.recent_gap = 0.
                    self.recent_gap = max(self.recent_gap, gap)
                    self.gap_until = now + self.GAP_MEMORY
            previous = self.status["sequence"] if self.status else 0
            for piece in self.steering_queue:
                if previous < piece.sequence <= status["sequence"]:
                    # Oldest newly acknowledged piece includes transport and scheduling.
                    self.response_s = max(now - piece.sent, .8 * self.response_s)
                    break
        self.status = status
        self.status_received_time = now

    def request_stop(self, course_run_number, now, *, force=False):
        """Produce a new STOP or retry the same identity until Unity confirms it."""
        if course_run_number is None:
            return None
        if self.pending_stop_command_number is None:
            message = self.stream.stop(course_run_number, force=force)
            if message is None:
                return None
            self.pending_stop_command_number = self.stream.sequence
            self.stop_started = now
            self.pending_stop_message = message
            self.last_stop_sent_time = None
            self.needs_confirmed_stop = True
            self.profile_queue = []
            self.steering_queue = []
            self.profile_speed = 0.0
        sent_time = self.last_stop_sent_time
        if (sent_time is None or now < sent_time
                or now - sent_time >= self.STOP_RETRY_INTERVAL):
            self.last_stop_sent_time = now
            return self.pending_stop_message
        return None

    def check_readiness(self, course_run_number, now):
        """Require a fresh matching STOP acknowledgement before restarting.

        A confirmed position is returned once, with is_ready still False. The
        controller reanchors its command there and can move on a later update.
        """
        if course_run_number is None:
            return TrajectoryReadiness()
        stop_message = None
        if self.needs_confirmed_stop and self.pending_stop_command_number is None:
            stop_message = self.request_stop(course_run_number, now, force=True)
        status = self.status
        if (status is None or status["reset_sequence"] != course_run_number
                or self.status_received_time is None
                or not 0 <= now - self.status_received_time <= self.STATUS_TIMEOUT
                or not 0 <= now - status["stamp_ms"] / 1000.0 <= self.STATUS_TIMEOUT):
            retry = self.request_stop(course_run_number, now)
            return TrajectoryReadiness(stop_message=stop_message or retry)
        if self.pending_stop_command_number is not None:
            if status["stopped"] and status["sequence"] == self.pending_stop_command_number:
                position = status["position"]
                self.confirmed_time = now
                if self.stop_started is not None:
                    self.response_s = max(0., now - self.stop_started)
                self._clear_stop_tracking()
                self.direction = None
                self.chain_finished = False
                self.needs_confirmed_stop = False
                return TrajectoryReadiness(
                    stop_message=stop_message,
                    confirmed_stop_position=(position["x"], position["y"], position["z"]),
                )
            retry = self.request_stop(course_run_number, now)
            return TrajectoryReadiness(stop_message=stop_message or retry)
        if self.steering_queue:
            self._retire_completed()
            physical = tuple(status["position"][axis] for axis in "xyz")
            if self.continuity_lost(now, physical):
                return TrajectoryReadiness(stop_message=self.request_stop(course_run_number, now))
            # Even a lost restart must eventually trigger a fresh STOP.
            if self.steering_queue and now >= self.steering_queue[0].deadline:
                return TrajectoryReadiness(stop_message=self.request_stop(course_run_number, now))
        if (self.stream.in_motion and status["stopped"]
                and self.first_movement_command_number is not None
                and status["sequence"] >= self.first_movement_command_number):
            return TrajectoryReadiness(stop_message=self.request_stop(course_run_number, now))
        return TrajectoryReadiness(is_ready=True)

    def continuity_lost(self, now, physical):
        """Use elapsed time only to invalidate a chain, never to free capacity."""
        if not self.steering_queue or self.chain_finished or self.status is None:
            return False
        remaining = sum(t for _, _, t in self.queued_legs(physical))
        # A restart cannot drain before it is sent, even with an old STOP report.
        reference = max(self.status["stamp_ms"] / 1000., self.steering_queue[0].sent)
        # Reserve one 50 Hz controller cycle for STOP. Allow the current
        # refill burst to connect a short corner before applying this guard.
        elapsed = now - reference
        reserve = self.CONTROL_CYCLE
        if self.dynamic:
            # Never extrapolate motion from stale feedback. Leave enough time to
            # send STOP before the last known piece drains or the head expires.
            if now - self.status['stamp_ms'] / 1000. >= self.CHAIN_ALLOWANCE - reserve:
                return True
            if now + reserve >= self.steering_queue[0].deadline:
                return True
            if now < self.gap_until:
                reserve += self.CONTROL_CYCLE
        return elapsed >= remaining or (elapsed >= self.CONTROL_CYCLE and elapsed + reserve >= remaining)

    def refill_duration(self, now, physical, shared):
        """Fit partial refills into the TTL, retaining the final wire-time check."""
        allowance = self.response_time(now) if shared else self.CHAIN_ALLOWANCE
        queued = sum(t for _, _, t in self.queued_legs(physical))
        return max(0., self.stream.MAX_TTL - allowance - queued)

    def _retire_completed(self):
        """Keep accepted but unfinished corners and pieces still in transit.

        Unity reports the last received sequence and the count of unfinished
        segments including the active piece. Sequences are contiguous after STOP.
        """
        if self.status is not None:
            count = self.status.get('queued_segments')
            if type(count) is not int or not 0 <= count <= self.MAX_PIECES:
                raise ValueError('invalid steering queue count')
            completed = self.status['sequence'] - count
            self.steering_queue = [piece for piece in self.steering_queue if piece.sequence > completed]

    def steering_path(self, physical, command):
        self._retire_completed()
        points = [physical] + [piece.end for piece in self.steering_queue]
        if points[-1] != command:
            points.append(command)
        return points

    def queued_legs(self, physical):
        """Traversal times from measured progress, including unacknowledged pieces."""
        self._retire_completed()
        for piece in self.steering_queue:
            yield physical, piece.end, math.dist(physical, piece.end) / piece.speed
            physical = piece.end

    def response_time(self, now):
        if self.status is None:
            raise ValueError("missing feedback")
        feedback_age = now - self.status['stamp_ms'] / 1000.
        response = self.response_s
        if not self.stream.in_motion and self.status_received_time is not None:
            # A delayed STOP acknowledgement must not permanently exhaust the
            # 200 ms TTL. Fresh stationary reports allow the estimate to recover.
            response = max(0., response - (self.status_received_time - self.confirmed_time))
        if now < self.gap_until:
            # Keep 80 ms available for motion when reserving for previous gaps.
            # Current feedback age and measured response can still veto a refill.
            gap_allowance = min(self.recent_gap + self.CONTROL_CYCLE,
                                self.stream.MAX_TTL - self.CHAIN_ALLOWANCE)
            response = max(response, gap_allowance)
        return max(self.CHAIN_ALLOWANCE, response, feedback_age)

    def available_lead(self, physical, command):
        """Remaining distance inside the existing cap, including every queued bend."""
        path = self.steering_path(physical, command)
        outstanding = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        return max(0., self.MAX_LEAD - outstanding)

    def prepare_movement(self, command_position, reported_position, approved_position,
                         speed, now, approval: PathApproval, *, axial=False, steering=False, finish=False,
                         dynamic=False, emergency=False):
        """Build one message without extending its plan or observation deadline.

        Steering time includes all unfinished bends. Axial chains are straight.
        InsufficientTrajectoryTime leaves queued motion intact; other ValueErrors
        require the controller to request STOP.
        """
        if (self.stream.reset_sequence is not None
                and approval.course_run_number != self.stream.reset_sequence):
            raise ValueError("movement approval belongs to a different course run")
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("trajectory speed must be finite and positive")
        direction = axial_direction(command_position, approved_position) if axial else None
        if (dynamic or emergency) and (not self.status or self.status.get("shared_motion_v1") is not True):
            raise ValueError("shared motion unavailable")
        if self.stream.in_motion and self.dynamic != dynamic:
            raise ValueError("profile change requires STOP")
        if emergency:
            if axial or steering or self.needs_confirmed_stop or self.direction not in (None, self.EMERGENCY):
                raise ValueError("escape requires its own confirmed chain")
            direction = self.EMERGENCY
        if axial and steering:
            raise ValueError("a segment is either axial or steering")
        if axial and (not direction or self.direction not in (None, direction)
                      or self.needs_confirmed_stop):
            raise ValueError("axial motion requires a confirmed stop before a new direction")
        if steering:
            # Steering: level segments in any horizontal direction, chained
            # without stops, but never mixed with an axial chain.
            if (command_position[2] != approved_position[2]
                    or self.direction not in (None, self.STEERING) or self.needs_confirmed_stop):
                raise ValueError("steering requires level motion and a confirmed stop after axial motion")
            direction = self.STEERING
        allowance = self.TRANSPORT_ALLOWANCE
        queued_distance = math.dist(reported_position, command_position)
        if axial or steering or emergency:
            if self.chain_finished:
                raise ValueError("final piece requires a confirmed stop")
            path = self.steering_path(reported_position, command_position)
            queued_distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            allowance = self.CHAIN_ALLOWANCE
            if dynamic or emergency:
                allowance = self.response_time(now)
            if len(self.steering_queue) >= self.MAX_PIECES:
                raise InsufficientTrajectoryTime("wait for an open queue slot")
        distance = queued_distance + math.dist(approved_position, command_position)
        if distance > self.MAX_LEAD + 1e-9:
            raise InsufficientTrajectoryTime("wait for confirmed motion before extending the queue")
        required_execution_time = distance / speed + allowance
        if dynamic or emergency:
            if not (axial or steering or emergency):
                raise ValueError("shared motion requires a chain")
            if self.steering_queue and self.steering_queue[-1].end != command_position:
                raise ValueError("disconnected command tip")
            queued_time = sum(duration for _, _, duration in self.queued_legs(reported_position))
            if not self.steering_queue:
                queued_time = queued_distance / speed
            required_execution_time = queued_time + math.dist(approved_position, command_position) / speed + allowance
        message = self.stream.move(
            command_position, approved_position, approval.course_run_number, speed, now,
            {"stamp": approval.plan_time, "observation_stamp": approval.observation_time},
            minimum_ttl=required_execution_time, steering=steering, finish=finish,
            dynamic=dynamic, emergency=emergency,
        )
        if axial or steering or emergency:
            deadline = min(now + self.stream.MAX_TTL, approval.plan_time + self.stream.PLAN_AGE,
                           approval.observation_time + self.stream.OBSERVATION_AGE)
            self.steering_queue.append(QueuedPiece(self.stream.sequence, approved_position, deadline, speed, now))
            self.dynamic = dynamic
            self.chain_finished = finish
        self.direction = direction
        if self.first_movement_command_number is None:
            self.first_movement_command_number = self.stream.sequence
        return message

    def prepare_profile(self, start, physical, end, profile: SpeedSegment,
                        ceiling, now, approval):
        """Authorize an exact ramp, retaining conservative queued execution time.

        Queue tails are clipped at confirmed physical progress, never extrapolated.
        Every pending piece retains its own acceleration and time budget.
        """
        queue = []
        queued_time = 0.0
        for old_start, old_end, old_profile in self.profile_queue:
            axis = next(i for i in range(3) if old_start[i] != old_end[i])
            sign = 1 if old_end[axis] > old_start[axis] else -1
            tail = (old_end[axis] - physical[axis]) * sign
            if tail > 0:
                queue.append((old_start, old_end, old_profile))
                queued_time += old_profile.time_remaining(tail)
        if len(queue) >= 7 or math.dist(physical, end) > .24:
            raise InsufficientTrajectoryTime('profile queue distance limit')
        if queued_time + profile.duration + self.PROFILE_TRANSPORT_ALLOWANCE > .20 + 1e-9:
            raise InsufficientTrajectoryTime('profile queue execution deadline')
        direction = axial_direction(start, end)
        if not direction or self.direction not in (None, direction) or self.needs_confirmed_stop:
            raise ValueError('profile requires confirmed axial restart')
        required_time = queued_time + profile.duration + self.PROFILE_TRANSPORT_ALLOWANCE
        available = min(.20, approval.plan_time + .35 - now,
                        approval.observation_time + .50 - now)
        if available + 1e-9 < required_time:
            raise InsufficientTrajectoryTime('profile approval deadline')
        # Epoch/STOP/protocol validation stays shared; the profile above replaces
        # only the constant-speed queue-distance and execution-time calculation.
        message = self.prepare_movement(
            start, start, end, max(profile.start_speed, profile.end_speed), now,
            approval, axial=False)
        packet = json.loads(message)
        packet.update(profile='linear_speed_v1', duration=profile.duration,
                      start_speed=profile.start_speed, end_speed=profile.end_speed,
                      maximum_speed=ceiling)
        self.direction = direction
        self.profile_queue = queue + [(start, end, profile)]
        self.profile_speed = profile.end_speed
        return json.dumps(packet)

    def prepare_positioning(self, command_position, reported_position, requested_position,
                            speed, now, request: MovementRequest):
        if request.mode != "POSITION" or request.reset_sequence != self.stream.reset_sequence:
            raise ValueError("positioning requires a current-run POSITION request")
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("positioning speed must be finite and positive")
        queued_distance = math.dist(reported_position, command_position)
        segment_distance = math.dist(requested_position, command_position)
        required_time = (queued_distance + segment_distance) / speed + self.TRANSPORT_ALLOWANCE
        message = self.stream.position(
            command_position, requested_position, request.reset_sequence, speed,
            now, request.issued_time, minimum_ttl=required_time)
        if self.first_movement_command_number is None:
            self.first_movement_command_number = self.stream.sequence
        return message
