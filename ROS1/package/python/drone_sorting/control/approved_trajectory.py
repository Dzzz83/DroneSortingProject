"""Fail-closed, ordered short-segment protocol for the opt-in navigation demonstration.

The motion controller is the sole publisher. All coordinates use ROS warehouse axes.
Travel expiry uses validated planner/observation deadlines; precise positioning
uses the mission request deadline. Both retain the same Unity segment protocol.
"""
import json
import math
import struct
import time


def unity_distance(start, end):
    """Unity stores both ROS endpoints as Vector3 floats before validation."""
    def point(values):
        return struct.unpack("fff", struct.pack("fff", *values))
    return math.dist(point(start), point(end))


class InsufficientTrajectoryTime(ValueError):
    """Wait for a fresh approval without cancelling already valid queued work."""


class ApprovedTrajectoryStream:
    MAX_TTL = 0.20
    PLAN_AGE = 0.35
    OBSERVATION_AGE = 0.50

    def __init__(self, clock=time.time):
        self.clock = clock
        self.reset(None)

    def reset(self, reset_sequence):
        self.reset_sequence = reset_sequence
        self.sequence = 0
        self.need_restart = True
        self.in_motion = False

    def _check_epoch(self, reset_sequence):
        if (isinstance(reset_sequence, bool) or not isinstance(reset_sequence, int)
                or reset_sequence < 0):
            raise ValueError("invalid reset identity")
        if self.reset_sequence != reset_sequence:
            self.reset(reset_sequence)

    def stop(self, reset_sequence, force=False):
        """Send a stop once when motion was active; do not flood the TCP queue."""
        self._check_epoch(reset_sequence)
        if not self.in_motion and not force:
            return None
        self.sequence += 1
        self.in_motion = False
        self.need_restart = True
        return json.dumps({"reset_sequence": reset_sequence, "sequence": self.sequence,
                           "stop": True}, separators=(",", ":"))

    def move(self, start, end, reset_sequence, speed, now, status, minimum_ttl=0.0,
             steering=False, finish=False, dynamic=False, emergency=False):
        """Serialize exactly one previously approved segment; never skip corners."""
        self._check_epoch(reset_sequence)
        if not isinstance(status, dict):
            raise ValueError("missing planner approval")
        try:
            plan_stamp = float(status["stamp"])
            observation_stamp = float(status["observation_stamp"])
            if (not math.isfinite(plan_stamp) or not math.isfinite(observation_stamp)
                    or now < plan_stamp or now < observation_stamp):
                raise ValueError("invalid approval timestamps")
        except (KeyError, TypeError, OverflowError) as error:
            raise ValueError("invalid motion approval") from error
        deadline = min(plan_stamp + self.PLAN_AGE, observation_stamp + self.OBSERVATION_AGE)
        return self._encode_movement(start, end, reset_sequence, speed, now, deadline, minimum_ttl,
                                     steering, finish, dynamic, emergency)

    def position(self, start, end, reset_sequence, speed, now, request_issued_time, minimum_ttl=0.0):
        """Precise positioning authorized by a fresh mission request, not a depth path."""
        if not math.isfinite(request_issued_time) or now < request_issued_time:
            raise ValueError("invalid positioning request time")
        return self._encode_movement(
            start, end, reset_sequence, speed, now, request_issued_time + 0.5, minimum_ttl)

    def _encode_movement(self, start, end, reset_sequence, speed, now, deadline, minimum_ttl,
                         steering=False, finish=False, dynamic=False, emergency=False):
        self._check_epoch(reset_sequence)
        try:
            numbers = (*start, *end, speed, now, deadline, minimum_ttl)
            if (len(start) != 3 or len(end) != 3
                    or not all(math.isfinite(float(value)) for value in numbers)
                    or not 0 < speed <= 10 or minimum_ttl < 0
                    or math.dist(start, end) > .250001
                    or not 1e-6 <= unity_distance(start, end) <= .25001):
                raise ValueError("invalid motion segment")
        except (TypeError, OverflowError) as error:
            raise ValueError("invalid motion segment") from error
        ttl = min(self.MAX_TTL, deadline - now)
        if ttl < .001:
            raise ValueError("movement authorization already expired")
        if (dynamic or emergency) and (speed > 2 or (emergency and steering)):
            raise ValueError("invalid shared movement")
        if steering and start[2] != end[2]:
            raise ValueError("steering segments must stay level")
        if int(ttl * 1000) / 1000 + 1e-9 < minimum_ttl:
            raise InsufficientTrajectoryTime("authorization cannot cover transport and queued execution")
        issued_ms = math.floor(self.clock() * 1000)
        expiry_ms = issued_ms + int(ttl * 1000)
        self.sequence += 1
        packet = {"reset_sequence": reset_sequence, "sequence": self.sequence,
                  "stop": False, "restart": self.need_restart,
                  "issued_ms": issued_ms, "expires_ms": expiry_ms,
                  "speed": speed,
                  "start": dict(zip("xyz", start)), "end": dict(zip("xyz", end))}
        if steering:
            # Unity accepts a level segment in any horizontal direction only when
            # flagged; the chain still needs a confirmed stop to switch to axial.
            packet["steering"] = True
        if dynamic:
            packet["dynamic"] = True
        if emergency:
            packet["emergency"] = True
        if finish:
            packet["finish"] = True
        self.in_motion = True
        self.need_restart = False
        return json.dumps(packet, separators=(",", ":"))
