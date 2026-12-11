"""Wall-clock bench protocol; no map, obstacle data or legacy trajectory semantics.

MotionController owns the publisher. This state machine validates intent and
requires a matching, physically settled HOLD before starting/restarting travel.
"""

from dataclasses import dataclass
import json
import math
from typing import Optional, Tuple


Vector = Tuple[float, float, float]


def _number(value):
    if type(value) not in (int, float):
        raise ValueError("finite number required")
    try:
        number = float(value)
    except OverflowError as error:
        raise ValueError("finite number required") from error
    if not math.isfinite(number):
        raise ValueError("finite number required")
    return number


def _vector(value) -> Vector:
    if not isinstance(value, dict) or set(value) != {"x", "y", "z"}:
        raise ValueError("warehouse vector required")
    return (_number(value["x"]), _number(value["y"]), _number(value["z"]))


@dataclass(frozen=True)
class FlightRequest:
    mode: str
    issued: float
    target: Vector
    velocity: Vector
    heading: Vector

    @staticmethod
    def decode(payload: str, now: float):
        try:
            data = json.loads(payload)
            if data["schema_version"] != 1 or type(data["schema_version"]) is not int:
                raise ValueError("unsupported schema")
            issued = _number(data["issued_utc_s"])
            if not 0 <= now - issued <= .5:
                raise ValueError("expired/future request")
            mode = data["mode"]
            if mode not in ("POSITION", "VELOCITY", "YAW", "HOLD"):
                raise ValueError("invalid flight mode")
            target, velocity, heading = (_vector(data[name]) for name in ("target", "velocity", "heading"))
            if math.hypot(velocity[0], velocity[1]) > 2 or abs(velocity[2]) > .5:
                raise ValueError("reference speed limits exceeded")
            if abs(heading[2]) > .0001 or abs(math.dist(heading, (0, 0, 0)) - 1) > .001:
                raise ValueError("horizontal unit heading required")
            return FlightRequest(mode, issued, target, velocity, heading)
        except (KeyError, TypeError, json.JSONDecodeError) as error:
            raise ValueError("malformed flight request") from error


class PhysicsExecution:
    """Only fresh feedback and one monotonic request source can authorize movement."""

    def __init__(self):
        self.identity = None
        self.state = None
        self.state_stamp = -math.inf
        self.request: Optional[FlightRequest] = None
        self.last_request_stamp = -math.inf
        self.sequence = 0
        self.pending_stop: Optional[int] = None
        self.stop_started = 0.0
        self.active_mode = "HOLD"
        self.failure: Optional[str] = None
        self.request_source: Optional[str] = None
        self.stop_required = False

    def receive_request(self, payload: str, now: float, source: str = "bench"):
        if self.request_source is not None and source != self.request_source:
            self.failure = "multiple_request_sources"
            self.request = None
            return
        self.request_source = source
        try:
            envelope = json.loads(payload)
            if _number(envelope["issued_utc_s"]) <= self.last_request_stamp:
                return
            request = FlightRequest.decode(payload, now)
        except (ValueError, TypeError, KeyError):
            self.request = None
            self.stop_required |= self.active_mode != "HOLD"
            return
        if request.issued <= self.last_request_stamp:
            return
        self.last_request_stamp = request.issued
        self.request = request

    def receive_state(self, payload: str, now: float):
        try:
            data = json.loads(payload)
            stamp = _number(data["stamp_utc_s"])
            if type(data["schema_version"]) is not int or data["schema_version"] != 1 or not 0 <= now - stamp <= .5:
                return
            session, reset = data["unity_session_id"], data["reset_sequence"]
            if not isinstance(session, str) or not session or type(reset) is not int or reset < 0:
                return
            for name in ("accepted_sequence", "stop_sequence"):
                if type(data[name]) is not int or data[name] < 0:
                    return
            if type(data["stopped"]) is not bool or data["state"] not in ("INITIALIZING", "HOVER_READY", "TRACKING", "BRAKING", "FAULT"):
                return
            _vector(data["position"])
            velocity, angular = _vector(data["linear_velocity"]), _vector(data["angular_velocity"])
            if data["stopped"] and (data["state"] != "HOVER_READY" or math.dist(velocity, (0, 0, 0)) > .050001
                                    or math.dist(angular, (0, 0, 0)) > math.radians(2) + .000001):
                return
        except (ValueError, TypeError, KeyError):
            return
        if stamp <= self.state_stamp:
            return
        identity = (session, reset)
        if identity != self.identity:
            self.identity = identity
            self.request = None
            self.last_request_stamp = -math.inf
            self.pending_stop = None
            self.active_mode = "HOLD"
            self.failure = None
            self.sequence = data["accepted_sequence"]
            self.request_source = None
            self.stop_required = False
        elif data["accepted_sequence"] > self.sequence:
            self.failure = "unexpected_command_publisher"
        self.state_stamp = stamp
        self.state = data
        if data["state"] == "FAULT":
            self.failure = "unity_fault"

    def next_command(self, now: float) -> Optional[str]:
        state = self.state
        if state is None or not 0 <= now - self.state_stamp <= .5:
            # Unity expires locally. New feedback must confirm a new stop before travel.
            self.request = None
            self.pending_stop = None
            self.active_mode = "HOLD"
            return None
        request = self.request
        if self.stop_required:
            self.pending_stop = None
            self.active_mode = "HOLD"
            self.stop_required = False
        valid_request = request is not None and 0 <= now - request.issued <= .5 and self.failure is None
        mode = request.mode if valid_request and request is not None else "HOLD"
        # Local expiry may finish while this process is paused. A new stop
        # identity still requires a handshake even if BRAKING was never observed.
        local_stop_changed = state["stop_sequence"] != self.pending_stop
        if self.active_mode != "HOLD" and (mode != self.active_mode or state["state"] == "BRAKING" or local_stop_changed):
            self.pending_stop = None
            self.active_mode = "HOLD"
        confirmed = self.pending_stop is not None and state["stop_sequence"] == self.pending_stop and state["stopped"]
        if self.active_mode == "HOLD" and self.pending_stop is not None and not confirmed and now - self.stop_started > 5:
            self.failure = "stop_timeout"
            mode = "HOLD"
        if self.active_mode == "HOLD" and not confirmed:
            mode = "HOLD"
        if self.failure is not None:
            mode = "HOLD"
        self.sequence += 1
        if mode == "HOLD":
            if self.pending_stop is None:
                self.pending_stop = self.sequence
                self.stop_started = now
            self.active_mode = "HOLD"
        else:
            self.active_mode = mode
        position = _vector(state["position"])
        command = dict(
            schema_version=1, unity_session_id=state["unity_session_id"], reset_sequence=state["reset_sequence"],
            sequence=self.sequence, issued_utc_s=now, expires_utc_s=now + .2,
            restart_stop_sequence=self.pending_stop or 0, stop_sequence=self.pending_stop or 0, mode=mode,
            target=list(request.target if mode != "HOLD" and request is not None else position),
            velocity=list(request.velocity if mode != "HOLD" and request is not None else (0, 0, 0)),
            heading=list(request.heading if request is not None else (0, -1, 0)),
        )
        return json.dumps(command, allow_nan=False, separators=(",", ":"))
