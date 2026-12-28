"""Physical flight measurements and bounded display history, without ROS imports."""

from collections import deque
import math
import threading
import time
import uuid
from typing import Any, Dict, Optional

from drone_sorting.dashboard.telemetry import Telemetry, decode_ppo_visual, integer, number, text, vector


def planner_statistics(stats):
    """Accept shared grid diagnostics and the earlier D* Lite statistics."""
    if not isinstance(stats, dict):
        raise ValueError("Invalid planner statistics")
    values: Dict[str, Any] = dict(expanded=integer(stats["expanded"]))
    if "call" in stats:
        values["call"] = integer(stats["call"])
        values["smoothing_seconds"] = number(stats["smoothing_seconds"])
    if "call" not in stats or "changed_edges" in stats:
        values["changed_edges"] = integer(stats["changed_edges"])
        values["synchronization_seconds"] = number(stats["synchronization_seconds"])
        values["repair_seconds"] = number(stats["repair_seconds"])
    if any(value < 0 for value in values.values()):
        raise ValueError("Negative planner statistics")
    if "changed_edges" in values:
        reason = stats.get("reset_reason")
        values["reset_reason"] = text(reason) if reason is not None else None
    if "call" in values:
        for key in ("raw_path", "smoothed_path"):
            if not isinstance(stats[key], list):
                raise ValueError("Invalid grid path")
            values[key] = [vector(point) for point in stats[key]]
    return values


class FlightMetrics:
    def __init__(self, course, *, maximum_speed=10.0, clock=time.monotonic, utc_clock=time.time):
        self.course = course
        self.maximum_speed = number(maximum_speed)
        if not 0 < self.maximum_speed <= 100:
            raise ValueError("Invalid physical speed limit")
        self.clock = clock
        self.utc_clock = utc_clock
        self.lock = threading.RLock()
        self.service_id = uuid.uuid4().hex
        self.identity = None
        self.retired_sessions = deque(maxlen=32)
        self.previous_summary = None
        self.sample = None
        self.received = None
        self._reset()

    def _reset(self):
        self.sample = None
        self.received = None
        self.distance = 0.0
        self.speed = None
        self.heading = None
        self.vertical_speed = None
        self.motion = "awaiting_motion"
        self.stationary_since = None
        self.trail = []
        self.history_omitted = False
        self.partial = False
        self.warnings = deque(maxlen=8)
        self.workflow: Optional[Dict[str, Any]] = None
        self.workflow_received = None
        self.course_observation: Optional[Dict[str, Any]] = None
        self.inspection = None
        self.last_hold = None
        self.diagnostic = None
        self.diagnostic_received = None
        self.ppo_visual: Optional[Dict[str, Any]] = None
        self.ppo_visual_received: Optional[float] = None
        self.recent_motion = deque(maxlen=12)
        self.producer_id = None
        self.collection_started_stamp = None

    def _warn(self, reason):
        if reason not in self.warnings:
            self.warnings.append(reason)

    def accept(self, sample: Telemetry):
        with self.lock:
            if sample.identity != self.identity:
                new_session = self.identity is None or sample.session != self.identity[0]
                if sample.session in self.retired_sessions:
                    return False
                if self.identity and sample.session == self.identity[0] and sample.reset < self.identity[1]:
                    return False
                if self.identity:
                    self.previous_summary = dict(trial=self.identity, distance_m=self.distance,
                                                 workflow=self.workflow, partial=self.partial)
                    if sample.session != self.identity[0]:
                        self.retired_sessions.append(self.identity[0])
                self._reset()
                self.identity = sample.identity
                self.partial = new_session and sample.elapsed > 1.0
            previous = self.sample
            if previous and (sample.sequence <= previous.sequence or sample.elapsed <= previous.elapsed):
                return False
            if self.collection_started_stamp is None:
                self.collection_started_stamp = sample.stamp
            gap = previous is None
            if previous:
                interval = sample.elapsed-previous.elapsed
                distance = math.dist(sample.position, previous.position)
                gap = interval > .5 or distance > self.maximum_speed*interval+.02
                if gap:
                    self.partial = True
                    self.recent_motion.clear()
                    self._warn("Telemetry gap or discontinuity; distance is partial")
                else:
                    self.distance += distance
                    delta = tuple(a-b for a,b in zip(sample.position,previous.position))
                    self.recent_motion.append((interval, delta, distance))
                    duration = sum(item[0] for item in self.recent_motion)
                    self.speed = sum(item[2] for item in self.recent_motion)/duration
                    dx, dy, dz = (sum(item[1][axis] for item in self.recent_motion) for axis in range(3))
                    self.vertical_speed = dz/duration
                    self.heading = math.degrees(math.atan2(dx,dy)) % 360 if math.hypot(dx,dy)/duration > .02 else None
                    if self.speed > .05:
                        self.motion, self.stationary_since = "moving", None
                    elif self.speed < .02:
                        if self.stationary_since is None:
                            self.stationary_since = sample.elapsed
                        if sample.elapsed-self.stationary_since >= .3:
                            self.motion = "stationary"
            if gap:
                self.speed = self.heading = self.vertical_speed = None
                self.motion = "awaiting_motion"
                self.stationary_since = None
                self.trail.append([])
            point = list(sample.position)
            segment = self.trail[-1]
            if not segment or math.dist(segment[-1], point) >= .03:
                segment.append(point)
            if sum(len(part) for part in self.trail) > 5000:
                # Display-only simplification: accumulated metrics keep every valid increment.
                self.trail = [part[::2] + ([part[-1]] if len(part)>1 and len(part)%2 == 0 else [])
                              for part in self.trail]
                while sum(len(part) for part in self.trail) > 5000:
                    self.trail.pop(0)
                    self.history_omitted = True
            self.sample, self.received = sample, self.clock()
            return True

    def accept_workflow(self, payload):
        run = payload.get("run")
        if not isinstance(run, dict):
            return False
        identity = (run.get("unity_session_id"), run.get("reset_sequence"))
        with self.lock:
            if identity != self.identity:
                return False
            stage = text(run.get("stage"))
            producer = text(run.get("producer_session_id"))
            if type(run.get("schema_version")) is not int or run["schema_version"] != 1:
                raise ValueError("Unsupported workflow version")
            integer(run.get("reset_sequence"))
            if run.get("workflow") not in ("navigation", "delivery") or type(run.get("terminal")) is not bool:
                raise ValueError("Invalid workflow metadata")
            avoidance_mode = run.get("avoidance_mode")
            if avoidance_mode not in (None, "depth", "heuristic", "none", "occupancy"):
                raise ValueError("Invalid avoidance mode")
            algorithm = payload.get("algorithm")
            if algorithm not in ("astar", "dstar_lite", "heuristic", "ppo", "transformer"):
                algorithm = None
            durations = {}
            for field in ("elapsed_wall_s", "navigation_elapsed_wall_s"):
                durations[field] = None if run.get(field) is None else number(run[field])
                if durations[field] is not None and durations[field] < 0:
                    raise ValueError("Invalid elapsed duration")
            started_stamp = run.get("started_stamp_utc_s")
            if started_stamp is not None:
                started_stamp = number(started_stamp)
            destination = vector(run["destination"])
            stamp = number(payload["stamp"])
            phase = text(payload.get("phase", payload.get("state", stage)))
            reason = payload.get("reason")
            if reason is not None:
                text(reason)
            if abs(self.utc_clock()-stamp) > .5:
                return False
            if self.workflow and producer == self.producer_id and stamp < self.workflow["stamp"]:
                return False
            if self.workflow and producer == self.producer_id and self.workflow["terminal"]:
                self._record_delivery_confirmation()
                return True
            if self.producer_id and producer != self.producer_id:
                self._warn("Mission producer restarted during this trial")
            self.producer_id = producer
            # Commit only validated fields; malformed input must leave the last state intact.
            self.workflow = dict(
                schema_version=1, workflow=run["workflow"], producer_session_id=producer,
                avoidance_mode=avoidance_mode, algorithm=algorithm,
                unity_session_id=identity[0], reset_sequence=identity[1], stage=stage,
                destination=destination, stamp=stamp, reason=reason, phase=phase,
                started_stamp_utc_s=started_stamp, terminal=run["terminal"],
                delivery_confirmed=False, **durations)
            self.workflow_received = self.clock()
            if (started_stamp is not None and self.collection_started_stamp is not None
                    and self.collection_started_stamp-started_stamp > .5):
                self.partial = True
            if run["terminal"]:
                self.workflow["final_distance_m"] = self.distance
                self.workflow["distance_partial"] = self.partial
            self._record_delivery_confirmation()
            return True

    def accept_course(self, payload):
        with self.lock:
            if (payload.get("unity_session_id"), payload.get("reset_sequence")) != self.identity:
                return False
            for field in ("delivered", "package_attached", "collision_observed"):
                if type(payload.get(field)) is not bool:
                    raise ValueError("Invalid physical course observation")
            stamp = number(payload["stamp_utc_s"])
            if self.course_observation and stamp <= self.course_observation["stamp_utc_s"]:
                return False
            self.course_observation = dict(payload, received=self.clock())
            self._record_delivery_confirmation()
            return True

    def _record_delivery_confirmation(self):
        """Latch fresh matching evidence when received, independently of browser polling."""
        workflow = self.workflow
        physical = self.course_observation
        if workflow is None or physical is None or workflow["stage"] != "COMPLETE":
            return
        course_fresh = (self.clock()-physical["received"] <= .5
                        and 0 <= self.utc_clock()-physical["stamp_utc_s"] <= .5)
        workflow_fresh = abs(self.utc_clock()-workflow["stamp"]) <= .5
        if (course_fresh and workflow_fresh and physical["delivered"]
                and not physical["package_attached"] and not physical["collision_observed"]):
            workflow["delivery_confirmed"] = True

    def accept_inspection(self, payload):
        with self.lock:
            if (text(payload['session']), integer(payload['reset_sequence'])) != self.identity:
                return
            stamp = number(payload['stamp'])
            if not 0 <= self.utc_clock() - stamp <= 1.5:
                return
            if 'ppo' in payload:
                travel = payload['ppo']['clearance_m']
                if not isinstance(travel, list) or len(travel) != 16 or any(
                        not 0 <= number(value) <= 2 for value in travel):
                    raise ValueError('Invalid PPO travel inputs')
            if self.inspection is None or stamp > self.inspection['stamp']:
                self.inspection = payload

    def latest_inspection(self) -> Optional[Dict[str, Any]]:
        with self.lock:
            if self.inspection and 0 <= self.utc_clock() - self.inspection['stamp'] <= 1.5:
                return dict(self.inspection, last_hold=self.last_hold)
            return None

    def accept_diagnostic(self, payload):
        with self.lock:
            if self.identity is None or integer(payload.get("reset_sequence")) != self.identity[1]:
                return
            stamp = number(payload["stamp"])
            if self.sample is None or stamp < self.sample.stamp-.5:
                return
            state = text(payload.get("state"))
            reason = payload.get("reason")
            if reason is not None:
                text(reason)
            diagnostic: Dict[str, Any] = dict(state=state, reason=reason)
            if payload.get("run", {}).get("unity_session_id", self.identity[0]) != self.identity[0]:
                return
            if "planning_metrics" in payload:
                diagnostic["planning_total_s"] = number(payload["planning_metrics"]["total_seconds"])
                diagnostic["speed_limit"] = number(payload["speed_ceiling"])
            stats = payload.get("planner_stats")
            if stats is not None:
                diagnostic["planner_stats"] = planner_statistics(stats)
            if reason and reason not in ('MOVING', 'waiting_for_queue', 'ARRIVED', 'awaiting_confirmed_stop'):
                self.last_hold = dict(reason=reason, stamp=stamp)
            self.diagnostic = diagnostic
            self.diagnostic_received = self.clock()

    def accept_ppo_visual(self, payload: Dict[str, Any]) -> bool:
        if not isinstance(payload, dict):
            raise ValueError("Expected an object")
        identity = (text(payload["session"]), integer(payload["reset_sequence"]))
        with self.lock:
            if identity != self.identity:
                return False
            decoded = decode_ppo_visual(payload)
            if self.ppo_visual is not None and decoded["stamp"] < self.ppo_visual["stamp"]:
                return False
            self.ppo_visual = decoded
            self.ppo_visual_received = self.clock()
            return True

    def _ppo_visual_snapshot(self, now: float, stale: bool) -> Optional[Dict[str, Any]]:
        if self.ppo_visual is None or self.ppo_visual_received is None:
            return None
        age_s = max(0.0, now - self.ppo_visual_received)
        was_active = self.ppo_visual["active"]
        expired = was_active and age_s > 0.5
        ppo_stale = stale or expired
        effective_active = was_active and not ppo_stale
        is_wait = effective_active and self.ppo_visual["reason"] == "ppo_wait"
        if ppo_stale:
            status = "delayed"
        elif is_wait:
            status = "wait"
        elif effective_active:
            status = "active"
        else:
            status = "inactive"
        snapshot: Dict[str, Any] = dict(
            active=effective_active,
            wait=is_wait,
            stale=ppo_stale,
            status=status,
            reason=self.ppo_visual["reason"],
            age_s=age_s,
            stamp=self.ppo_visual["stamp"],
            slice_probs=list(self.ppo_visual["slice_probs"]) if effective_active and not is_wait else None,
        )
        if effective_active and "move_prob" in self.ppo_visual and "wait_prob" in self.ppo_visual:
            snapshot["move_prob"] = self.ppo_visual["move_prob"]
            snapshot["wait_prob"] = self.ppo_visual["wait_prob"]
        return snapshot

    def snapshot(self):
        with self.lock:
            now = self.clock()
            age = None if self.received is None or self.sample is None else max(
                0.0, now-self.received, self.utc_clock()-self.sample.stamp)
            stale = age is None or age > .5
            workflow = dict(self.workflow) if self.workflow else None
            if workflow and self.workflow_received is not None:
                workflow["age_s"] = now-self.workflow_received
                if not workflow["terminal"]:
                    for key in ("elapsed_wall_s", "navigation_elapsed_wall_s"):
                        if workflow.get(key) is not None and (key != "navigation_elapsed_wall_s" or workflow["stage"] != "DROPOFF"):
                            workflow[key] += now-self.workflow_received
            physical = self.course_observation
            # Package evidence has its own clock. Position updates cannot keep it fresh.
            if physical and (stale or now-physical["received"] > .5
                             or abs(self.utc_clock()-physical["stamp_utc_s"]) > .5):
                physical = None
            destination = workflow.get("destination") if workflow else None
            inspection = self.latest_inspection() if not stale else None
            policy = inspection.get("ppo") if inspection else None
            ppo_visual = self._ppo_visual_snapshot(now, stale)
            return dict(ppo_forward_m=policy["clearance_m"][0] if policy else None,
                        ppo_visual=ppo_visual,
                        schema_version=1, service_id=self.service_id, trial=self.identity,
                        layout_id=self.sample.layout_id if self.sample else None,
                        layout_revision=self.sample.layout_revision if self.sample else None,
                        position=self.sample.position if self.sample else None,
                        orientation=self.sample.orientation if self.sample else None,
                        source_stamp_utc_s=self.sample.stamp if self.sample else None,
                        source_age_s=age, stale=stale, motion="unavailable" if stale else self.motion,
                        speed_mps=None if stale else self.speed, heading_deg=None if stale else self.heading,
                        vertical_speed_mps=None if stale else self.vertical_speed,
                        distance_m=self.distance, distance_partial=self.partial,
                        distance_to_destination_m=math.dist(self.sample.position,destination) if self.sample and destination else None,
                        workflow=workflow, physical=physical,
                        diagnostic=self.diagnostic if self.diagnostic_received is not None and now-self.diagnostic_received <= .5 else None,
                        trail=[[list(p) for p in part] for part in self.trail],
                        history_omitted=self.history_omitted, warnings=list(self.warnings),
                        previous_summary=self.previous_summary)
