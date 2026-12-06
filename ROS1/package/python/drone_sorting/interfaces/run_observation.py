"""Observational run clocks; never participate in movement or mission decisions."""

import time
import uuid


class RunObservation:
    def __init__(self, workflow, destination, clock=time.monotonic, *, avoidance_mode=None):
        self.workflow = workflow
        self.destination = tuple(destination)
        self.clock = clock
        self.avoidance_mode = avoidance_mode
        self.producer_session_id = uuid.uuid4().hex
        self.identity = None
        self.started = None
        self.navigation_started = None
        self.navigation_finished = None
        self.finished = None
        self.started_stamp = None

    def bind(self, observation, *, allow_reset=False):
        session = observation.get("unity_session_id")
        sequence = observation.get("reset_sequence")
        if not isinstance(session, str) or not session or type(sequence) is not int:
            return
        identity = (session, sequence)
        if identity == self.identity:
            return
        if self.started is not None and not allow_reset:
            return
        self.identity = identity
        self.started = self.navigation_started = self.navigation_finished = self.finished = None
        self.started_stamp = None

    def snapshot(self, stage, is_started, stamp_utc_s):
        now = self.clock()
        if self.started is None and is_started:
            self.started, self.started_stamp = now, stamp_utc_s
        if self.navigation_started is None and stage in ("TRAVEL_TO_DROPOFF", "NAVIGATING"):
            self.navigation_started = now
        if self.navigation_started is not None and self.navigation_finished is None:
            if stage in ("DROPOFF", "ARRIVED", "COMPLETE", "FAILED"):
                self.navigation_finished = now
        if stage in ("COMPLETE", "ARRIVED", "FAILED") and self.finished is None:
            self.finished = now
        session, sequence = self.identity if self.identity else (None, None)
        return dict(
            schema_version=1, workflow=self.workflow, producer_session_id=self.producer_session_id,
            avoidance_mode=self.avoidance_mode,
            unity_session_id=session, reset_sequence=sequence, stage=stage,
            destination=self.destination, started_stamp_utc_s=self.started_stamp,
            elapsed_wall_s=None if self.started is None else
            (now if self.finished is None else self.finished)-self.started,
            navigation_elapsed_wall_s=None if self.navigation_started is None else
            (now if self.navigation_finished is None else self.navigation_finished)-self.navigation_started,
            terminal=self.finished is not None,
        )
