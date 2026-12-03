""" Travel to a destination, with optional initial ascent and arrival settling."""

from drone_sorting.mission.pickup_guidance import distance


class TravelGuidance:
    def __init__(self, destination, *, speed, timeout, arrival_tolerance,
                 ascent_phase, travel_phase, hover_phase=None, hover_time=0.0):
        self.destination = destination
        self.speed = speed
        self.timeout = timeout
        self.arrival_tolerance = arrival_tolerance
        self.ascent_phase = ascent_phase
        self.travel_phase = travel_phase
        self.hover_phase = hover_phase
        self.hover_time = hover_time
        self.phase = ascent_phase
        self.phase_started = None
        self.ascent_target = None
        self.hover_started = None
        self.is_finished = False
        self.failure_reason = None

    def update_command(self, position, now):
        if self.phase_started is None:
            self.phase_started = now
        if self.ascent_target is None:
            self.ascent_target = (position[0], position[1], self.destination[2])
        target = self.ascent_target if self.phase == self.ascent_phase else self.destination
        speed = self.speed
        if now - self.phase_started > self.timeout:
            self.failure_reason = ("observation_access_timeout" if self.hover_phase
                                   else "delivery_timeout")
            target, speed = position, 0.0
        elif distance(position, target) <= self.arrival_tolerance:
            speed = 0.0
            if self.phase == self.ascent_phase:
                self.phase = self.travel_phase
                self.phase_started = now
            elif self.phase == self.travel_phase and self.hover_phase:
                self.phase = self.hover_phase
                self.phase_started = now
                self.hover_started = now
            elif self.hover_started is None and self.hover_phase:
                self.hover_started = now
            elif not self.hover_phase or now - self.hover_started >= self.hover_time:
                self.is_finished = True
        elif self.phase == self.hover_phase:
            self.hover_started = None
        return {"target": target, "speed": speed, "action": "", "phase": self.phase,
                "reason": self.failure_reason}
