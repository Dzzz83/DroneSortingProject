"""Lower and release, then settle with optional physical placement confirmation."""

import math

from drone_sorting.mission.pickup_guidance import distance


class DropoffGuidance:
    def __init__(self, settings, arrival_tolerance, *, require_delivery_confirmation=False,
                 delivery_confirmation_timeout=10.0):
        if type(require_delivery_confirmation) is not bool:
            raise ValueError("require_delivery_confirmation must be a boolean")
        if (type(delivery_confirmation_timeout) not in (int, float)
                or not math.isfinite(delivery_confirmation_timeout)
                or delivery_confirmation_timeout <= 0
                or (require_delivery_confirmation and delivery_confirmation_timeout <= settings.settle_time)):
            raise ValueError("delivery_confirmation_timeout must be positive, finite and exceed settle_time when required")
        self.settings = settings
        self.require_delivery_confirmation = require_delivery_confirmation
        self.delivery_confirmation_timeout = delivery_confirmation_timeout
        self.arrival_tolerance = arrival_tolerance
        self.phase = "LOWER"
        self.phase_started = None
        self.reason = None

    def acknowledge(self, status, now):
        if self.phase == "WAIT_FOR_DROP" and status == "DROP_DONE":
            self.phase, self.phase_started = "SETTLE", now

    def update_command(self, position, now, delivery_confirmed=False):
        if self.phase_started is None:
            self.phase_started = now
        elapsed = now - self.phase_started
        target, speed, action = position, 0.0, ""
        if self.phase == "LOWER":
            settings = self.settings
            target = (settings.dropoff_x, settings.dropoff_y, settings.release_height)
            speed = settings.lowering_speed
            if elapsed > settings.travel_timeout:
                self.phase, self.reason = "FAILED", "delivery_timeout"
                target, speed = position, 0.0
            elif distance(position, target) <= self.arrival_tolerance:
                self.phase, self.phase_started = "WAIT_FOR_DROP", now
                target, speed, action = position, 0.0, "DROP"
        elif self.phase == "WAIT_FOR_DROP" and elapsed > self.settings.drop_timeout:
            self.phase, self.reason = "FAILED", "drop_timeout"
        elif self.phase == "SETTLE":
            if self.require_delivery_confirmation and elapsed > self.delivery_confirmation_timeout:
                self.phase, self.reason = "FAILED", "delivery_confirmation_timeout"
            elif elapsed >= self.settings.settle_time and (
                    not self.require_delivery_confirmation or delivery_confirmed):
                self.phase = "COMPLETE"
        return {"target": target, "speed": speed, "action": action,
                "phase": self.phase, "reason": self.reason}
