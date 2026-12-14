"""Short, exactly integrated axial speed ramps (metres and seconds).

Normal legs accelerate, cruise and brake to rest. Emergency cancellation remains
the executor's immediate STOP protocol, independent of this normal speed profile.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SpeedSegment:
    distance: float
    duration: float
    start_speed: float
    end_speed: float

    def time_remaining(self, distance: float) -> float:
        """Time to traverse the remaining tail of this constant-acceleration leg."""
        distance = min(self.distance, max(0.0, distance))
        acceleration = (self.end_speed - self.start_speed) / self.duration
        # v_end² = v_current² + 2*a*remaining; this also handles braking to zero.
        current = math.sqrt(max(0.0, self.end_speed**2 - 2 * acceleration * distance))
        return 2 * distance / (current + self.end_speed) if distance else 0.0


def next_segment(remaining: float, speed: float, ceiling: float,
                 horizon: float = .02) -> SpeedSegment:
    """Return the next phase of a trapezoidal speed profile ending at rest.

    Split at acceleration/cruise/braking boundaries so the wire segment needs
    only one constant acceleration. Never round away a short final leg.
    """
    if (not all(math.isfinite(v) for v in (remaining, speed, ceiling, horizon))
            or remaining <= 0 or speed < 0 or not 0 < ceiling <= 2 or horizon <= 0):
        raise ValueError('Invalid speed profile input')
    acceleration, braking = 1.0, 1.5
    if speed * speed > 2 * braking * remaining + 1e-7:
        raise ValueError('Insufficient normal stopping distance')
    peak = min(ceiling, math.sqrt((2 * acceleration * braking * remaining
                                 + braking * speed * speed) / (acceleration + braking)))
    # A microscopic phase boundary can collapse to the same Unity float32
    # coordinate. Skip that phase by cruising or braking slightly more gently,
    # preserving both the real start speed and the exact leg endpoint.
    phase_distance = (speed + peak) * abs(peak - speed) / (2 * min(acceleration, braking))
    at_peak = abs(speed - peak) <= 1e-7 or (speed > .001 and phase_distance < .00002)
    if not at_peak and speed > peak:
        # Above a lowered ceiling, slow before resuming cruise.
        slope = -braking
        duration = min(horizon, (speed - peak) / braking)
    elif not at_peak and speed < peak:
        slope = acceleration
        duration = min(horizon, (peak - speed) / acceleration)
    else:
        cruise_distance = remaining - speed * speed / (2 * braking)
        if cruise_distance > .00002:
            slope = 0.0
            duration = min(horizon, cruise_distance / speed)
        else:
            slope = -min(braking, speed * speed / (2 * remaining))
            duration = min(horizon, speed / -slope)
    end_speed = max(0.0, speed + slope * duration)
    distance = (speed + end_speed) * duration / 2
    return SpeedSegment(min(distance, remaining), duration, speed, end_speed)
