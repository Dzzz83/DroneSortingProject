"""Fixed-heading warehouse motion in ROS world axes."""
import math


def axial_direction(start, end):
    """Return signed ROS axis, zero for rest and None for an invalid leg."""
    if len(start) != 3 or len(end) != 3 or not all(map(math.isfinite, (*start, *end))):
        return None
    changes = [i if b > a else -i for i, (a, b) in enumerate(zip(start, end), 1) if a != b]
    if len(changes) > 1:
        return None
    return changes[0] if changes else 0


def stopping_speed(remaining, previous, update_rate):
    """Limit one command plus normal braking to the approved distance ahead.

    Remaining starts at the last commanded endpoint. Any queued or unreported
    motion ends there, even if a Unity frame is delayed. The executor cannot
    coast beyond a segment. Solve v*dt + v²/(2*a) <= remaining for v.
    """
    acceleration = .25
    increment = acceleration/update_rate
    braking_limit = math.sqrt(increment**2 + 2*acceleration*remaining) - increment
    return min(.1, previous + increment, braking_limit)
