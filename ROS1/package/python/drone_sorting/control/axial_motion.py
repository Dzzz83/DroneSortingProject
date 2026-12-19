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
