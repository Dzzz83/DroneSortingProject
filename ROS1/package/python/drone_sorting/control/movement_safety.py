"""Shared kinematic speed selection and short-horizon loaded collision prediction.

Positions and velocities use ROS warehouse axes. Only the controller authorizes
movement. Predictions never turn an occupied or unknown voxel into free space.
"""
import itertools
import math

import numpy as np


def along(start, direction, distance):
    return tuple(a + b * distance for a, b in zip(start, direction))


def route_visible(clearance, start, route, probe):
    """Follow known bends, extending only the final heading for short proposals."""
    for index, end in enumerate(route[1:], 1):
        length = math.dist(start, end)
        if not length:
            continue
        if length >= probe or index == len(route) - 1:
            direction = tuple((b - a) / length for a, b in zip(start, end))
            return clearance.sweep_free(start, along(start, direction, probe))
        if not clearance.sweep_free(start, end):
            return False
        probe -= length
        start = end
    return False


def normal_speed(clearance, start, route, ceiling, desired, latency, previous):
    """Reserve one response interval plus 250 ms of visible travel at the tip."""
    if desired is not None and (type(desired) not in (int, float)
                                or not math.isfinite(desired) or desired < 0):
        raise ValueError("invalid desired speed")
    limit = ceiling if desired is None else min(ceiling, desired)
    if not limit:
        return 0., "requested_wait"
    endpoint = route[1]
    distance = math.dist(start, endpoint)
    direction = tuple((b-a) / distance for a, b in zip(start, endpoint))
    # Probe beyond a short policy step so frequent decisions in an open aisle
    # do not themselves cause braking. This never extends the approved route.
    visible = .06
    for probe in (1.25, .6, .3, .15):
        if route_visible(clearance, start, route, probe):
            visible = probe
            break
    limits = [(limit, "requested" if desired is not None else "cruise"),
              (visible / (.25 + latency), "visibility"),
              (.7 / max(.01, latency), "latency")]
    # The loaded envelope already includes the mandatory clearance. Extra
    # lateral space beside a straight path does not change stopping distance.
    if len(route) > 2 and distance < .6:
        following = math.dist(endpoint, route[2])
        dot = sum(d*(b-a) for d, a, b in zip(direction, endpoint, route[2]))
        if dot < .7 * following:
            limits.append((.8, "bend"))
    speed, reason = min(limits)
    if 0 < previous < speed < previous * 1.03 and speed < limit:
        return previous, "steady"
    return speed, reason


class Traffic:
    """Continuous relative sweeps against individual moving voxels of one grid."""

    HORIZON = 1.25

    def __init__(self, grid, envelope, resolution):
        self.stamp = grid.stamp
        self.active = False
        indices = grid.velocity_indices
        if indices is None:
            return
        moving = grid.velocity_valid & np.any(grid.velocities != 0, axis=1)
        mask = moving[indices]
        cells = np.argwhere(mask)
        if not len(cells):
            return
        self.active = True
        self.velocity = grid.velocities[indices[mask]].astype(float)
        origins = (cells + grid.lower) * resolution
        # Expand by the loaded box so we can sweep just the root point.
        e = envelope
        self.low = origins - (e.half_x, e.half_y, e.above)
        self.high = origins + resolution + (e.half_x, e.half_y, e.below)

    def first_hit(self, start, end, age, duration, delay=0.):
        """Intersect the time intervals on X/Y/Z, including parallel motion."""
        if not self.active:
            return math.inf
        # Reserve 5 cm localization error and 10 cm/s velocity uncertainty.
        # A piece may start anywhere within the response window. Enclose
        # all corresponding mover positions without assuming a late start.
        margin = .05 + .1 * (age + duration + delay)
        drift = self.velocity * delay
        origin = start - self.velocity * age
        delta = np.subtract(end, start) - self.velocity * duration
        parallel = delta == 0
        divisor = np.where(parallel, 1., delta)
        a = (self.low + np.minimum(drift, 0.) - margin - origin) / divisor
        b = (self.high + np.maximum(drift, 0.) + margin - origin) / divisor
        outside = parallel & ((a > 0) | (b < 0))
        enter = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
        leave = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
        enter = np.maximum(0., enter)
        hit = ~outside.any(axis=1) & (enter <= np.minimum(1., leave))
        return float(enter[hit].min()) * duration if hit.any() else math.inf

    def threatened(self, position, age, legs, hold, delay=0.):
        """Include each unexecuted turn, then a possible stop at the tip."""
        if not self.active:
            return False
        for start, end, duration in legs:
            if math.isfinite(self.first_hit(start, end, age, duration, delay)):
                return True
            age += duration
            position = end
        return math.isfinite(self.first_hit(position, position, age, hold, delay))

    def escape(self, clearance, start, age, ceiling, dynamic, delay=0.):
        """Maximize time to contact, then separation. Recompute on each grid."""
        # All candidate legs share this start. When it already intersects
        # the prediction margin, even a zero-duration queue fails supervision.
        if self.first_hit(start, start, age, 0., delay) == 0.:
            return None
        best = None
        speeds = (ceiling, ceiling * .5) if dynamic else (ceiling,)
        for axes in itertools.product((-1, 0, 1), repeat=3):
            length = math.sqrt(sum(v*v for v in axes))
            if not length:
                continue
            direction = tuple(v / length for v in axes)
            for speed in speeds:
                for horizon in (self.HORIZON, .6, .25, .1, .04):
                    end = along(start, direction, speed * horizon)
                    if clearance.sweep_free(start, end):
                        break
                else:
                    continue
                hit = self.first_hit(start, end, age, horizon, delay)
                if math.isinf(hit) and horizon < self.HORIZON:
                    hit = horizon + self.first_hit(end, end, age + horizon, self.HORIZON - horizon, delay)
                at = end - self.velocity * (age + self.HORIZON)
                gap = np.maximum(self.low - at, at - self.high).max(axis=1).min()
                # Prefer level escapes when separation is within 10 cm.
                score = (hit, gap - (.1 if axes[2] else 0.), horizon, speed)
                if best is None or score > best[0]:
                    best = score, end, speed
        if best is None:
            return None
        score, end, speed = best
        return end, speed, math.isfinite(score[0])
