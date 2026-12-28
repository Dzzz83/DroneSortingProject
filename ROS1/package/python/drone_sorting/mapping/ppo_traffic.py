"""Round 7 PPO steering ("traffic_v1"): 0.6-2.0 m/s among moving obstacles.

Predicts where moving obstacles will be if they
keep their published velocity. Training computes the same values in TrafficSensing.cs.
"""
import math
from types import SimpleNamespace
from typing import Any, Dict

import numpy as np

from drone_sorting.mapping.ppo_planner import PpoPlanner
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.mapping.ppo_policy import (
    DIRECTIONS, TRAINED_SPEEDS, TRAVEL_STEP, OnnxPolicy, free_travel, observation,
)

TRAVEL_RANGE = 3.
SPEEDS = TRAINED_SPEEDS
HOLD_SECONDS, HOLD_STEP = 3., .1
SIZE = 2 * DIRECTIONS + 6
INPUTS = SIZE + 5 + DIRECTIONS + 2


class Movers:
    """Moving cells of one snapshot, grouped by velocity."""

    def __init__(self, evidence, envelope, resolution):
        self.envelope, self.resolution = envelope, resolution
        self.groups = []
        if evidence.velocity_indices is None:
            return
        moving = (evidence.states == 2) & (evidence.velocity_indices > 0)
        cells = np.argwhere(moving)
        if not len(cells):
            return
        indices = evidence.velocity_indices[moving]
        for index in np.unique(indices):
            velocity = evidence.velocities[index].astype(float)
            if evidence.velocity_valid[index] and velocity.any():
                self.groups.append((velocity, cells[indices == index] + np.array(evidence.lower)))

    def hits(self, points, seconds):
        """For each (point, time): would the loaded box there touch a mover by then?"""
        e, r = self.envelope, self.resolution
        epsilon = 1e-4 * r  # as TrafficSensing.cs: float32 positions on a cell edge
        result = np.zeros(len(points), dtype=bool)
        for velocity, cells in self.groups:
            at = points - velocity * seconds[:, None]
            low = np.floor((at - (e.half_x, e.half_y, e.below)) / r + epsilon)
            high = np.ceil((at + (e.half_x, e.half_y, e.above)) / r - epsilon) - 1
            # Movers are solid boxes, so their cell bounds are enough, as in training.
            lo, hi = cells.min(axis=0), cells.max(axis=0)
            result |= np.all((low <= hi) & (high >= lo), axis=1)
        return result

    def nearest(self, position, heading, lag):
        """Seen, then offset (/6 m) and velocity (/2 m/s) of the closest mover at the drone's
        height, each as ahead and to the right."""
        e, r, best, result = self.envelope, self.resolution, math.inf, np.zeros(5)
        ahead = np.array((math.cos(heading), math.sin(heading)))
        right = np.array((ahead[1], -ahead[0]))
        for velocity, cells in self.groups:
            lo, hi = cells.min(axis=0) * r, (cells.max(axis=0) + 1) * r
            if hi[2] <= position[2] - e.below or lo[2] >= position[2] + e.above:
                continue
            at = np.array(position[:2]) - velocity[:2] * lag
            gap = np.clip(at, lo[:2], hi[:2]) - at
            distance = float(gap @ gap)
            if distance < best:
                best = distance
                motion = np.clip((velocity[:2] @ ahead / 2., velocity[:2] @ right / 2.), -1.5, 1.5)
                result = np.array((1., gap @ ahead / 6., gap @ right / 6., *motion))
        return result


def predictions(movers, static_travel, position, heading, speed, lag):
    """Free travel per direction with movers under way, seconds it can stay, nearest mover."""
    steps = np.arange(1, round(TRAVEL_RANGE / TRAVEL_STEP) + 1) * TRAVEL_STEP
    angles = heading - np.arange(DIRECTIONS) * 2 * math.pi / DIRECTIONS
    offsets = np.stack((np.outer(np.cos(angles), steps), np.outer(np.sin(angles), steps),
                        np.zeros((DIRECTIONS, len(steps)))), axis=2)
    hit = movers.hits((np.asarray(position) + offsets).reshape(-1, 3), np.tile(steps / speed + lag, DIRECTIONS))
    free = np.cumprod(~hit.reshape(DIRECTIONS, -1), axis=1).sum(axis=1) * TRAVEL_STEP
    times = np.arange(1, round(HOLD_SECONDS / HOLD_STEP) + 1) * HOLD_STEP
    still = np.cumprod(~movers.hits(np.tile(np.asarray(position, float), (len(times), 1)), times + lag)).mean()
    return np.concatenate((np.minimum(free, static_travel) / TRAVEL_RANGE, (still,),
                           movers.nearest(position, heading, lag)))


class TrafficPpoPlanner(PpoPlanner):
    """Steering with traffic inputs. Movement approval is unchanged."""

    evidence_age = 0.

    def __init__(self, local_map, envelope, settings, policy=None):
        if not SPEEDS[0] - 1e-6 <= settings['speed'] <= SPEEDS[1] + 1e-6:
            raise ValueError('traffic_v1 was trained for %.1f-%.1f m/s' % SPEEDS)
        self.approach_wait = bool(settings.get('approach_wait', False))
        super().__init__(local_map, envelope, settings, policy)

    def reset(self):
        super().reset()
        self.approach_target = None
        self.approach_pending = False
        self.approach_review = None
        self.wait_started = None

    def select_approach(self, start, physical, destination, clearance):
        """A useful guidance target must pass the same sweep used to retain it."""
        dx, dy = destination[0] - start[0], destination[1] - start[1]
        distance = math.hypot(dx, dy)
        minimum = self.goal_radius + self.segment
        if distance <= minimum:
            return None
        direction = (dx / distance, dy / distance)
        length = min(TRAVEL_RANGE, distance)
        while length > minimum:
            candidate = (start[0] + length * direction[0],
                         start[1] + length * direction[1], start[2])
            if (math.dist(physical, candidate) > minimum
                    and clearance.sweep_free(start, candidate)):
                return candidate
            length -= TRAVEL_STEP
        return None

    def steering_target(self, start, destination):
        # A queue tip may reach the target before physical feedback does.
        if self.approach_target is not None and math.dist(start, self.approach_target) > self.goal_radius:
            return self.approach_target
        return destination

    def plan(self, start, destination, now, evidence, *, physical=None):
        self.approach_review = None
        if not self.approach_wait:
            return super().plan(start, destination, now, evidence, physical=physical)
        physical = start if physical is None else physical
        if self.destination != destination:
            self.reset()
            self.destination = destination
        current = self.map.current
        if current is None:
            return PlanResult('HOLD', 'occupancy_unavailable')
        view = SimpleNamespace(settings=self.map.settings, bounds=current.bounds)
        clearance = ObservedClearance(view, self.envelope, current)
        if not clearance.volume_free(start) or not clearance.volume_free(physical):
            return PlanResult('HOLD', 'start_envelope_not_observed_free')
        movers = Movers(current, self.envelope, self.map.settings.resolution)
        static = without_movers(clearance, current, self.map.settings, self.envelope) if movers.groups else clearance
        review: Dict[str, Any] = dict(simulation_time=now, grid_sequence=self.map.sequence,
                      previous_target=self.approach_target, removal=None,
                      anchor=list(start), physical=list(physical))
        self.approach_review = review
        if self.approach_target is not None:
            if math.dist(physical, self.approach_target) <= self.goal_radius:
                review['removal'] = 'physical_arrival'
                self.approach_target = None
                self.approach_pending = False
            elif not static.sweep_free(start, self.approach_target):
                review['removal'] = 'sweep_not_observed_free'
                self.approach_target = None
                self.approach_pending = True
        target = self.approach_target or destination
        dx, dy = target[0] - start[0], target[1] - start[1]
        distance = math.hypot(dx, dy)
        waiting = False
        if distance > self.goal_radius and movers.groups:
            heading = math.atan2(dy, dx)
            travel = free_travel(static, start, heading, TRAVEL_RANGE)
            queued = self.queue_seconds
            if queued is None:
                queued = math.dist(start, physical) / self.speed
            ahead = predictions(movers, travel, start, heading, self.speed,
                                max(0., self.evidence_age) + queued)
            # Prefer a bounded wait when a currently observed route is shortened
            # by traffic. The controller still checks threats to the hover and
            # can STOP/escape independently; this prediction authorizes nothing.
            required = min(1., distance)
            waiting = bool(travel[0] >= required and ahead[0] * TRAVEL_RANGE < required
                           and ahead[DIRECTIONS] >= 1.)
            review.update(static_travel_m=float(travel[0]),
                          predicted_travel_m=float(ahead[0] * TRAVEL_RANGE),
                          hold_seconds=float(ahead[DIRECTIONS] * HOLD_SECONDS))
        if waiting:
            self.approach_pending = True
        if self.approach_pending and self.approach_target is None:
            self.approach_target = self.select_approach(start, physical, destination, static)
            # Waiting does not require an available waypoint. Reconsider the
            # intended approach on resumption, when the next capture may reveal it.
            self.approach_pending = waiting or self.approach_target is not None
        review.update(target=self.approach_target, waiting=waiting)
        if waiting:
            if self.wait_started is None:
                self.wait_started = now
            self.last_visual = None
            self.policy_review = None
            if now - self.wait_started >= self.stall_limit:
                return PlanResult('FAILED', 'ppo_traffic_wait_timeout')
            return PlanResult('HOLD', 'ppo_wait')
        self.wait_started = None
        return super().plan(start, destination, now, evidence, physical=physical)

    @staticmethod
    def load_policy(path, inspect_distribution=False):
        return OnnxPolicy(path, sizes=(INPUTS,), inspect_distribution=inspect_distribution)

    def cancel(self):
        """Keep the trip memory: a stop for traffic is part of the same trip."""
        self.last_decision = None
        self.last_visual = None

    def inputs(self, clearance, current, start, physical, bearing, distance, trail):
        travel = free_travel(clearance, start, self.heading, TRAVEL_RANGE)
        movers = Movers(current, self.envelope, self.map.settings.resolution)
        static = travel
        if movers.groups:
            static = free_travel(without_movers(clearance, current, self.map.settings, self.envelope),
                                 start, self.heading, TRAVEL_RANGE)
        # The snapshot is this old by the time the drone reaches `start`, the tip of its queue.
        queued = self.queue_seconds
        if queued is None:
            queued = math.dist(start, physical) / self.speed
        lag = max(0., self.evidence_age) + queued
        ahead = predictions(movers, static, start, self.heading, self.speed, lag)
        self.last_inputs = travel, trail
        base = observation(travel, bearing, distance, self.speed, self.last_turn, SPEEDS, TRAVEL_RANGE)
        return np.concatenate((base[:DIRECTIONS], ahead, base[DIRECTIONS:], trail)).astype(np.float32)


def without_movers(clearance, evidence, settings, envelope):
    """The same clearance query with moving cells taken as free."""
    result = object.__new__(type(clearance))
    result.__dict__.update(clearance.__dict__, checked={})
    valid = evidence.velocity_valid[evidence.velocity_indices]
    moving = (evidence.velocity_indices > 0) & valid
    free = (evidence.free_mask | moving).astype(np.int32)
    result.prefix = np.pad(free, ((1, 0),) * 3).cumsum(0).cumsum(1).cumsum(2)
    return result
