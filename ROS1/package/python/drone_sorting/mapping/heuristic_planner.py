"""Stateful axial wall bypass using occupancy corridors, without graph search."""
import math
from types import SimpleNamespace

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult


class HeuristicPlanner:
    # Match the runtime A*/D* Lite local-goal radius. Fresh evidence may allow less.
    maximum_forward_leg = 4.0

    def __init__(self, local_map, envelope, settings):
        self.map = local_map
        self.envelope = envelope
        self.step = settings['step_m']
        self.opening = settings['opening_m']
        self.divergence = settings['divergence_m']
        self.interval = settings['recovery_s']
        self.limit = settings['maximum_recoveries']
        self.reset()

    def reset(self):
        self.destination = None
        self.axis = None
        self.sign = 1
        self.side = -1  # RIGHT of a +Y leg is +X; see lateral_direction.
        self.bypass = False
        self.open_start = None
        self.best = math.inf
        self.elapsed = 0.
        self.last_time = None
        self.recoveries = 0
        self.physical = None

    def pause(self):
        self.last_time = None

    def observe(self, physical, destination, now):
        if self.destination != destination:
            self.reset()
            self.destination = destination
        self.physical = physical
        distance = math.dist(physical[:2], destination[:2])
        if distance <= self.best - .5:
            self.best = distance
            self.elapsed = 0.
            self.recoveries = 0
        elif self.last_time is not None and 0 <= now - self.last_time <= .5:
            self.elapsed += now - self.last_time
        self.last_time = now
        if self.elapsed >= self.interval:
            self.side *= -1
            self.recoveries += 1
            self.elapsed = 0.
            self.bypass = True
            self.open_start = None

    def lateral_direction(self):
        # RIGHT: +X for +Y, -Y for +X. LEFT is the opposite.
        if self.axis is None:
            raise ValueError('Bypass axis has not been selected')
        return (1 - self.axis, self.sign * self.side * (1 if self.axis == 0 else -1))

    def plan(self, start, destination, now, evidence):
        if self.recoveries >= self.limit:
            return PlanResult('FAILED', 'heuristic_no_progress')
        current = self.map.current
        if current is None:
            return PlanResult('HOLD', 'occupancy_unavailable')
        view = SimpleNamespace(settings=self.map.settings, bounds=current.bounds)
        clearance = ObservedClearance(view, self.envelope, current)
        if not clearance.volume_free(start):
            return PlanResult('HOLD', 'start_envelope_not_observed_free')
        if not self.bypass:
            delta = [destination[i] - start[i] for i in range(2)]
            self.axis = 1 if abs(delta[1]) >= abs(delta[0]) else 0
            self.sign = 1 if delta[self.axis] >= 0 else -1
        axis = self.axis
        if axis is None:
            return PlanResult('HOLD', 'heuristic_direction_unavailable')

        def endpoint(direction, distance):
            index, sign = direction
            point = list(start)
            point[index] += sign * distance
            return tuple(point)

        forward = endpoint((axis, self.sign), self.step)
        if not self.bypass:
            remaining = abs(destination[axis] - start[axis])
            forward = endpoint((axis, self.sign), min(self.step, remaining))
        forward_free = clearance.sweep_free(start, forward)

        def forward_route(reason):
            # Keep the short probe for avoidance decisions, but do not make it
            # a mandatory braking point in a clear corridor. Every candidate
            # checks the entire loaded sweep against this observation.
            distance = math.dist(start, forward)
            limit = min(self.maximum_forward_leg,
                        self.sign * (destination[axis] - start[axis]))
            end = forward
            while distance < limit:
                candidate_distance = min(distance + self.step, limit)
                candidate = endpoint((axis, self.sign), candidate_distance)
                if not clearance.sweep_free(start, candidate):
                    break
                distance = candidate_distance
                end = candidate
            return PlanResult('READY', reason, (start, end))

        if self.bypass:
            if (forward_free and self.physical is not None
                    and math.dist(self.physical[:2], destination[:2]) > self.best + self.divergence):
                self.bypass = False
                self.open_start = None
                return forward_route('heuristic_divergence_exit')
            if forward_free:
                if self.open_start is None:
                    self.open_start = self.physical
                if (self.physical is not None and self.open_start is not None
                        and math.dist(self.physical[:2], self.open_start[:2]) >= self.opening):
                    self.bypass = False
                    self.open_start = None
                    return forward_route('heuristic_opening')
            else:
                self.open_start = None
        elif forward_free:
            return forward_route('heuristic_forward')
        else:
            self.bypass = True
            # Prefer the safe tangent that reduces existing cross-track error.
            # Equal alignment retains the historical RIGHT preference.
            side_axis = 1 - axis
            delta = destination[side_axis] - start[side_axis]
            if abs(delta) >= self.step:
                toward = 1 if delta > 0 else -1
                candidate = endpoint((side_axis, toward), self.step)
                if clearance.sweep_free(start, candidate):
                    self.side = toward * self.sign * (1 if axis == 0 else -1)

        lateral = endpoint(self.lateral_direction(), self.step)
        if clearance.sweep_free(start, lateral):
            return PlanResult('READY', 'heuristic_bypass', (start, lateral))
        # Switch once at a blocked side; persistent traps are bounded by recovery.
        opposite = list(lateral)
        index = 1 - axis
        opposite[index] = 2 * start[index] - lateral[index]
        if not self.recoveries and clearance.sweep_free(start, tuple(opposite)):
            self.side *= -1
            self.open_start = None
            return PlanResult('READY', 'heuristic_alternative', (start, tuple(opposite)))
        return PlanResult('HOLD', 'heuristic_sides_blocked')
