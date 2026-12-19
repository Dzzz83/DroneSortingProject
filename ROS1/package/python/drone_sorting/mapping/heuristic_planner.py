"""Goal-relative wall bypass using occupancy corridors, without graph search."""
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
        self.origin = None
        self.right = None
        self.last_probe = None
        self.side = 1  # Prefer right on a tie.
        self.bypass = False
        self.open_start = None
        self.best = math.inf
        self.elapsed = 0.
        self.last_time = None
        self.recoveries = 0
        self.physical = None

    def pause(self):
        self.last_time = None
        self.open_start = None

    def observe(self, physical, destination, now):
        if self.destination != destination:
            self.reset()
            self.destination = destination
            self.origin = physical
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

    def _preferred_side(self, start, destination):
        """Reduce signed cross-track error from the original start-to-goal line."""
        if self.origin is None:
            return 1
        dx = destination[0] - self.origin[0]
        dy = destination[1] - self.origin[1]
        length = math.hypot(dx, dy)
        if not length:
            return 1
        offset = ((start[0] - self.origin[0]) * dy - (start[1] - self.origin[1]) * dx) / length
        return -1 if offset >= self.step else 1

    def _opening_confirmed(self):
        if self.physical is None or self.right is None:
            return False
        if self.open_start is None:
            self.open_start = self.physical
        # Only displacement along the latched tangent counts, never commands
        # waiting in the queue, forward drift or travel in the opposite direction.
        lateral = sum((self.physical[i] - self.open_start[i]) * self.right[i] for i in range(2))
        return self.side * lateral >= self.opening

    def _bypass_step(self, start, side, clearance):
        if self.right is None:
            return None
        x, y = self.right
        # A perpendicular step can point into a flat wall at oblique incidence.
        # Also try its dominant component along the voxel face on that side.
        tangent = (math.copysign(1., x), 0.) if abs(x) >= abs(y) else (0., math.copysign(1., y))
        for dx, dy in ((x, y), tangent):
            end = (start[0] + side * self.step * dx, start[1] + side * self.step * dy, start[2])
            if clearance.sweep_free(start, end):
                return end
        return None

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
        dx, dy = destination[0] - start[0], destination[1] - start[1]
        remaining = math.hypot(dx, dy)
        if not remaining or destination[2] != start[2]:
            return PlanResult('HOLD', 'heuristic_direction_unavailable')
        heading = (dx / remaining, dy / remaining)
        if not self.bypass or self.right is None:
            # In ROS XY, right of +Y is +X. Freeze this frame during a bypass.
            self.right = (heading[1], -heading[0])

        def endpoint(distance):
            if distance >= remaining:
                return destination
            return (start[0] + distance * heading[0], start[1] + distance * heading[1], start[2])

        distance = min(self.step, remaining)
        forward = endpoint(distance)
        self.last_probe = dict(endpoint=forward, free=clearance.sweep_free(start, forward))
        if self.last_probe['free']:
            reason = 'heuristic_forward'
            if self.bypass and remaining > self.step:
                if (self.physical is not None
                        and math.dist(self.physical[:2], destination[:2]) > self.best + self.divergence):
                    reason = 'heuristic_divergence_exit'
                elif self._opening_confirmed():
                    reason = 'heuristic_opening'
                else:
                    return self._lateral_route(start, clearance)

            self.bypass = False
            self.open_start = None
            limit = min(self.maximum_forward_leg, remaining)
            while distance < limit:
                distance = min(distance + self.step, limit)
                candidate = endpoint(distance)
                if not clearance.sweep_free(start, candidate):
                    break
                forward = candidate
            return PlanResult('READY', reason, (start, forward))

        self.open_start = None
        if not self.bypass:
            self.bypass = True
            if not self.recoveries:
                self.side = self._preferred_side(start, destination)
        return self._lateral_route(start, clearance)

    def _lateral_route(self, start, clearance):
        lateral = self._bypass_step(start, self.side, clearance)
        if lateral is not None:
            return PlanResult('READY', 'heuristic_bypass', (start, lateral))
        if not self.recoveries:
            opposite = self._bypass_step(start, -self.side, clearance)
            if opposite is not None:
                self.side *= -1
                self.open_start = None
                return PlanResult('READY', 'heuristic_alternative', (start, opposite))
        return PlanResult('HOLD', 'heuristic_sides_blocked')
