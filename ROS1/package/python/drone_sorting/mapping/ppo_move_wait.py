"""Opt-in shared-grid candidate. Only the movement owner executes Move or STOP.

The v1 28-vector and v2 32-vector match DronePolicyPilotAgent. Heading is a world steering
direction, not vehicle yaw; positive policy turns are clockwise (negative ROS Z).
"""
import math
from types import SimpleNamespace

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.mapping.occupancy_projection import project_loaded_grid
from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy
from drone_sorting.mapping.ppo_policy import build_visual_payload
from drone_sorting.mapping.ppo_recovery import RecoveryMemory
from drone_sorting.mapping.ppo_planner import PpoPlanner, wrap, MAX_TURN_RATE


class MoveWaitPlanner(PpoPlanner):
    """Keep simulation-time decisions running through intentional stopped waits."""

    def __init__(self, local_map, envelope, settings, policy=None):
        visual = bool(settings.get('visual', False))
        candidate = policy if policy is not None else PilotPolicy(settings['model'], inspect_distribution=visual)
        contract = settings.get('contract', 'shared_move_wait_v1')
        if contract not in ('shared_move_wait_v1', 'shared_move_wait_v2'):
            raise ValueError('Unknown Move/Wait contract')
        self.recovery_enabled = contract == 'shared_move_wait_v2'
        size = 32 if self.recovery_enabled else 28
        if not candidate.cnn or candidate.side != 48 or getattr(candidate, 'vector_size', 28) != size:
            raise ValueError('%s requires a %d-vector and 5x48x48 CNN' % (contract, size))
        if not math.isclose(settings['decision_s'], .1) or not .3 <= settings['speed'] <= 2.:
            raise ValueError('shared_move_wait_v1 requires 10 Hz decisions and speed 0.3..2 m/s')
        self.candidate_policy = candidate
        super().__init__(local_map, envelope, settings, policy=candidate)

    def reset(self):
        super().reset()
        self.recovery = RecoveryMemory()
        self.intentional_wait = False
        self.last_physical = None
        self.last_physical_time = None
        self.last_move = 0

    def pause(self):
        """Forget velocity across an external hold; keep the decision cadence.

        Canceled speculative work is reset by the worker generation protocol.
        An ordinary safety hold must not apply extra 100 ms turn budgets.
        """
        self.last_physical = None
        self.last_physical_time = None

    def navigation_vector(self, physical, destination, now):
        dx, dy = destination[0] - physical[0], destination[1] - physical[1]
        distance = math.hypot(dx, dy)
        bearing = -wrap(math.atan2(dy, dx) - self.heading)
        velocity = np.zeros(2, dtype=np.float32)
        if self.last_physical is not None and self.last_physical_time is not None and now > self.last_physical_time:
            velocity = ((np.asarray(physical[:2]) - self.last_physical[:2]) /
                        (now - self.last_physical_time))
        self.last_physical = np.asarray(physical)
        self.last_physical_time = now
        self.memory.record(physical, distance)
        trail = self.memory.features(physical, self.heading, distance)
        vector = np.concatenate((np.asarray((math.sin(bearing), math.cos(bearing),
            min(distance / 20., 1.), math.cos(self.heading), math.sin(self.heading),
            (max(.3, self.speed) - .3) / 1.7, velocity[0] / 2., velocity[1] / 2.,
            self.last_turn, self.last_move), dtype=np.float32), trail)).astype(np.float32)
        if self.recovery_enabled:
            self.recovery.record(physical, -self.heading, now, distance)
            vector = np.concatenate((vector, self.recovery.features()))
        return vector

    def plan(self, start, destination, now, evidence, *, physical=None):
        physical = start if physical is None else physical
        if not math.isfinite(now) or (self.last_call is not None and now < self.last_call):
            return PlanResult('HOLD', 'invalid_simulation_time')
        if self.destination != destination:
            self.reset()
            self.destination = destination
        # Intentional waiting is not the old 30-second movement stall. Failed
        # Move attempts still consume that budget; the controller's mission
        # timeout bounds a policy that waits forever.
        if self.intentional_wait and self.last_call is not None and self.anchor_time is not None:
            self.anchor_time += now - self.last_call
        if self.stalled(physical, now):
            return PlanResult('FAILED', 'ppo_no_progress')
        current = self.map.current
        if current is None or current.states.shape != (48, 48, 24) or current.velocity_indices is None:
            return PlanResult('HOLD', 'candidate_sensing_unavailable')
        clearance = ObservedClearance(SimpleNamespace(settings=self.map.settings,
                                      bounds=current.bounds), self.envelope, current)
        if not clearance.volume_free(physical) or not clearance.volume_free(start):
            return PlanResult('HOLD', 'start_envelope_not_observed_free')
        if self.heading is None:
            self.heading = math.atan2(destination[1] - physical[1], destination[0] - physical[0])
        if self.decision_due(now):
            pre_heading = self.heading
            vector = self.navigation_vector(physical, destination, now)
            channels = project_loaded_grid(current, physical[2], self.envelope)
            if self.visual and hasattr(self.candidate_policy, 'predict_distribution'):
                turn, move, mu_arr, log_sigma_arr, probs = self.candidate_policy.predict_distribution(
                    [vector[None], channels[None]])
                mu, log_sigma = float(mu_arr[0, 0]), float(log_sigma_arr[0, 0])
                wait_prob, move_prob = float(probs[0, 0]), float(probs[0, 1])
            else:
                turn, move = self.candidate_policy([vector[None], channels[None]])
                mu, log_sigma = float(turn[0, 0]) * 3., -20.
                wait_prob = 1. if int(move[0, 0]) == 0 else 0.
                move_prob = 1. - wait_prob
            self.last_turn, self.last_move = float(turn[0, 0]), int(move[0, 0])
            self.heading = wrap(pre_heading - self.last_turn * MAX_TURN_RATE * self.period)
            self.intentional_wait = self.last_move == 0
            self.last_decision = now
            self.decisions += 1
            if self.visual:
                self.last_visual = build_visual_payload(
                    pre_heading, self.last_turn, self.period, mu, log_sigma,
                    move_prob=move_prob, wait_prob=wait_prob)
        if self.intentional_wait:
            return PlanResult('HOLD', 'ppo_wait')
        if math.dist(start[:2], destination[:2]) <= self.goal_radius:
            end = (destination[0], destination[1], start[2])
            if clearance.sweep_free(start, end):
                self.last_visual = None
                return PlanResult('READY', 'ppo_final_approach', (start, end))
        end = (start[0] + self.segment * math.cos(self.heading),
               start[1] + self.segment * math.sin(self.heading), start[2])
        return PlanResult('READY', 'ppo_step', (start, end))
