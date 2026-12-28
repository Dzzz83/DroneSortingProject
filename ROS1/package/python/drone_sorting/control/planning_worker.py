"""Bounded route proposals. This worker never authorizes or publishes movement."""
from collections import deque
from copy import copy
from dataclasses import dataclass
import threading
import time
from typing import Any, Optional

from drone_sorting.mapping.dstar_lite import DStarLite
from drone_sorting.mapping.heuristic_planner import HeuristicPlanner
from drone_sorting.mapping.local_goals import LocalGoalPlanner
from drone_sorting.mapping.local_planner import LocalPlanner, PlanResult
from drone_sorting.mapping.occupancy import apply_motion_hazard
from drone_sorting.mapping.transformer import TransformerPlanner
from drone_sorting.mapping.ppo_planner import PpoPlanner
from drone_sorting.mapping.ppo_move_wait import MoveWaitPlanner
from drone_sorting.mapping.ppo_traffic import TrafficPpoPlanner


@dataclass(frozen=True)
class PlanningRequest:
    number: int
    identity: tuple
    anchor: tuple
    goal: tuple
    target: tuple  # mission target; goal may pin the applied float32 altitude
    physical: tuple
    plan_time: float
    requested_time: float  # ROS authorization clock, separate from PPO simulation time
    observed_time: float  # monotonic wall time, for heuristic progress only
    local_map: Any       # shallow snapshot; evidence arrays are immutable
    envelope: Any
    reactive_generation: int
    paused: bool
    travel_speed: Optional[float] = None
    queue_seconds: Optional[float] = None


@dataclass(frozen=True)
class PlanningCompletion:
    request: PlanningRequest
    result: PlanResult
    seconds: float
    startup_seconds: float
    planner: Any
    stats: Optional[dict]
    started_wall: float
    ppo_visual: Optional[dict] = None


class PlanningEngine:
    """Mutable planner state belongs exclusively to the worker thread."""

    def __init__(self, algorithm, tuning, speed, max_expansions, ppo_visual=False):
        self.algorithm = algorithm
        self.tuning = dict(tuning)
        self.speed = speed
        self.max_expansions = max_expansions
        self.ppo_visual = bool(ppo_visual)
        self.planner = None
        self.assembly = None
        self.generation = None

    def observe(self, observation):
        epoch, assembly, generation, physical, goal, stamp, paused = observation
        if (epoch is None or not isinstance(self.planner, HeuristicPlanner)
                or self.assembly != (*epoch, *assembly)):
            return
        if generation != self.generation:
            return
        if paused:
            self.planner.pause()
        elif self.planner.last_time is None or stamp > self.planner.last_time:
            self.planner.observe(physical, goal, stamp)

    def __call__(self, request):
        local_map = request.local_map
        assembly = (local_map.session, local_map.reset_sequence, local_map.loaded, local_map.boxes)
        startup_seconds = 0.
        if self.planner is None or self.assembly != assembly:
            if self.algorithm == 'heuristic':
                self.planner = HeuristicPlanner(local_map, request.envelope, self.tuning)
            elif self.algorithm == 'transformer':
                started = time.perf_counter()
                self.planner = TransformerPlanner(local_map, request.envelope, {**self.tuning, 'speed': self.speed})
                startup_seconds = time.perf_counter() - started
            elif self.algorithm == 'ppo':
                started = time.perf_counter()
                contract = str(self.tuning.get('contract', 'traffic_v1'))
                planner_types = {
                    'shared_move_wait_v1': MoveWaitPlanner,
                    'shared_move_wait_v2': MoveWaitPlanner,
                    'traffic_v1': TrafficPpoPlanner,
                }
                if contract not in planner_types:
                    raise ValueError('Unknown PPO contract')
                planner_type = planner_types[contract]
                self.planner = planner_type(
                    local_map, request.envelope,
                    {**self.tuning, 'speed': self.speed, 'visual': self.ppo_visual})
                startup_seconds = time.perf_counter() - started
            elif self.algorithm == 'dstar_lite':
                self.planner = LocalGoalPlanner(DStarLite(local_map, request.envelope, self.max_expansions), radius=4.)
            else:
                self.planner = LocalGoalPlanner(LocalPlanner(local_map, request.envelope), radius=4.)
            self.assembly = assembly
        planner = self.planner
        reactive = isinstance(planner, (HeuristicPlanner, PpoPlanner))
        if self.generation != request.reactive_generation:
            # A canceled speculative call may have advanced local-goal/visited
            # bookkeeping from a join point that was never reached. Retain grid
            # memory across ordinary STOP, but discard state from canceled work.
            if isinstance(planner, TrafficPpoPlanner):
                planner.cancel()
            elif reactive:
                if isinstance(planner, MoveWaitPlanner) and planner.recovery_enabled and planner.destination == request.goal:
                    recovery, heading = planner.recovery, planner.heading
                    planner.reset()
                    planner.recovery = recovery
                    planner.destination = request.goal
                    planner.heading = heading
                else:
                    planner.reset()
            elif isinstance(planner, LocalGoalPlanner) and self.generation is not None:
                planner.reset('canceled_proposal')
        self.generation = request.reactive_generation
        if reactive:
            planner.map = local_map
        elif isinstance(planner, LocalGoalPlanner):
            planner.planner.map = local_map
        if isinstance(planner, HeuristicPlanner):
            if request.paused:
                planner.pause()
            if planner.last_time is None or request.observed_time > planner.last_time:
                planner.observe(request.physical, request.target, request.observed_time)
        evidence = local_map.current if reactive else local_map.memory()
        if not isinstance(planner, PpoPlanner) and hasattr(local_map, 'motion_hazard'):
            hazard = local_map.motion_hazard(
                request.anchor[2] - request.envelope.below,
                request.anchor[2] + request.envelope.above,
            )
            if hazard is not None:
                evidence = apply_motion_hazard(
                    evidence, hazard,
                    keep_clear=request.anchor, envelope=request.envelope,
                    resolution=local_map.settings.resolution,
                )
                if isinstance(planner, HeuristicPlanner):
                    planner.map = copy(local_map)
                    planner.map.current = evidence
        started = time.perf_counter()
        if isinstance(planner, MoveWaitPlanner) and request.paused:
            planner.pause()
        if isinstance(planner, PpoPlanner) and request.travel_speed is not None:
            planner.speed = request.travel_speed
        if isinstance(planner, (TrafficPpoPlanner, TransformerPlanner)):
            planner.queue_seconds = request.queue_seconds
            planner.evidence_age = request.requested_time - local_map.stamp
        if isinstance(planner, PpoPlanner):
            result = planner.plan(request.anchor, request.goal, request.plan_time, evidence, physical=request.physical)
        else:
            result = planner.plan(request.anchor, request.goal, request.plan_time, evidence)
        seconds = time.perf_counter() - started
        stats = None
        # Publish detached display state. The controller must never call mutating
        # planner methods or read the worker's live search dictionaries.
        if isinstance(planner, LocalGoalPlanner):
            display = copy(planner)
            display.planner = copy(planner.planner)
            search = planner.planner
            stats = dict(search.stats) if isinstance(search, DStarLite) else dict(expanded=result.expanded)
            stats.update(raw_path=result.raw_path, smoothed_path=result.path,
                         smoothing_seconds=result.smoothing_seconds)
        else:
            display = copy(planner)
        ppo_visual = None
        if self.ppo_visual and isinstance(planner, PpoPlanner) and planner.last_visual is not None:
            ppo_visual = copy(planner.last_visual)
            ppo_visual['slice_probs'] = list(ppo_visual['slice_probs'])
        return PlanningCompletion(request, result, seconds, startup_seconds, display, stats, started, ppo_visual)


class PlanningWorker:
    """One running job, one replaceable pending job, at most two completions.

    Cancellation discards proposals; it cannot interrupt Python/native planner
    code. A daemon plus bounded shutdown prevents a stuck planner blocking STOP
    or process exit. No worker callback ever takes the movement lock.
    """

    def __init__(self, compute: PlanningEngine, wake: threading.Event):
        self.compute = compute
        self.wake = wake
        self.condition = threading.Condition()
        self.pending = None
        self.observation = None
        self.observation_error = None
        self.completed = deque(maxlen=2)
        self.closed = False
        self.thread = None

    def submit(self, request):
        with self.condition:
            if self.closed:
                return
            self.pending = request
            if self.thread is None:
                self.thread = threading.Thread(target=self._run, name='navigation-planner', daemon=True)
                self.thread.start()
            self.condition.notify()

    def observe(self, observation):
        with self.condition:
            if not self.closed:
                self.observation = observation
                self.condition.notify()

    def cancel_pending(self):
        with self.condition:
            self.pending = None

    def take(self):
        with self.condition:
            completed = list(self.completed)
            self.completed.clear()
            return completed

    def take_observation_error(self):
        with self.condition:
            error, self.observation_error = self.observation_error, None
            return error

    def _run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.pending is not None or self.observation is not None)
                if self.closed:
                    return
                request, self.pending = self.pending, None
                observation, self.observation = self.observation, None
            if observation is not None:
                try:
                    self.compute.observe(observation)
                except Exception as error:
                    with self.condition:
                        self.observation_error = (observation[:3], str(error))
                    self.wake.set()
            if request is None:
                continue
            started = time.perf_counter()
            try:
                completion = self.compute(request)
            except Exception as error:
                completion = PlanningCompletion(request, PlanResult('FAILED', 'planner_error: ' + str(error)),
                                                time.perf_counter() - started, 0., None, None, started)
            with self.condition:
                if self.closed:
                    return
                self.completed.append(completion)
            self.wake.set()

    def close(self, timeout=.2):
        with self.condition:
            self.closed = True
            self.pending = None
            self.observation = None
            self.observation_error = None
            self.completed.clear()
            self.condition.notify_all()
        if self.thread is not None:
            self.thread.join(timeout)
