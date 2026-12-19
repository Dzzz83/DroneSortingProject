"""Single movement publisher for occupancy-based kinematic warehouse navigation."""
import json
import math
import threading
from typing import Any, Dict
import time
from types import SimpleNamespace
import rospy
from std_msgs.msg import String, Bool
from drone_sorting.control.approved_trajectory import InsufficientTrajectoryTime
from drone_sorting.control.diagnostics import Diagnostics
from drone_sorting.control.axial_motion import axial_direction
from drone_sorting.control.path_approval import PathApproval
from drone_sorting.control.trajectory_execution import TrajectoryExecution
from drone_sorting.interfaces.movement_request import MovementRequest
from drone_sorting.interfaces import ros_topics
from drone_sorting.interfaces.parameters import read_bool, read_float, read_float_list
from drone_sorting.interfaces.run_observation import RunObservation
from drone_sorting.mapping.occupancy import OccupancyMap
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.mapping.local_goals import LocalGoalPlanner
from drone_sorting.mapping.heuristic_planner import HeuristicPlanner
from drone_sorting.mapping.ppo_planner import PpoPlanner
from drone_sorting.mapping.dstar_lite import DStarLite

class MotionController:

    def __init__(self):
        self.algorithm = rospy.get_param('~algorithm', 'astar')
        if self.algorithm not in ('astar', 'heuristic', 'dstar_lite', 'ppo'):
            raise ValueError('algorithm must be astar, heuristic, dstar_lite or ppo')
        self.tuning = {}
        self.dstar_max_expansions = 4000
        self.ppo_settings: dict = {}
        if self.algorithm == 'heuristic':
            defaults = dict(step_m=.25, opening_m=.5, divergence_m=2.5, recovery_s=30., maximum_recoveries=4)
            self.tuning = rospy.get_param('~heuristic', defaults)
            if not isinstance(self.tuning, dict) or set(self.tuning) != set(defaults):
                raise ValueError('Invalid heuristic tuning keys')
            for key, value in self.tuning.items():
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError('Invalid heuristic tuning: ' + key)
            if not .025 <= self.tuning['step_m'] <= .5 or not .25 <= self.tuning['opening_m'] <= 2:
                raise ValueError('Heuristic step/opening exceeds local coverage')
            if self.tuning['recovery_s'] * self.tuning['maximum_recoveries'] > 300:
                raise ValueError('Heuristic recovery budget exceeds 300 active seconds')
            if type(self.tuning['maximum_recoveries']) is not int:
                raise ValueError('maximum_recoveries must be an integer')
        if self.algorithm == 'dstar_lite':
            self.tuning = rospy.get_param('~dstar_lite', dict(max_expansions=4000))
            if (not isinstance(self.tuning, dict) or set(self.tuning) != {'max_expansions'}
                    or type(self.tuning['max_expansions']) is not int
                    or self.tuning['max_expansions'] <= 0):
                raise ValueError('Invalid D* Lite tuning: max_expansions must be a positive integer')
            self.dstar_max_expansions = int(self.tuning['max_expansions'])
        if self.algorithm == 'ppo':
            defaults: Dict[str, Any] = dict(model='', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)
            self.tuning = rospy.get_param('~ppo', defaults)
            if not isinstance(self.tuning, dict) or set(self.tuning) != set(defaults):
                raise ValueError('Invalid PPO tuning keys')
            if not isinstance(self.tuning['model'], str) or not self.tuning['model']:
                raise ValueError('PPO needs a model path (ppo/model)')
            for key in ('decision_s', 'segment_m', 'goal_radius_m', 'stall_s'):
                value = self.tuning[key]
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError('Invalid PPO tuning: ' + key)
            # The policy was trained at 10 Hz decisions; pieces stay inside Unity's .25 m limit.
            if not .05 <= self.tuning['decision_s'] <= .3 or self.tuning['segment_m'] > .25:
                raise ValueError('PPO decision period or segment length out of range')
            self.ppo_settings = {key: self.tuning[key] for key in defaults}
        rospy.loginfo('Navigation algorithm: %s, tuning: %s', self.algorithm, self.tuning)
        self.envelope = None
        self.map = OccupancyMap()
        self.execution = TrajectoryExecution()
        destination = read_float_list('destination', [34.0, 119.5, 2.8])
        if destination is None:
            raise ValueError('Destination is required')
        self.goal = tuple(destination)
        self.run_observation = RunObservation('navigation', self.goal, avoidance_mode='occupancy')
        self.speed = read_float('speed', 0.4)
        if (
            len(self.goal) != 3
            or not all((math.isfinite(v) for v in self.goal))
            or (not math.isfinite(self.speed))
            or (not 0 < self.speed <= 2.0)
        ):
            raise ValueError('Invalid navigation goal or speed')
        self.motion_profile = rospy.get_param('~motion_profile', 'constant')
        if self.motion_profile != 'constant':
            raise ValueError('Warehouse navigation requires constant motion')
        self.loaded_trial = read_bool('loaded_navigation', True)
        self.pending = None
        self.lock = threading.Lock()
        self.course = None
        self.request = None
        self.command = None
        self.planner = None
        self.geometry = None
        self.assembly = None
        self.epoch = None
        self.last_plan = -math.inf
        self.planning_seconds = None
        self.planning_calls = 0
        self.smoothing_seconds = 0.
        self.ppo_startup_seconds = 0.
        self.sweep_seconds = 0.
        self.planning_total_seconds = 0.0
        self.planning_maximum_seconds = 0.0
        self.planning_results = dict(READY=0, HOLD=0, FAILED=0)
        self.planner_stats = None
        self.route = ()
        self.started = time.monotonic()
        self.terminal = None
        self.publisher = rospy.Publisher(ros_topics.APPROVED_TRAJECTORY, String, queue_size=8, tcp_nodelay=True)
        self.diagnostics = Diagnostics() if read_bool('diagnostics', False) else None
        self.status = rospy.Publisher(ros_topics.NAVIGATION_STATUS, String, queue_size=1)
        self.camera = rospy.Publisher(ros_topics.PACKAGE_CAMERA_ENABLED, Bool, queue_size=1, latch=True)
        self.camera.publish(Bool(not self.loaded_trial))
        rospy.Subscriber(ros_topics.OCCUPANCY, String, self.receive_grid, queue_size=1, buff_size=1024 * 1024)
        rospy.Subscriber(ros_topics.TRAJECTORY_STATUS, String, self.receive_feedback, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber(ros_topics.COURSE_OBSERVATIONS, String, self.receive_course, queue_size=1)
        rospy.Subscriber(ros_topics.MOVEMENT_REQUEST, String, self.receive_request, queue_size=1)

    def receive_grid(self, message):
        with self.lock:
            self.pending = message.data

    def receive_feedback(self, message):
        with self.lock:
            self.execution.receive_status(message.data, rospy.get_time(), session=self.map.session)

    def receive_course(self, message):
        try:
            data = json.loads(message.data)
            if (
                type(data['reset_sequence']) is not int
                or type(data['package_attached']) is not bool
                or type(data['collision_observed']) is not bool
            ):
                raise ValueError('Invalid course feedback')
            with self.lock:
                self.course = (data, rospy.get_time())
                self.run_observation.bind(data)
        except (ValueError, KeyError, TypeError):
            with self.lock:
                self.course = None

    def receive_request(self, message):
        try:
            request = MovementRequest.decode(message.data, rospy.get_time(), 1.0)
            with self.lock:
                if self.request is None or request.issued_time >= self.request.issued_time:
                    self.request = request
        except ValueError:
            with self.lock:
                self.request = None

    def send(self, payload):
        if payload:
            data = json.loads(payload)
            data['session'] = self.map.session
            self.publisher.publish(String(json.dumps(data)))

    def hold(self, now, reason):
        self.send(self.execution.request_stop(self.map.reset_sequence, now))
        return reason

    def update(self, now=None):
        with self.lock:
            self.live_update = now is None
            try:
                reason = self._update(rospy.get_time() if now is None else now)
                # Refill across short corners without monopolizing the feedback lock.
                for _ in range(3):
                    if reason != 'MOVING':
                        break
                    reason = self._update(rospy.get_time() if now is None else now)
                    if reason == 'waiting_for_queue':
                        reason = 'MOVING'
                        break
                if isinstance(self.planner, HeuristicPlanner) and reason not in (
                    'MOVING', 'waiting_for_queue', 'heuristic_sides_blocked'
                ):
                    self.planner.pause()
                return reason
            except (ValueError, KeyError, TypeError, OverflowError) as error:
                self.route = ()
                return self.hold(rospy.get_time() if now is None else now, 'invalid_input: ' + str(error))

    def _update(self, now):
        if self.pending is not None:
            payload, self.pending = (self.pending, None)
            try:
                self.map.ingest(json.loads(payload), now)
            except (ValueError, KeyError, TypeError, OverflowError):
                self.map.current = None
                raise
        if not self.map.fresh(now):
            return self.hold(now, 'occupancy_unavailable')
        epoch = (self.map.session, self.map.reset_sequence)
        if self.epoch != epoch:
            if self.epoch is not None:
                self.terminal = 'course_reset'
            self.epoch = epoch
            if isinstance(self.planner, PpoPlanner):
                self.planner.reset()
            elif isinstance(self.planner, LocalGoalPlanner):
                self.planner.reset('session_or_reset_changed')
                self.planner_stats = None
            self.execution.reset(self.map.reset_sequence)
            self.command = None
            self.route = ()
        assembly = (self.map.loaded, self.map.boxes)
        if self.assembly != assembly:
            changed = self.assembly is not None
            self.assembly = assembly
            self.route = ()
            self.last_plan = -math.inf
            if isinstance(self.planner, (HeuristicPlanner, PpoPlanner)):
                self.planner.reset()
            elif isinstance(self.planner, LocalGoalPlanner):
                self.planner.reset('assembly_changed')
                self.planner_stats = None
            if changed:
                # Retire commands approved for the previous load before replanning.
                self.send(self.execution.request_stop(self.map.reset_sequence, now, force=True))
                return 'assembly_changed'
        if self.course is None:
            return self.hold(now, 'course_unavailable')
        course, received = self.course
        if (
            not 0 <= now - received <= 0.5
            or course['unity_session_id'] != self.map.session
            or course['reset_sequence'] != self.map.reset_sequence
            or course['collision_observed']
        ):
            return self.hold(now, 'course_invalid_or_contact')
        if self.loaded_trial and (not course['package_attached'] or not self.map.loaded):
            return self.hold(now, 'package_not_attached')
        readiness = self.execution.check_readiness(self.map.reset_sequence, now)
        self.send(readiness.stop_message)
        if readiness.confirmed_stop_position is not None:
            self.command = readiness.confirmed_stop_position
            self.route = ()
            self.last_plan = -math.inf
        if not readiness.is_ready or self.command is None:
            return 'awaiting_confirmed_stop'
        feedback = self.execution.status
        if feedback is None:
            return self.hold(now, 'feedback_unavailable')
        if feedback.get('constant_chain_v1') is not True:
            return self.hold(now, 'constant_chain_unavailable')
        physical = tuple((feedback['position'][axis] for axis in 'xyz'))
        if self.terminal:
            return self.hold(now, self.terminal)
        if time.monotonic() - self.started > 600:
            self.terminal = 'timeout'
            return self.hold(now, self.terminal)
        target = self.goal
        if not self.loaded_trial:
            request = self.request
            if (
                request is None
                or not 0 <= now - request.issued_time <= 0.5
                or request.reset_sequence != self.map.reset_sequence
            ):
                return self.hold(now, 'mission_request_unavailable')
            if request.mode == 'HOLD' or request.speed == 0:
                return self.hold(now, 'mission_hold')
            if request.requires_package and (not self.map.loaded):
                return self.hold(now, 'required_package_missing')
            target = request.target
        if (not self.execution.stream.in_motion and math.dist(physical, target) < .025
                and math.dist(self.command, target) < .025):
            if feedback['stopped'] and feedback.get('queued_segments') == 0:
                if self.loaded_trial:
                    self.terminal = 'ARRIVED'
                return 'ARRIVED'
            return self.hold(now, 'stopping_at_goal')
        if self.geometry != self.map.boxes:
            boxes = self.map.boxes
            envelope = VehicleEnvelope(
                max((max(abs(b[0]), abs(b[3])) for b in boxes)) + 0.25,
                max((max(abs(b[1]), abs(b[4])) for b in boxes)) + 0.25,
                max((-b[2] for b in boxes)) + 0.25,
                max((b[5] for b in boxes)) + 0.25,
            )
            self.envelope = envelope
            if self.algorithm == 'heuristic':
                self.planner = HeuristicPlanner(self.map, envelope, self.tuning)
            elif self.algorithm == 'ppo':
                started = time.monotonic()
                try:
                    self.planner = PpoPlanner(self.map, envelope, {**self.ppo_settings, 'speed': self.speed})
                finally:
                    self.ppo_startup_seconds += time.monotonic() - started
            elif self.algorithm == 'dstar_lite':
                self.planner = LocalGoalPlanner(
                    DStarLite(self.map, envelope, self.dstar_max_expansions), radius=4.0)
            else:
                self.planner = LocalGoalPlanner(LocalPlanner(self.map, envelope), radius=4.0)
            # Only now: a planner that refuses this geometry keeps reporting why.
            self.geometry = boxes
            self.route = ()
        if self.planner is None:
            return self.hold(now, 'geometry_unavailable')
        # Preserve the applied float32 altitude for fixed-height connectors.
        if abs(self.command[2] - target[2]) < 1e-5:
            goal = (target[0], target[1], self.command[2])
        else:
            goal = (self.command[0], self.command[1], target[2])
        if isinstance(self.planner, HeuristicPlanner):
            self.planner.observe(physical, target, time.monotonic())
        if self.execution.chain_finished:
            # The last altitude or destination piece must reach Unity before STOP.
            if not self.sweep_clear(physical, self.command):
                return self.hold(now, 'fresh_stopping_sweep_blocked')
            return 'waiting_for_queue'
        # Search routes stay intact until consumed or blocked. PPO updates its heading
        # periodically. Every piece still receives a new local sweep authorization.
        plan_time = now
        decision_due = False
        if isinstance(self.planner, PpoPlanner):
            plan_time = feedback.get('simulation_time', math.nan)
            if (type(plan_time) not in (float, int) or not math.isfinite(plan_time)
                    or plan_time < 0 or plan_time < self.last_plan):
                return self.hold(now, 'invalid_simulation_time')
            # A clear final approach or altitude leg stays on its direct route.
            if self.route and self.route[-1] != goal:
                decision_due = self.planner.decision_due(plan_time)
        if len(self.route) < 2 or decision_due:
            reactive = isinstance(self.planner, (HeuristicPlanner, PpoPlanner))
            memory = self.map.current if reactive else self.map.memory()
            if goal[:2] == self.command[:2] and goal[2] != self.command[2]:
                route = (self.command, goal)
            else:
                planning_started = time.perf_counter()
                if isinstance(self.planner, PpoPlanner):
                    result = self.planner.plan(self.command, goal, plan_time, memory, physical=physical)
                else:
                    result = self.planner.plan(self.command, goal, now, memory)
                self.planning_seconds = time.perf_counter() - planning_started
                # Count completed planner calls, not repeated status publications.
                # Logging and aggregation stay outside the timed planner boundary.
                self.planning_calls += 1
                self.planning_total_seconds += self.planning_seconds
                self.planning_maximum_seconds = max(self.planning_maximum_seconds, self.planning_seconds)
                self.planning_results[result.state] += 1
                if isinstance(self.planner, LocalGoalPlanner):
                    self.smoothing_seconds += result.smoothing_seconds
                    search = self.planner.planner
                    stats = dict(search.stats) if isinstance(search, DStarLite) else dict(expanded=result.expanded)
                    self.planner_stats = dict(
                        **stats, call=self.planning_calls, raw_path=result.raw_path,
                        smoothed_path=result.path, smoothing_seconds=result.smoothing_seconds,
                    )
                call = dict(
                    call=self.planning_calls, algorithm=self.algorithm,
                    seconds=self.planning_seconds, state=result.state, reason=result.reason,
                )
                if isinstance(self.planner, PpoPlanner):
                    call.update(simulation_time=plan_time, physical=physical,
                                decision=self.planner.decisions, heading_rad=self.planner.heading)
                rospy.loginfo('Planning call: %s', json.dumps(call))
                if result.state == 'FAILED':
                    self.terminal = result.reason
                if result.state != 'READY':
                    return self.hold(now, result.reason)
                route = result.path
            self.route = route
            self.last_plan = plan_time
        route = self.route
        while len(route) > 1 and self.command == route[1]:
            route = route[1:]
        self.route = route
        if len(route) < 2:
            return self.hold(now, 'local_goal_reached')
        endpoint = route[1]
        steering = endpoint[2] == self.command[2]
        if not steering and axial_direction(self.command, endpoint) not in (-3, 3):
            return self.hold(now, 'mixed_vertical_route')
        remaining = math.dist(self.command, endpoint)
        if not math.isfinite(remaining) or remaining <= 0:
            return self.hold(now, 'invalid_segment')
        # Three 40 ms pieces fit the execution budget, including at 2 m/s.
        distance = min(self.speed * .04, remaining)
        next_point = tuple(
            a + (b - a) * distance / remaining for a, b in zip(self.command, endpoint)
        )
        if distance >= remaining - 1e-9:
            next_point = endpoint
        # Planning may take time: sample authorization clocks again before issuing.
        if self.live_update:
            now = rospy.get_time()
        if (
            not self.map.fresh(now)
            or not 0 <= now - received <= 0.5
            or (not 0 <= now - feedback['stamp_ms'] / 1000.0 <= 0.5)
        ):
            return self.hold(now, 'authorization_inputs_expired_during_planning')
        # A planner can outlive a queued command before the occupancy expires.
        if self.live_update and self.execution.steering_queue:
            readiness = self.execution.check_readiness(self.map.reset_sequence, now)
            if not readiness.is_ready:
                self.send(readiness.stop_message)
                return 'awaiting_confirmed_stop'
        if self.map.stamp is None or self.map.reset_sequence is None:
            return self.hold(now, 'approval_unavailable')
        if not self.sweep_clear(physical, next_point):
            self.route = ()
            return self.hold(now, 'fresh_stopping_sweep_blocked')
        finish = next_point == goal
        try:
            payload = self.execution.prepare_movement(
                self.command, physical, next_point, self.speed, now,
                PathApproval(now, self.map.stamp, self.map.reset_sequence),
                axial=not steering, steering=steering, finish=finish,
            )
        except InsufficientTrajectoryTime:
            return 'waiting_for_queue'
        except ValueError:
            return self.hold(now, 'axis_change_or_stop_required')
        self.send(payload)
        self.command = next_point
        if next_point == endpoint:
            self.route = route[1:]
        return 'MOVING'

    def sweep_clear(self, physical, next_point):
        """Certify each unfinished leg, including in-transit bends, on the latest grid."""
        started = time.monotonic()
        try:
            return self._check_sweep(physical, next_point)
        finally:
            self.sweep_seconds += time.monotonic() - started

    def _check_sweep(self, physical, next_point):
        current = self.map.current
        if current is None:
            return False
        view = SimpleNamespace(settings=self.map.settings, bounds=current.bounds)
        clearance = ObservedClearance(view, self.envelope, current)
        path = self.execution.steering_path(physical, self.command)
        path.append(next_point)
        return all(clearance.sweep_free(a, b) for a, b in zip(path, path[1:]))

    def run(self):
        rate = rospy.Rate(50)
        previous = None
        while not rospy.is_shutdown():
            reason = self.update()
            if reason != previous:
                routine = ('MOVING', 'waiting_for_queue')
                if reason not in routine or previous not in routine:
                    rospy.loginfo('Navigation: %s', reason)
                previous = reason
            stamp = rospy.get_time()
            stage = 'ARRIVED' if self.terminal == 'ARRIVED' else 'FAILED' if self.terminal else 'NAVIGATING'
            status = dict(
                state=stage, reason=reason, stamp=stamp, algorithm=self.algorithm, tuning=self.tuning,
                speed_ceiling=self.speed, motion_profile=self.motion_profile,
                target_speed=self.speed if self.execution.stream.in_motion else 0.,
                planning_seconds=self.planning_seconds, occupancy_stamp=self.map.stamp,
                planning_metrics=dict(
                    calls=self.planning_calls, total_seconds=self.planning_total_seconds,
                    smoothing_seconds=self.smoothing_seconds,
                    ppo_startup_seconds=self.ppo_startup_seconds, sweep_seconds=self.sweep_seconds,
                    average_seconds=self.planning_total_seconds / self.planning_calls if self.planning_calls else 0.0,
                    maximum_seconds=self.planning_maximum_seconds, results=self.planning_results,
                ),
                reset_sequence=self.map.reset_sequence, position=self.command, goal=self.goal,
                run=self.run_observation.snapshot(stage, self.command is not None, stamp),
            )
            if self.planner_stats is not None:
                status['planner_stats'] = self.planner_stats
            self.status.publish(String(json.dumps(status)))
            if self.diagnostics:
                self.diagnostics.publish(self, stamp, reason)
            rate.sleep()
