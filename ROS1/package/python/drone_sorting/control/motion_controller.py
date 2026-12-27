"""Single movement publisher for occupancy-based kinematic warehouse navigation."""
from copy import copy
import json
import math
import threading
from typing import Any, Dict, Optional
import time
from types import SimpleNamespace
import rospy
from std_msgs.msg import String, Bool
from drone_sorting.control.approved_trajectory import ApprovedTrajectoryStream, InsufficientTrajectoryTime
from drone_sorting.control.diagnostics import Diagnostics
from drone_sorting.control.axial_motion import axial_direction
from drone_sorting.control.path_approval import PathApproval
from drone_sorting.control.trajectory_execution import TrajectoryExecution
from drone_sorting.interfaces.movement_request import MovementRequest
from drone_sorting.interfaces import ros_topics
from drone_sorting.interfaces.parameters import read_bool, read_float, read_float_list
from drone_sorting.interfaces.run_observation import RunObservation
from drone_sorting.mapping.occupancy import OccupancyMap, apply_motion_hazard
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.ppo_planner import PpoPlanner
from drone_sorting.mapping.ppo_move_wait import MoveWaitPlanner
from drone_sorting.control.planning_worker import PlanningEngine, PlanningRequest, PlanningWorker

class MotionController:

    def __init__(self):
        algorithm = rospy.get_param('~algorithm', 'astar')
        supported = ('astar', 'heuristic', 'dstar_lite', 'ppo', 'transformer')
        if not isinstance(algorithm, str) or algorithm not in supported:
            raise ValueError('algorithm must be astar, heuristic, dstar_lite, ppo or transformer')
        self.algorithm = algorithm
        self.tuning = {}
        default_speed = 0.4
        self.dstar_max_expansions = 4000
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
        if self.algorithm in ('ppo', 'transformer'):
            defaults: Dict[str, Any] = dict(model='', decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)
            self.tuning = rospy.get_param('~' + self.algorithm, defaults)
            if not isinstance(self.tuning, dict) or set(self.tuning) != set(defaults):
                raise ValueError('Invalid %s tuning keys' % self.algorithm)
            if not isinstance(self.tuning['model'], str) or not self.tuning['model']:
                raise ValueError('Missing model path: %s/model' % self.algorithm)
            for key in ('decision_s', 'segment_m', 'goal_radius_m', 'stall_s'):
                value = self.tuning[key]
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError('Invalid %s tuning: %s' % (self.algorithm, key))
            if not .05 <= self.tuning['decision_s'] <= .3 or self.tuning['segment_m'] > .25:
                raise ValueError('Decision period or segment length out of range')
            if self.algorithm == 'transformer':
                default_speed = 1.4
            else:
                contract = rospy.get_param('~ppo_contract', 'traffic_v1')
                if contract == 'history_v1':
                    raise ValueError('Use algorithm:=transformer instead of ppo_contract:=history_v1')
                if contract not in ('shared_move_wait_v1', 'shared_move_wait_v2', 'traffic_v1'):
                    raise ValueError('Invalid PPO contract')
                self.tuning['contract'] = contract
                if contract == 'traffic_v1':
                    default_speed = 1.6
        rospy.loginfo('Navigation algorithm: %s, tuning: %s', self.algorithm, self.tuning)
        self.envelope = None
        self.tight_envelope = None
        self._escape_mode = False
        self._recent_motion_time = -math.inf
        self._clearance_cache_grid = None
        self._clearance_cache = {}
        self._hazard_clearance_grid = None
        self._hazard_clearance_cache = {}
        self.map = OccupancyMap(read_float('mover_memory_s', 0.6, positive=True))
        self.execution = TrajectoryExecution()
        destination = read_float_list('destination', [34.0, 143.5, 2.8])
        if destination is None:
            raise ValueError('Destination is required')
        self.goal = tuple(destination)
        self.run_observation = RunObservation('navigation', self.goal, avoidance_mode='occupancy')
        self.speed = read_float('speed', default_speed)
        if (
            len(self.goal) != 3
            or not all((math.isfinite(v) for v in self.goal))
            or (not math.isfinite(self.speed))
            or (not 0 < self.speed <= 2.0)
        ):
            raise ValueError('Invalid navigation goal or speed')
        if self.algorithm == 'transformer' and self.speed < 1.2:
            raise ValueError('Transformer requires 1.2 to 2.0 m/s')
        self.motion_profile = rospy.get_param('~motion_profile', 'constant')
        if self.motion_profile != 'constant':
            raise ValueError('Warehouse navigation requires constant motion')
        self.loaded_trial = read_bool('loaded_navigation', True)
        self.ppo_visual = read_bool('ppo_visual', False) and self.algorithm == 'ppo'
        self.pending = None
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.planning_worker = PlanningWorker(
            PlanningEngine(
                self.algorithm, self.tuning, self.speed, self.dstar_max_expansions,
                ppo_visual=self.ppo_visual),
            self.wake)
        self.plan_request = None
        self.plan_completion = None
        self.plan_number = 0
        self.reactive_generation = 0
        self.plan_paused = True
        self.route_target = None
        self.closed = False
        self.feedback_ready_wall = None
        self.queue_wait_reasons = {}
        self.execution_metrics = dict(feedback_updates=0, feedback_lock_max_s=0.,
                                      refill_samples=0, refill_max_s=0., refill_total_s=0.,
                                      queue_waits=0, planning_waits=0)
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
        self.route: tuple = ()
        self.started = time.monotonic()
        self.terminal = None
        self.publisher = rospy.Publisher(ros_topics.APPROVED_TRAJECTORY, String, queue_size=8, tcp_nodelay=True)
        self.ppo_visual_publisher = (
            rospy.Publisher(ros_topics.PPO_VISUAL, String, queue_size=1)
            if self.ppo_visual
            else None
        )
        self.ppo_visual_state: Optional[dict] = None
        self._last_ppo_visual_key: Optional[tuple] = None
        self._last_ppo_visual_stamp = -math.inf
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
        self.wake.set()

    def receive_feedback(self, message):
        received_wall = time.monotonic()
        with self.lock:
            acquired_wall = time.monotonic()
            previous = self.execution.status
            self.execution.receive_status(message.data, rospy.get_time(), session=self.map.session)
            if self.execution.status == previous:
                return
            self.execution_metrics['feedback_updates'] += 1
            self.execution_metrics['feedback_lock_max_s'] = max(
                self.execution_metrics['feedback_lock_max_s'], acquired_wall - received_wall)
            # Wall time measures scheduling only. It never advances physical pose
            # or increases a command's simulation/authorization budget.
            self.feedback_ready_wall = received_wall
        self.wake.set()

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
        self.wake.set()

    def receive_request(self, message):
        try:
            request = MovementRequest.decode(message.data, rospy.get_time(), 1.0)
            with self.lock:
                if self.request is None or request.issued_time >= self.request.issued_time:
                    self.request = request
        except ValueError:
            with self.lock:
                self.request = None
        self.wake.set()

    def send(self, payload):
        if payload:
            data = json.loads(payload)
            data['session'] = self.map.session
            self.publisher.publish(String(json.dumps(data)))

    def cancel_planning(self, *, pause=True):
        if self.plan_request is not None:
            self.plan_request = None
            self.plan_completion = None
            self.planning_worker.cancel_pending()
            self.reactive_generation += 1
        if not pause:
            return
        self.ppo_visual_state = None
        self.plan_paused = True
        if self.algorithm == 'heuristic':
            self.planning_worker.observe((self.epoch, self.assembly, self.reactive_generation,
                                          None, None, time.monotonic(), True))

    def hold(self, now, reason):
        # Blocked sides are active recovery time in the existing heuristic.
        self.cancel_planning(pause=reason not in ('heuristic_sides_blocked', 'ppo_wait', 'transformer_wait'))
        self.route = ()
        self._escape_mode = False
        self.send(self.execution.request_stop(self.map.reset_sequence, now))
        return reason

    def update(self, now=None):
        with self.lock:
            self.live_update = now is None
            stamp = rospy.get_time() if now is None else now
            try:
                reason = self._update(stamp)
                # Refill across short corners without monopolizing the feedback lock.
                for _ in range(3):
                    if reason != 'MOVING':
                        break
                    reason = self._update(stamp)
                    if reason == 'waiting_for_queue':
                        reason = 'MOVING'
                        break
                if reason == 'waiting_for_queue':
                    self.execution_metrics['queue_waits'] += 1
                elif reason == 'waiting_for_plan':
                    self.execution_metrics['planning_waits'] += 1
                self._publish_ppo_visual(stamp, reason)
                return reason
            except (ValueError, KeyError, TypeError, OverflowError) as error:
                self.route = ()
                reason = self.hold(stamp, 'invalid_input: ' + str(error))
                self._publish_ppo_visual(stamp, reason)
                return reason

    def _update(self, now):
        if self.closed:
            return self.hold(now, 'shutdown')
        self.collect_plans()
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
            self.cancel_planning()
            self.reactive_generation += 1
            self.planner = None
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
            self.cancel_planning()
            self.reactive_generation += 1
            self.planner = None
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
            self.cancel_planning()
            self.command = readiness.confirmed_stop_position
            self.route = ()
            self.last_plan = -math.inf
        if not readiness.is_ready or self.command is None:
            self.cancel_planning()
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
            self.tight_envelope = VehicleEnvelope(
                max((max(abs(b[0]), abs(b[3])) for b in boxes)) + 0.05,
                max((max(abs(b[1]), abs(b[4])) for b in boxes)) + 0.05,
                max((-b[2] for b in boxes)) + 0.05,
                max((b[5] for b in boxes)) + 0.05,
            )
            self.geometry = boxes
            self.route = ()
            self._escape_mode = False
        if self.route_target != target:
            if self.route_target is not None:
                self.cancel_planning()
                self.route = ()
                self.route_target = target
                return self.hold(now, 'target_changed')
            self.route_target = target
        # Preserve the applied float32 altitude for fixed-height connectors.
        if abs(self.command[2] - target[2]) < 1e-5:
            goal = (target[0], target[1], self.command[2])
        else:
            goal = (self.command[0], self.command[1], target[2])
        if self.algorithm == 'heuristic':
            self.planning_worker.observe((self.epoch, self.assembly, self.reactive_generation,
                                          physical, target, time.monotonic(), False))
        if self.execution.chain_finished:
            # The last altitude or destination piece must reach Unity before STOP.
            if not self.sweep_clear(physical, self.command):
                return self.hold(now, 'fresh_stopping_sweep_blocked')
            return 'waiting_for_queue'
        plan_time = now
        decision_due = False
        if self.algorithm in ('ppo', 'transformer'):
            plan_time = feedback.get('simulation_time', math.nan)
            if (type(plan_time) not in (float, int) or not math.isfinite(plan_time)
                    or plan_time < 0 or plan_time < self.last_plan):
                return self.hold(now, 'invalid_simulation_time')
            if isinstance(self.planner, PpoPlanner):
                decision_due = self.planner.decision_due(plan_time)
                if (isinstance(self.planner, MoveWaitPlanner) and self.planner.intentional_wait
                        and not decision_due and self.plan_request is None):
                    return self.hold(now, self.algorithm + '_wait')
                if self.route and self.route[-1] == goal:
                    # Round 7 keeps its established final connector. The candidate
                    # continues to decide, including Wait, through final approach.
                    decision_due = decision_due and isinstance(self.planner, MoveWaitPlanner)
        vertical = goal[:2] == self.command[:2] and goal[2] != self.command[2]
        if vertical:
            self.ppo_visual_state = None
            self.route = (self.command, goal)
        else:
            reactive = self.algorithm in ('heuristic', 'ppo', 'transformer')
            hazard = None
            in_hazard = False
            margin_grazed = False
            if self.algorithm in ('astar', 'dstar_lite', 'heuristic') and self.envelope is not None:
                hazard = self.map.motion_hazard(
                    self.command[2] - self.envelope.below,
                    self.command[2] + self.envelope.above,
                )
                if hazard is not None:
                    self._recent_motion_time = now
                    raw_haz_clr = self._hazard_clearance(hazard, keep_clear=None)
                    in_hazard = raw_haz_clr is not None and not raw_haz_clr.volume_free(self.command)
                full_clr = self._current_clearance()
                margin_grazed = (
                    full_clr is not None
                    and not full_clr.volume_free(self.command)
                    and now - self._recent_motion_time <= 2.0
                )
            if in_hazard or margin_grazed:
                if not self._escape_mode and math.dist(physical, self.command) > 0.02:
                    self._escape_mode = True
                    return self.hold(now, 'hazard_escape_stop')
                escape = self._hazard_escape(self.command, goal, hazard)
                if escape is not None:
                    self.plan_request = self.plan_completion = None
                    self.planning_worker.cancel_pending()
                    self.route = escape
                    self._escape_mode = True
                    self.last_plan = plan_time
                    needs_route = False
                else:
                    needs_route = True
            else:
                if self._escape_mode:
                    self._escape_mode = False
                    self.route = ()
                route_threatened = (
                    self.algorithm in ('astar', 'dstar_lite', 'heuristic')
                    and len(self.route) >= 2
                    and not self._route_clear_ahead(self.command, self.route, lookahead_m=3.5, hazard=hazard)
                )
                if self.algorithm == 'heuristic' and len(self.route) >= 2 and now - self.last_plan >= 0.25:
                    decision_due = True
                if (route_threatened or decision_due) and self.plan_request is not None and self.plan_request.anchor != self.command:
                    self.plan_request = self.plan_completion = None
                    self.planning_worker.cancel_pending()
                needs_route = (len(self.route) < 2 or decision_due or route_threatened
                               or (reactive and self.plan_request is not None))
            # Prefetch grid routes from the exact join point, never from an
            # estimated physical pose. Reactive decisions use the measured pose
            # at their existing boundary and freeze the approved tip meanwhile.
            remaining_route = sum(math.dist(a, b) for a, b in
                                  zip((self.command, *self.route[1:]), self.route[1:]))
            prefetch = (not reactive and not self._escape_mode and len(self.route) >= 2 and self.route[-1] != goal
                        and remaining_route <= self.speed * .24)
            if (needs_route or prefetch) and self.plan_request is None:
                anchor = self.route[-1] if prefetch and not needs_route else self.command
                self.plan_number += 1
                self.plan_request = PlanningRequest(
                    number=self.plan_number, identity=(self.epoch, self.assembly, target),
                    anchor=anchor, goal=goal, target=target, physical=physical,
                    plan_time=plan_time, requested_time=now, observed_time=time.monotonic(),
                    local_map=copy(self.map), envelope=self.envelope,
                    reactive_generation=self.reactive_generation, paused=self.plan_paused)
                self.plan_paused = False
                self.planning_worker.submit(self.plan_request)
                self.collect_plans()
            completion = self.plan_completion
            if needs_route and completion is not None:
                request = completion.request
                if (request.identity != (self.epoch, self.assembly, target)
                        or request.anchor != self.command or request.goal != goal):
                    self.cancel_planning()
                    return self.hold(now, 'obsolete_plan')
                if not 0 <= now - request.requested_time <= ApprovedTrajectoryStream.PLAN_AGE:
                    self.plan_request = self.plan_completion = None
                    return self.hold(now, 'planner_proposal_expired')
                self.plan_request = self.plan_completion = None
                result = completion.result
                if result.state == 'FAILED':
                    self.terminal = result.reason
                if result.state != 'READY':
                    return self.hold(now, result.reason)
                if len(result.path) < 2 or result.path[0] != self.command:
                    return self.hold(now, 'invalid_planner_anchor')
                self.route = result.path
                self._escape_mode = False
                self.last_plan = request.plan_time
            elif needs_route:
                # Keep a still-valid queue alive, but do not extrapolate at a
                # route/decision boundary. Expiry and STOP are checked above.
                if not self.sweep_clear(physical, self.command):
                    return self.hold(now, 'fresh_stopping_sweep_blocked')
                return 'waiting_for_plan'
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
        available = self.execution.available_lead(physical, self.command)
        if available < distance:
            # Float32 feedback can put a nominally full piece just over the cap.
            # Fit the piece instead of withholding it until another feedback frame.
            if available <= 1e-6:
                if not self.sweep_clear(physical, self.command):
                    return self.hold(now, 'fresh_stopping_sweep_blocked')
                return 'waiting_for_queue'
            distance = available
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
        except InsufficientTrajectoryTime as error:
            self.queue_wait_reasons[str(error)] = self.queue_wait_reasons.get(str(error), 0) + 1
            return 'waiting_for_queue'
        except ValueError:
            return self.hold(now, 'axis_change_or_stop_required')
        self.send(payload)
        if self.feedback_ready_wall is not None:
            delay = time.monotonic() - self.feedback_ready_wall
            self.execution_metrics['refill_samples'] += 1
            self.execution_metrics['refill_total_s'] += delay
            self.execution_metrics['refill_max_s'] = max(self.execution_metrics['refill_max_s'], delay)
            self.feedback_ready_wall = None
        self.command = next_point
        if next_point == endpoint:
            self.route = route[1:]
            if len(self.route) < 2:
                self._escape_mode = False
        return 'MOVING'

    def collect_plans(self):
        """Count completed calls, including discarded proposals, exactly once."""
        error = self.planning_worker.take_observation_error()
        if error is not None:
            identity, detail = error
            if identity == (self.epoch, self.assembly, self.reactive_generation):
                self.terminal = 'planner_observation_error: ' + detail
        for completion in self.planning_worker.take():
            result = completion.result
            self.planning_seconds = completion.seconds
            self.planning_calls += 1
            self.planning_total_seconds += completion.seconds
            self.planning_maximum_seconds = max(self.planning_maximum_seconds, completion.seconds)
            self.planning_results[result.state] += 1
            self.ppo_startup_seconds += completion.startup_seconds
            self.smoothing_seconds += result.smoothing_seconds
            call = dict(call=self.planning_calls, algorithm=self.algorithm,
                        seconds=completion.seconds, state=result.state, reason=result.reason,
                        request_ros_time=completion.request.requested_time,
                        worker_start_wall=completion.started_wall,
                        worker_end_wall=completion.started_wall + completion.seconds)
            if self.algorithm in ('ppo', 'transformer') and completion.planner is not None:
                call.update(simulation_time=completion.request.plan_time,
                            physical=completion.request.physical,
                            decision=completion.planner.decisions, heading_rad=completion.planner.heading)
            rospy.loginfo('Planning call: %s', json.dumps(call))
            if self.plan_request == completion.request:
                self.plan_completion = completion
                if result.state == 'FAILED':
                    self.terminal = result.reason
                self.planner = completion.planner
                self.ppo_visual_state = completion.ppo_visual
                self.planner_stats = completion.stats
                if self.planner_stats is not None:
                    self.planner_stats['call'] = self.planning_calls

    def _publish_ppo_visual(self, stamp, reason):
        if self.ppo_visual_publisher is None:
            return
        if self.map.session is None or self.map.reset_sequence is None:
            return
        vertical = len(self.route) >= 2 and self.route[0][2] != self.route[1][2]
        active = (
            not self.closed
            and self.terminal is None
            and not vertical
            and self.ppo_visual_state is not None
            and reason in ('MOVING', 'waiting_for_queue', 'waiting_for_plan', 'ppo_wait')
        )
        reason_text = str(reason or 'unknown')[:256]
        if active:
            assert self.ppo_visual_state is not None
            payload: Dict[str, Any] = dict(
                session=self.map.session,
                reset_sequence=self.map.reset_sequence,
                stamp=float(stamp),
                active=True,
                reason=reason_text,
                heading_rad=self.ppo_visual_state['heading_rad'],
                chosen_turn_deg=self.ppo_visual_state['chosen_turn_deg'],
                slice_probs=list(self.ppo_visual_state['slice_probs']),
            )
            if 'move_prob' in self.ppo_visual_state and 'wait_prob' in self.ppo_visual_state:
                payload['move_prob'] = self.ppo_visual_state['move_prob']
                payload['wait_prob'] = self.ppo_visual_state['wait_prob']
        else:
            payload = dict(
                session=self.map.session,
                reset_sequence=self.map.reset_sequence,
                stamp=float(stamp),
                active=False,
                reason=reason_text,
                heading_rad=0.0,
                chosen_turn_deg=0.0,
                slice_probs=[0.0, 0.0, 0.0, 0.0, 0.0],
            )
        key = (
            payload['session'],
            payload['reset_sequence'],
            payload['active'],
            payload['reason'],
            payload['heading_rad'],
            payload['chosen_turn_deg'],
            tuple(payload['slice_probs']),
            payload.get('move_prob'),
            payload.get('wait_prob'),
        )
        if key != self._last_ppo_visual_key or (
            payload['active'] and (stamp < self._last_ppo_visual_stamp or stamp - self._last_ppo_visual_stamp >= 0.1)
        ):
            self.ppo_visual_publisher.publish(String(json.dumps(payload)))
            self._last_ppo_visual_key = key
            self._last_ppo_visual_stamp = stamp

    def close(self):
        """STOP is serialized by the movement owner before bounded worker shutdown."""
        try:
            with self.lock:
                self.closed = True
                now = rospy.get_time()
                self.hold(now, 'shutdown')
                self._publish_ppo_visual(now, 'shutdown')
        finally:
            self.wake.set()
            self.planning_worker.close()

    def sweep_clear(self, physical, next_point):
        """Certify each unfinished leg, including in-transit bends, on the latest grid."""
        started = time.monotonic()
        try:
            return self._check_sweep(physical, next_point)
        finally:
            self.sweep_seconds += time.monotonic() - started

    def _current_clearance(self, envelope=None):
        current = self.map.current
        if current is None:
            return None
        envelope = self.envelope if envelope is None else envelope
        if envelope is None:
            return None
        if self._clearance_cache_grid is not current:
            self._clearance_cache_grid = current
            self._clearance_cache = {}
        clearance = self._clearance_cache.get(envelope)
        if clearance is None:
            view = SimpleNamespace(settings=self.map.settings, bounds=current.bounds)
            clearance = ObservedClearance(view, envelope, current)
            self._clearance_cache[envelope] = clearance
        return clearance

    def _hazard_clearance(self, hazard, keep_clear=None):
        current = self.map.current
        if current is None or hazard is None or self.envelope is None:
            return None
        if self._hazard_clearance_grid is not current:
            self._hazard_clearance_grid = current
            self._hazard_clearance_cache = {}
        key = (keep_clear, self.envelope)
        clr = self._hazard_clearance_cache.get(key)
        if clr is None:
            haz_grid = apply_motion_hazard(
                current, hazard, keep_clear=keep_clear, envelope=self.envelope,
                resolution=self.map.settings.resolution,
            )
            view = SimpleNamespace(settings=self.map.settings, bounds=current.bounds)
            clr = ObservedClearance(view, self.envelope, haz_grid)
            self._hazard_clearance_cache[key] = clr
        return clr

    def _check_sweep(self, physical, next_point):
        full = self._current_clearance(self.envelope)
        if full is None:
            return False
        path = self.execution.steering_path(physical, self.command)
        path.append(next_point)
        if all(full.sweep_free(a, b) for a, b in zip(path, path[1:])):
            return True
        if self._escape_mode and self.tight_envelope is not None:
            tight = self._current_clearance(self.tight_envelope)
            if tight is not None:
                if all(tight.sweep_free(a, b) for a, b in zip(path, path[1:])):
                    return True
                if tight.volume_free(next_point):
                    return True
        return False

    def _route_clear_ahead(self, start, route, lookahead_m=3.5, hazard=None):
        if len(route) < 2:
            return True
        clearance = self._current_clearance()
        if clearance is None:
            return True
        haz_clr = self._hazard_clearance(hazard, keep_clear=start) if hazard is not None else None
        remaining = lookahead_m
        cursor = start
        for waypoint in route[1:]:
            if remaining <= 0.0:
                break
            seg_len = math.dist(cursor, waypoint)
            if seg_len <= 1e-9:
                continue
            if seg_len > remaining:
                frac = remaining / seg_len
                waypoint = tuple(a + (b - a) * frac for a, b in zip(cursor, waypoint))
            if not clearance.sweep_free(cursor, waypoint):
                return False
            if haz_clr is not None and not haz_clr.sweep_free(cursor, waypoint):
                return False
            remaining -= seg_len
            cursor = waypoint
        return True

    def _hazard_escape(self, start, goal, hazard):
        current = self.map.current
        if current is None or self.tight_envelope is None or self.envelope is None:
            return None
        full = self._current_clearance(self.envelope)
        tight = self._current_clearance(self.tight_envelope)
        if full is None or tight is None:
            return None
        active = full if full.volume_free(start) else tight
        if hazard is not None:
            _, dx, dy, _ = hazard
            raw_haz_clr = self._hazard_clearance(hazard, keep_clear=None)
            if raw_haz_clr is None:
                return None
            cos_a = min(0.8, max(0.25, self.speed / 1.5))
            sin_a = math.sqrt(max(0.0, 1.0 - cos_a * cos_a))
            dirs = (
                (dx * cos_a - dy * sin_a, dy * cos_a + dx * sin_a),
                (dx * cos_a + dy * sin_a, dy * cos_a - dx * sin_a),
                (-dy, dx),
                (dy, -dx),
                ((dx - dy) / math.sqrt(2.0), (dy + dx) / math.sqrt(2.0)),
                ((dx + dy) / math.sqrt(2.0), (dy - dx) / math.sqrt(2.0)),
            )
            best = None
            for mx, my in dirs:
                along = mx * dx + my * dy
                perp = abs(mx * (-dy) + my * dx)
                closing = max(0.15, 1.5 - self.speed * along)
                last_clear = None
                for k in range(1, 17):
                    dist_step = 0.25 * k
                    cand = (start[0] + dist_step * mx, start[1] + dist_step * my, start[2])
                    if not active.sweep_free(start, cand):
                        if k == 1 and tight.volume_free(cand):
                            last_clear = (dist_step, cand)
                            if raw_haz_clr.volume_free(cand) and full.volume_free(cand):
                                fk_close = (dist_step / max(0.2, self.speed)) * closing
                                score = (0, fk_close, math.dist(cand[:2], goal[:2]))
                                if best is None or score < best[0]:
                                    best = (score, cand)
                        break
                    last_clear = (dist_step, cand)
                    if raw_haz_clr.volume_free(cand) and full.volume_free(cand):
                        fk_close = (dist_step / max(0.2, self.speed)) * closing
                        score = (0, fk_close, math.dist(cand[:2], goal[:2]))
                        if best is None or score < best[0]:
                            best = (score, cand)
                        break
                if last_clear is not None and (best is None or best[0][0] == 1):
                    rate = (self.speed * perp) / closing
                    score = (1, -(rate * min(2.0, last_clear[0])), math.dist(last_clear[1][:2], goal[:2]))
                    if best is None or score < best[0]:
                        best = (score, last_clear[1])
            return (start, best[1]) if best is not None else None
        best_m = None
        for step_d in (0.5, 0.25):
            for k in range(8):
                ang = k * math.pi / 4.0
                cand = (start[0] + step_d * math.cos(ang), start[1] + step_d * math.sin(ang), start[2])
                if full.volume_free(cand) and (tight.sweep_free(start, cand) or tight.volume_free(cand)):
                    sc = math.dist(cand[:2], goal[:2])
                    if best_m is None or sc < best_m[0]:
                        best_m = (sc, cand)
            if best_m is not None:
                break
        return (start, best_m[1]) if best_m is not None else None

    def run(self):
        try:
            self._run()
        finally:
            self.close()

    def _run(self):
        previous = None
        next_status_wall = time.monotonic()
        while not rospy.is_shutdown() and not self.closed:
            # Clear before work so feedback arriving during an update is retained.
            # Event coalescing bounds redundant work; deadlines still get 50 Hz
            # checks when no callback or planner completion arrives.
            self.wake.clear()
            reason = self.update()
            if reason != previous:
                routine = ('MOVING', 'waiting_for_queue')
                if reason not in routine or previous not in routine:
                    rospy.loginfo('Navigation: %s', reason)
                previous = reason
            wall = time.monotonic()
            if wall < next_status_wall:
                self.wake.wait(next_status_wall - wall)
                continue
            next_status_wall = wall + .02
            stamp = rospy.get_time()
            stage = 'ARRIVED' if self.terminal == 'ARRIVED' else 'FAILED' if self.terminal else 'NAVIGATING'
            status = dict(
                state=stage, reason=reason, stamp=stamp, algorithm=self.algorithm, tuning=self.tuning,
                speed_ceiling=self.speed, motion_profile=self.motion_profile,
                target_speed=self.speed if self.execution.stream.in_motion else 0.,
                planning_seconds=self.planning_seconds, occupancy_stamp=self.map.stamp,
                execution_metrics=dict(self.execution_metrics, queue_wait_reasons=dict(self.queue_wait_reasons)),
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
            self.wake.wait(max(0., next_status_wall - time.monotonic()))
