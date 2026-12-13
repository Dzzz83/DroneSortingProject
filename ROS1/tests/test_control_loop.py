"""Exercise the pickup transport/control boundary without a ROS master or Unity."""

import json
import unittest
from unittest.mock import Mock, patch

try:
    import rospy
    from geometry_msgs.msg import Point
    from std_msgs.msg import Float32
    from drone_sorting.control.motion_controller import MotionController
    from drone_sorting.control.motion_node import create_motion_coordinator
    from drone_sorting.control.position_navigation import calculate_target_distance_and_direction
    from drone_sorting.control.depth_follower import FollowDecision, PathApproval
    from drone_sorting.mission.delivery import DeliveryMission
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, "Requires ROS Noetic message packages")
class ControlLoopTests(unittest.TestCase):
    def test_physics_profile_does_not_create_legacy_publishers(self):
        with patch.object(rospy, "get_param", return_value="physics_bench"), \
                patch.object(rospy, "Publisher") as publisher, \
                patch("drone_sorting.control.motion_node.PhysicsRos") as adapter:
            node = create_motion_coordinator()
            node.run()
        publisher.assert_not_called()
        adapter.return_value.run.assert_called_once_with()

    def test_warehouse_hold_has_no_intent_subscription(self):
        with patch.object(rospy, "get_param", return_value="warehouse_hold"), \
                patch.object(rospy, "Publisher") as publisher, \
                patch.object(rospy, "Subscriber") as subscriber:
            create_motion_coordinator()
        self.assertEqual([call.args[0] for call in publisher.call_args_list], ["/drone/flight_command"])
        self.assertEqual([call.args[0] for call in subscriber.call_args_list], ["/drone/flight_state"])

    def test_invalid_profile_creates_no_transport(self):
        with patch.object(rospy, "get_param", return_value="invalid"), \
                patch.object(rospy, "Publisher") as publisher, \
                patch.object(rospy, "Subscriber") as subscriber:
            with self.assertRaises(ValueError):
                create_motion_coordinator()
        publisher.assert_not_called()
        subscriber.assert_not_called()

    def test_target_distance_and_direction_include_height_and_signed_axes(self):
        distance, direction = calculate_target_distance_and_direction(
            (10, 20, 3), (8, 23, 9)
        )
        self.assertEqual(distance, 7)
        self.assertEqual(direction, (-2 / 7, 3 / 7, 6 / 7))

    def test_identical_target_has_zero_direction_and_keeps_command_position(self):
        position = Point(1, 0, 6)
        self.assertEqual(calculate_target_distance_and_direction((1, 0, 6), (1, 0, 6)),
                         (0.0, (0.0, 0.0, 0.0)))
        node = self.controller(dynamic=False)
        node.command_position = position
        node.current_position = position
        node.position_navigation.heuristic_avoidance = Mock()
        self.update(node)
        node.command_publisher.publish.assert_called_once_with(position)
        node.position_navigation.heuristic_avoidance.choose_action.assert_not_called()

    def test_numeric_parameters_require_numbers_before_conversion(self):
        for name in ('speed', 'update_rate', 'maximum_command_lead',
                     'position_timeout', 'target_timeout', 'speed_timeout'):
            for value in (True, False, '2', None, [], {}):
                with self.subTest(parameter=name, value=value):
                    with self.assertRaisesRegex(ValueError, '~' + name):
                        self.controller(**{'~' + name: value})
            for value in (1, 1.5):
                with self.subTest(parameter=name, value=value):
                    node = self.controller(dynamic=False, **{'~' + name: value})
                    self.assertEqual(getattr(node.settings, "maximum_speed" if name == "speed" else name), float(value))
                    self.assertIsInstance(getattr(node.settings, "maximum_speed" if name == "speed" else name), float)

    def controller(self, dynamic=True, **overrides):
        parameters = {"~enable_obstacle_avoidance": False, "~speed": 0.5,
                      "~enable_dynamic_speed": dynamic, "~position_timeout": 0.5,
                      "~target_timeout": 0.5, "~speed_timeout": 0.5}
        parameters.update(overrides)
        with patch.object(rospy, "get_param", side_effect=lambda key, default: parameters.get(key, default)), \
                patch.object(rospy, "Publisher", side_effect=lambda *args, **kwargs: Mock()), \
                patch.object(rospy, "Subscriber"), \
                patch.object(rospy, "loginfo"):
            node = MotionController()
        node._log_status = Mock()
        with patch.object(rospy, "get_time", return_value=100):
            node._current_position_callback(Point(0, 0, 6))
            node._target_position_callback(Point(1, 0, 6))
        return node

    def update(self, node, now=100):
        with patch.object(rospy, "get_time", return_value=now):
            node._update_command()

    def speed(self, node, value, now=100):
        with patch.object(rospy, "get_time", return_value=now):
            node._speed_callback(Float32(value))

    def smooth_controller(self):
        with patch("drone_sorting.control.depth_navigation.DepthNavigation"):
            node = self.controller(dynamic=False, **{
                "~avoidance_mode": "depth", "~depth_smooth_trajectory_enabled": True})
        node.depth_navigation.reset_sequence = 1
        node.current_course_run_number = 1
        return node

    def combined_controller(self):
        with patch("drone_sorting.control.depth_navigation.DepthNavigation"):
            node = self.controller(**{
                "~avoidance_mode": "depth", "~depth_smooth_trajectory_enabled": True,
                "~depth_after_pickup": True})
        depth = node.depth_navigation
        depth.reset_sequence = node.current_course_run_number = 1
        depth.contact_detected = False
        depth.package_attached = True
        depth.package_received_time = depth.course_received_time = 100
        self.speed(node, .5)
        node._update_depth_command = Mock()
        return node

    def request(self, node, mode="TRAVEL", target=(1, 0, 6), speed=.5, now=100,
                requires_package=False, epoch=1):
        from std_msgs.msg import String
        from drone_sorting.interfaces.movement_request import MovementRequest
        with patch.object(rospy, "get_time", return_value=now):
            node._movement_request_callback(String(MovementRequest(
                mode, target, speed, now, requires_package, epoch).encode()))

    def confirm_initial_stop(self, node):
        self.update(node)
        stop = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
        self.trajectory_status(node, stop["sequence"])
        self.update(node)
        return stop

    def test_positioning_uses_ordered_executor_without_depth_planning(self):
        node = self.combined_controller()
        self.request(node, "POSITION")
        self.confirm_initial_stop(node)
        self.update(node)
        self.assertEqual(node.active_movement_mode, "POSITION")
        packet = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
        self.assertFalse(packet["stop"])
        self.assertTrue(packet["restart"])
        node.command_publisher.publish.assert_not_called()
        node._update_depth_command.assert_not_called()

    def test_combined_mode_requires_smooth_depth_and_dynamic_speed(self):
        for parameters in ({'~depth_after_pickup': 'true'},
                           {'~depth_after_pickup': True},
                           {'~depth_after_pickup': True, '~avoidance_mode': 'depth'},
                           {'~depth_after_pickup': True, '~avoidance_mode': 'depth',
                            '~depth_smooth_trajectory_enabled': True, '~enable_dynamic_speed': False}):
            with self.subTest(parameters=parameters), self.assertRaises(ValueError):
                self.controller(**parameters)

    def test_both_travel_legs_use_configured_avoidance(self):
        for avoidance in ("none", "heuristic", "depth"):
            with self.subTest(avoidance=avoidance):
                if avoidance == "depth":
                    node = self.combined_controller()
                    self.request(node)
                    self.confirm_initial_stop(node)
                    self.update(node)
                    self.assertEqual(node._update_depth_command.call_count, 1)
                    node.active_movement_mode = "POSITION"
                    self.request(node, requires_package=True)
                    self.confirm_initial_stop(node)
                    self.update(node)
                    self.assertEqual(node._update_depth_command.call_count, 2)
                else:
                    node = self.controller(**{"~avoidance_mode": avoidance,
                                               "~use_movement_requests": True})
                    self.heuristic_sensors(node, .1, .1, .1)
                    for previous_mode in ("TRAVEL", "POSITION"):
                        node.active_movement_mode = previous_mode
                        self.request(node)
                        self.update(node)
                    if avoidance == "heuristic":
                        self.assertEqual(node.command_position.x, 0)
                    else:
                        self.assertGreater(node.command_position.x, 0)

    def test_travel_to_positioning_requires_matching_stop_and_discards_paths(self):
        node = self.combined_controller()
        self.request(node)
        self.confirm_initial_stop(node)
        self.update(node)
        node._update_depth_command.reset_mock()
        self.request(node, "POSITION")
        self.update(node)
        stop = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
        self.assertTrue(stop["stop"])
        node.depth_navigation.discard_previous_path.assert_called_once()
        self.trajectory_status(node, stop["sequence"] - 1)
        self.update(node)
        self.assertEqual(node.active_movement_mode, "TRAVEL")
        self.trajectory_status(node, stop["sequence"], stopped=False)
        self.update(node)
        self.assertEqual(node.active_movement_mode, "TRAVEL")
        self.trajectory_status(node, stop["sequence"], x=.03)
        self.update(node)
        self.assertEqual(node.command_position.x, .03)
        self.update(node)
        self.assertEqual(node.active_movement_mode, "POSITION")
        node.command_publisher.publish.assert_not_called()
        node._update_depth_command.assert_not_called()

    def test_loaded_travel_rejects_detached_or_stale_package_feedback(self):
        for problem in ("detached", "missing_package_stamp", "stale_course"):
            with self.subTest(problem=problem):
                node = self.combined_controller()
                self.request(node, requires_package=True)
                if problem == "detached":
                    node.depth_navigation.package_attached = False
                elif problem == "missing_package_stamp":
                    node.depth_navigation.package_received_time = None
                else:
                    node.depth_navigation.course_received_time = 99
                self.update(node)
                if problem != "stale_course":
                    self.assertEqual(node.movement_failure_reason, "attached_package_feedback_unavailable")
                node._update_depth_command.assert_not_called()
                node.command_publisher.publish.assert_not_called()

    def test_mode_change_timeout_stops_and_reset_rejects_previous_run_requests(self):
        node = self.combined_controller()
        self.request(node, "POSITION")
        self.update(node)
        self.request(node, "POSITION", now=106)
        node.depth_navigation.course_received_time = 106
        self.update(node, now=106)
        self.assertEqual(node.movement_failure_reason, "movement_change_stop_timeout")
        node.command_publisher.publish.assert_not_called()
        node._update_depth_command.assert_not_called()
        node = self.combined_controller()
        self.request(node)
        node.depth_navigation.reset_sequence = 2
        self.update(node)
        self.assertIsNone(node.movement_request)
        self.request(node, epoch=1)
        self.update(node)
        node._update_depth_command.assert_not_called()
        node.command_publisher.publish.assert_not_called()

    def trajectory_status(self, node, sequence, stopped=True, x=0, now=100, epoch=1):
        from std_msgs.msg import String
        with patch.object(rospy, "get_time", return_value=now):
            node._trajectory_status_callback(String(data=json.dumps({
                "reset_sequence": epoch, "sequence": sequence, "stopped": stopped,
                "stamp_ms": now * 1000, "position": {"x": x, "y": 0, "z": 6}})))

    def test_smooth_initial_sync_requires_matching_stop_acknowledgement(self):
        node = self.smooth_controller()
        self.update(node)
        stop = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
        self.assertTrue(stop["stop"])
        self.trajectory_status(node, stop["sequence"] - 1, x=.02)
        self.update(node)
        self.assertIsNotNone(node.trajectory_execution.pending_stop_command_number)
        self.trajectory_status(node, stop["sequence"], x=.03)
        self.update(node)
        self.assertIsNone(node.trajectory_execution.pending_stop_command_number)
        self.assertEqual(node.command_position.x, .03)
        node.depth_navigation.update.assert_not_called()

    def test_missing_depth_positions_stop_without_planning_or_moving(self):
        for name in ('command_position', 'current_position', 'target_position'):
            with self.subTest(position=name):
                node = self.smooth_controller()
                node.trajectory_execution.stream.move((0, 0, 6), (.1, 0, 6), 1, 2, 100,
                                            {'stamp': 100, 'observation_stamp': 100})
                setattr(node, name, None)
                node._update_depth_command(100)
                node.depth_navigation.update.assert_not_called()
                node.command_publisher.publish.assert_not_called()
                packet = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
                self.assertTrue(packet['stop'])

    def test_missing_depth_navigation_cannot_authorize_or_publish_trajectory(self):
        node = self.smooth_controller()
        node.depth_navigation = None
        self.assertFalse(node._trajectory_ready(100))
        node._stop_trajectory(force=True, now=100)
        node._update_depth_command(100)
        node.trajectory_publisher.publish.assert_not_called()
        node.command_publisher.publish.assert_not_called()

    def test_smooth_stop_does_not_rewind_to_delayed_position(self):
        node = self.smooth_controller()
        node.trajectory_execution.needs_confirmed_stop = False
        node.trajectory_execution.stream.move((0, 0, 6), (.1, 0, 6), 1, 2, 100,
                                    {"stamp": 100, "observation_stamp": 100})
        node.command_position = Point(.1, 0, 6)
        node._stop_trajectory(now=100)
        self.assertEqual(node.command_position.x, .1)
        self.trajectory_status(node, node.trajectory_execution.pending_stop_command_number, x=.075)
        self.assertFalse(node._trajectory_ready(100))
        self.assertEqual(node.command_position.x, .075)

    def test_smooth_lost_stop_retries_same_packet_then_recovers_from_ack(self):
        node = self.smooth_controller()
        self.update(node)
        original = node.trajectory_publisher.publish.call_args[0][0].data
        self.trajectory_status(node, 0, now=100.1)
        self.update(node, 100.1)
        self.assertEqual(node.trajectory_publisher.publish.call_count, 1)
        self.trajectory_status(node, 0, now=100.6)
        self.update(node, 100.6)
        self.assertEqual(node.trajectory_publisher.publish.call_count, 2)
        self.assertEqual(node.trajectory_publisher.publish.call_args[0][0].data, original)
        self.assertEqual(node.trajectory_execution.stream.sequence, 1)
        node.depth_navigation.update.assert_not_called()
        # A lost acknowledgement also keeps the same pending stop identity.
        self.update(node, 101.2)
        self.assertEqual(node.trajectory_publisher.publish.call_count, 3)
        self.assertEqual(node.trajectory_publisher.publish.call_args[0][0].data, original)
        self.trajectory_status(node, 1, x=.075, now=101.3)
        self.update(node, 101.3)
        self.assertIsNone(node.trajectory_execution.pending_stop_command_number)
        self.assertEqual(node.command_position.x, .075)
        node.trajectory_publisher.reset_mock()
        with patch.object(node, '_update_depth_command') as advance:
            node.last_position_message_time = node.last_target_message_time = 101.4
            self.update(node, 101.4)
        advance.assert_called_once()
        node.trajectory_publisher.publish.assert_not_called()

    def test_smooth_reset_discards_pending_stop_and_rejects_old_ack(self):
        node = self.smooth_controller()
        self.update(node)
        original = node.trajectory_publisher.publish.call_args[0][0].data
        node.depth_navigation.reset_sequence = 2
        self.update(node, 100.6)
        replacement = node.trajectory_publisher.publish.call_args[0][0].data
        self.assertNotEqual(original, replacement)
        self.assertEqual(json.loads(replacement)['reset_sequence'], 2)
        self.trajectory_status(node, 1, now=100.7, epoch=1)
        self.update(node, 100.7)
        self.assertIsNotNone(node.trajectory_execution.pending_stop_command_number)
        self.trajectory_status(node, 1, now=100.8, epoch=2)
        self.update(node, 100.8)
        self.assertIsNone(node.trajectory_execution.pending_stop_command_number)

    def heuristic_sensors(self, node, front, left, right):
        from std_msgs.msg import Float32MultiArray
        with patch.object(rospy, 'get_time', return_value=100):
            node._obstacle_callback(Float32MultiArray(data=[front, -1, -1, left, right, -1, -1]))

    def heuristic_delivery_controller(self):
        node = self.controller(**{'~avoidance_mode': 'heuristic', '~use_movement_requests': True,
                                  '~require_course_feedback': True, '~obstacle_timeout': .5})
        self.course_feedback(node)
        self.heuristic_sensors(node, -1, -1, -1)
        return node

    def recovery_tick(self, node, seconds, *, sensors=True, position=True, mode='TRAVEL'):
        node.active_movement_mode = mode
        with patch.object(rospy, 'get_time', return_value=100 + seconds), \
                patch('drone_sorting.control.motion_controller.time.monotonic', return_value=seconds), \
                patch.object(rospy, 'loginfo'):
            if position:
                node._current_position_callback(Point(0, 0, 6))
            node._target_position_callback(Point(10, 0, 6))
            if sensors:
                from std_msgs.msg import Float32MultiArray
                node._obstacle_callback(Float32MultiArray(data=[.1] * 7))
            node._update_command()

    def test_clearance_hold_still_switches_preference_using_physical_feedback(self):
        node = self.controller(dynamic=False, **{'~avoidance_mode': 'heuristic'})
        for index in range(121):
            self.recovery_tick(node, index * .25)
        avoidance = node.position_navigation.heuristic_avoidance
        self.assertEqual(avoidance.preferred_direction, 'LEFT')
        self.assertEqual(node.command_position, Point(0, 0, 6))
        self.assertEqual(avoidance.credited_distance, 10.)
        with patch.object(rospy, 'get_time', return_value=131):
            node._target_position_callback(Point(11, 0, 6))
        self.assertEqual(avoidance.preferred_direction, 'RIGHT')
        self.assertIsNone(avoidance.credited_distance)

    def test_recovery_pauses_for_stale_sensors_and_precise_positioning(self):
        for problem in ('sensors', 'position', 'positioning'):
            with self.subTest(problem=problem):
                node = self.controller(dynamic=False, **{'~avoidance_mode': 'heuristic'})
                for index in range(81):
                    self.recovery_tick(node, index * .25)
                avoidance = node.position_navigation.heuristic_avoidance
                for index in range(81, 241):
                    self.recovery_tick(node, index * .25, sensors=problem != 'sensors',
                                       position=problem != 'position',
                                       mode='POSITION' if problem == 'positioning' else 'TRAVEL')
                self.assertEqual(avoidance.preferred_direction, 'RIGHT')
                self.assertLess(avoidance.no_progress_seconds, 21.)
                # Resuming excludes the inactive interval but retains prior eligible time.
                for index in range(241, 285):
                    self.recovery_tick(node, index * .25)
                self.assertEqual(avoidance.preferred_direction, 'LEFT')

    def course_feedback(self, node, now=100, **overrides):
        from std_msgs.msg import String
        data = dict(reset_sequence=1, collision_observed=False, package_attached=True)
        data.update(overrides)
        with patch.object(rospy, 'get_time', return_value=now):
            node._course_callback(String(json.dumps(data)))

    def test_heuristic_delivery_rejects_unavailable_or_unsafe_course_feedback(self):
        for problem in ('missing', 'stale', 'contact', 'detached', 'wrong_run', 'invalid'):
            with self.subTest(problem=problem):
                node = self.heuristic_delivery_controller()
                self.request(node, requires_package=True)
                if problem == 'missing':
                    node.course_feedback = None
                elif problem == 'stale':
                    self.course_feedback(node, now=99)
                elif problem == 'contact':
                    self.course_feedback(node, collision_observed=True)
                elif problem == 'detached':
                    self.course_feedback(node, package_attached=False)
                elif problem == 'wrong_run':
                    self.request(node, requires_package=True, epoch=0)
                else:
                    self.course_feedback(node, package_attached='true')
                self.update(node)
                node.command_publisher.publish.assert_not_called()

    def test_heuristic_delivery_requires_fresh_sensors_only_during_travel(self):
        from std_msgs.msg import Float32MultiArray
        for problem in ('missing', 'stale', 'short', 'nan', 'negative'):
            with self.subTest(problem=problem):
                node = self.heuristic_delivery_controller()
                self.request(node)
                if problem == 'missing':
                    node.last_obstacle_message_time = None
                elif problem == 'stale':
                    node.last_obstacle_message_time = 99
                else:
                    readings = [-1.] * 7
                    if problem == 'short':
                        readings.pop()
                    else:
                        readings[0] = float('nan') if problem == 'nan' else -2
                    node._obstacle_callback(Float32MultiArray(data=readings))
                self.update(node)
                node.command_publisher.publish.assert_not_called()
                self.request(node, 'POSITION')
                self.update(node)
                self.assertGreater(node.command_position.x, 0)
                self.assertIsNone(node.position_navigation.heuristic_avoidance.bypass_direction)

    def test_heuristic_delivery_moves_with_feedback_and_rejects_reset_or_expired_request(self):
        node = self.heuristic_delivery_controller()
        self.request(node, requires_package=True)
        self.update(node)
        self.assertGreater(node.command_position.x, 0)
        node.command_publisher.reset_mock()
        self.update(node, now=101)
        node.command_publisher.publish.assert_not_called()
        self.course_feedback(node, now=101, reset_sequence=2)
        self.update(node, now=101)
        self.assertIsNone(node.movement_request)
        self.assertIsNone(node.command_position)
        self.assertIsNone(node.obstacle_distances)
        with patch.object(rospy, 'get_time', return_value=101):
            node._current_position_callback(Point(0, 0, 6))
        self.request(node, now=101, epoch=1)
        self.update(node, now=101)
        node.command_publisher.publish.assert_not_called()

    def test_heuristic_holds_when_front_and_both_sides_are_blocked(self):
        node = self.controller(dynamic=False, **{'~avoidance_mode': 'heuristic'})
        self.heuristic_sensors(node, .1, .1, .1)
        self.update(node)
        self.assertEqual(node.command_position, Point(0, 0, 6))
        self.assertIsNone(node.position_navigation.heuristic_avoidance.bypass_direction)

    def test_heuristic_selects_only_clear_side_and_keeps_right_preference(self):
        for left, right, expected in ((-1, -1, 'RIGHT'), (.1, -1, 'RIGHT'), (-1, .1, 'LEFT')):
            with self.subTest(left=left, right=right):
                node = self.controller(dynamic=False, **{'~avoidance_mode': 'heuristic'})
                self.heuristic_sensors(node, .1, left, right)
                self.update(node)
                self.assertEqual(node.position_navigation.heuristic_avoidance.bypass_direction, expected)
                self.assertNotEqual(node.command_position, Point(0, 0, 6))

    def test_heuristic_rechecks_latched_side_before_any_further_movement(self):
        for direction, front in (('LEFT', .1), ('RIGHT', .1), ('LEFT', -1), ('RIGHT', -1)):
            with self.subTest(direction=direction, front=front):
                node = self.controller(dynamic=False, **{'~avoidance_mode': 'heuristic'})
                node.position_navigation.heuristic_avoidance.bypass_direction = direction
                node.position_navigation.heuristic_avoidance.closest_target_distance = 0.  # Divergence must not bypass the blocked-side gate.
                node.position_navigation.heuristic_avoidance.maximum_divergence_distance = .5
                self.heuristic_sensors(node, front, .1, .1)
                self.update(node)
                if front >= 0:
                    self.assertEqual(node.command_position, Point(0, 0, 6))
                else:
                    # Once the front is clear, abandon the blocked bypass.
                    self.assertIsNone(node.position_navigation.heuristic_avoidance.bypass_direction)
                    self.assertGreater(node.command_position.x, 0)

    def test_smooth_local_rejection_triggers_stop_and_recovery(self):
        node = self.smooth_controller()
        node.trajectory_execution.needs_confirmed_stop = False
        node.trajectory_execution.stream.move((0, 0, 6), (.1, 0, 6), 1, 2, 100,
                                    {"stamp": 100, "observation_stamp": 100})
        node.trajectory_execution.first_movement_command_number = 1
        self.trajectory_status(node, 1)
        self.assertFalse(node._trajectory_ready(100))
        self.assertEqual(node.trajectory_execution.pending_stop_command_number, 2)

    def test_smooth_candidate_lead_wait_recovers_when_feedback_stalls(self):
        node = self.smooth_controller()
        node.trajectory_execution.stream.move((0, 0, 6), (.2, 0, 6), 1, 2, 100,
                                    {"stamp": 100, "observation_stamp": 100})
        node.command_position = Point(.2, 0, 6)
        node.last_detected_movement_time = 99
        node.depth_navigation.update.return_value = FollowDecision("MOVE", "approved_segment", (.3, 0, 6), PathApproval(100, 100, 1))
        node._update_depth_command(100)
        self.assertIsNotNone(node.trajectory_execution.pending_stop_command_number)
        self.assertEqual(node.command_position.x, .2)

    def test_first_stop_is_session_bound_and_ramps_from_confirmed_stop(self):
        node = self.smooth_controller()
        node.surround = node.first_stop = True
        node.depth_navigation.session = 'trial'
        self.assertFalse(node._trajectory_ready(100))
        node.trajectory_execution.receive_status(json.dumps(dict(
            reset_sequence=1, sequence=1, stopped=True, stamp_ms=100000, session="trial",
            queued_segments=0, position=dict(x=0, y=0, z=6))), 100, session="trial")
        self.assertFalse(node._trajectory_ready(100))
        self.assertTrue(node._trajectory_ready(100))
        node.depth_navigation.local_goal = (.1, 0, 6)
        node.depth_navigation.update.return_value = FollowDecision(
            "MOVE", "approved_segment", (.000625, 0, 6), PathApproval(100, 100, 1))
        node._update_depth_command(100)
        packet = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
        self.assertEqual(packet['session'], 'trial')
        self.assertAlmostEqual(packet['speed'], .25/node.settings.update_rate)
        node._stop_trajectory(now=100.01)
        self.assertEqual(node.trial_speed, 0)
        node.command_publisher.publish.assert_not_called()

    def test_first_stop_requires_surround_and_ordered_execution(self):
        with self.assertRaisesRegex(ValueError, "approved surround"):
            self.controller(**{'~first_stop': True})

    def test_depth_movement_advances_command_after_position_or_trajectory_publication(self):
        for uses_trajectory in (False, True):
            with self.subTest(uses_trajectory=uses_trajectory):
                node = self.smooth_controller()
                if not uses_trajectory:
                    node.trajectory_execution = None
                node.depth_navigation.update.return_value = FollowDecision(
                    "MOVE", "approved_segment", (.025, 0, 6), PathApproval(100, 100, 1))
                # Publication must use the decision's snapshot, not mutable follower state.
                node.depth_navigation.follower.status = None
                node._update_depth_command(100)
                self.assertEqual(node.command_position, Point(.025, 0, 6))
                if uses_trajectory:
                    packet = json.loads(node.trajectory_publisher.publish.call_args[0][0].data)
                    self.assertFalse(packet["stop"])
                    self.assertEqual(packet["start"], {"x": 0, "y": 0, "z": 6})
                    self.assertEqual(packet["end"], {"x": .025, "y": 0, "z": 6})
                    node.command_publisher.publish.assert_not_called()
                else:
                    node.command_publisher.publish.assert_called_once_with(Point(.025, 0, 6))
                    node.trajectory_publisher.publish.assert_not_called()

    def test_missing_trajectory_publisher_does_not_advance_command(self):
        node = self.smooth_controller()
        node.trajectory_publisher = None
        node.depth_navigation.update.return_value = FollowDecision("MOVE", "approved_segment", (.025, 0, 6), PathApproval(100, 100, 1))
        node._update_depth_command(100)
        self.assertEqual(node.command_position, Point(0, 0, 6))
        node.command_publisher.publish.assert_not_called()

    def test_smooth_short_window_waits_without_rewind_or_stop(self):
        node = self.smooth_controller()
        node.trajectory_execution.stream.move((0,0,6),(.1,0,6),1,2,100,
                                    {"stamp":100,"observation_stamp":100})
        node.command_position = Point(.1,0,6)
        node.depth_navigation.update.return_value = FollowDecision("MOVE", "approved_segment", (.125, 0, 6), PathApproval(99.7, 99.7, 1))
        node._update_depth_command(100)
        node.trajectory_publisher.publish.assert_not_called()
        self.assertEqual(node.command_position.x,.1)
        self.assertEqual(node.trajectory_execution.stream.sequence,1)
        self.assertIsNone(node.trajectory_execution.pending_stop_command_number)

    def test_frontier_at_goal_does_not_cancel_still_approved_queued_motion(self):
        node = self.smooth_controller()
        node.trajectory_execution.stream.move((0,0,6),(.1,0,6),1,2,100,
                                    {"stamp":100,"observation_stamp":100})
        node.depth_navigation.update.return_value = Mock(state="HOLD",reason="local_goal_reached")
        node._update_depth_command(100)
        node.trajectory_publisher.publish.assert_not_called()
        self.assertTrue(node.trajectory_execution.stream.in_motion)
        node.depth_navigation.update.return_value = Mock(state="HOLD",reason="route_plan_stale")
        node._update_depth_command(100)
        self.assertIsNotNone(node.trajectory_execution.pending_stop_command_number)

    def test_configured_fifty_hz_keeps_requested_speed_with_smaller_steps(self):
        node = self.controller(dynamic=False, **{"~speed":2.,"~update_rate":50.})
        self.update(node)
        self.assertAlmostEqual(node.command_position.x,.04)
        for rate in (0,float("nan"),101):
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                self.controller(**{"~update_rate":rate})

    def test_smooth_wrong_epoch_and_stale_ack_cannot_restart(self):
        node = self.smooth_controller()
        self.update(node)
        self.trajectory_status(node, node.trajectory_execution.pending_stop_command_number, epoch=0)
        self.assertFalse(node._trajectory_ready(100))
        self.trajectory_status(node, node.trajectory_execution.pending_stop_command_number)
        self.assertFalse(node._trajectory_ready(101))
        self.assertIsNotNone(node.trajectory_execution.pending_stop_command_number)

    def test_request_mode_target_speed_are_coherent_and_legacy_updates_are_ignored(self):
        node = self.controller(**{"~use_movement_requests": True})
        self.request(node, "POSITION", target=(0, 1, 6), speed=.2)
        with patch.object(rospy, "get_time", return_value=100):
            node._target_position_callback(Point(9, 0, 6))
            node._speed_callback(Float32(.5))
        self.update(node)
        self.assertEqual(node.active_movement_mode, "POSITION")
        self.assertEqual(node.target_position, Point(0, 1, 6))
        self.assertAlmostEqual(node.command_position.y, .01)
        self.assertEqual(node.command_position.x, 0)
        node.command_publisher.reset_mock()
        self.update(node, now=100.501)
        node.command_publisher.publish.assert_not_called()

    def test_replayed_requests_do_not_replace_newer_instruction_and_malformed_requests_stop(self):
        from std_msgs.msg import String
        node = self.controller(**{"~use_movement_requests": True})
        self.request(node, target=(0, 1, 6), now=100.1)
        self.request(node, target=(1, 0, 6), now=100)
        self.update(node, now=100.1)
        self.assertEqual(node.target_position, Point(0, 1, 6))
        node.command_publisher.reset_mock()
        with patch.object(rospy, "get_time", return_value=100.1):
            node._movement_request_callback(String("{}"))
        self.update(node, now=100.1)
        node.command_publisher.publish.assert_not_called()

    def test_positioning_stops_on_stale_course_or_collision(self):
        for collision in (False, True):
            with self.subTest(collision=collision):
                node = self.combined_controller()
                self.request(node, "POSITION")
                node.trajectory_execution.stream.move(
                    (0, 0, 6), (.1, 0, 6), 1, 1, 100,
                    {"stamp": 100, "observation_stamp": 100})
                if collision:
                    node.depth_navigation.contact_detected = True
                else:
                    node.depth_navigation.course_received_time = 99
                self.update(node)
                node.command_publisher.publish.assert_not_called()
                node._update_depth_command.assert_not_called()
                self.assertTrue(json.loads(node.trajectory_publisher.publish.call_args[0][0].data)["stop"])

    def test_cancelled_mode_change_does_not_leave_an_old_timeout(self):
        node = self.combined_controller()
        self.request(node, "POSITION")
        self.update(node)
        self.request(node, "TRAVEL")
        self.update(node)
        self.assertIsNone(node.mode_change_started_time)
        self.request(node, "POSITION", now=106)
        node.depth_navigation.course_received_time = 106
        self.update(node, now=106)
        self.assertIsNone(node.movement_failure_reason)
        self.assertEqual(node.mode_change_started_time, 106)

    def test_sensor_order_matches_unity_seven_element_array(self):
        from std_msgs.msg import Float32MultiArray
        node = self.controller()
        with patch.object(rospy, 'get_time', return_value=100):
            node._obstacle_callback(Float32MultiArray(data=[1, 2, 3, 4, 5, 6, 7]))
        sensors = node.position_navigation.heuristic_avoidance.horizontal_sensors(node.obstacle_distances)
        self.assertEqual((sensors["front"], sensors["left"], sensors["right"]), (1, 4, 5))
        self.assertEqual(set(sensors), {"front", "left", "right"})

    def test_dynamic_control_waits_for_speed_and_stops_on_speed_loss(self):
        node = self.controller()
        self.update(node)
        node.command_publisher.publish.assert_not_called()
        self.speed(node, 0.2)
        self.update(node)
        self.assertAlmostEqual(node.command_position.x, 0.01)
        node.command_publisher.reset_mock()
        node.last_position_message_time = node.last_target_message_time = 101
        self.update(node, 101)
        node.command_publisher.publish.assert_not_called()

    def test_zero_speed_holds_last_command_despite_lagging_feedback(self):
        node = self.controller()
        node.command_position = Point(0.1, 0, 6)
        node.target_position = Point(0, 0, 6)
        self.speed(node, 0)
        self.update(node)
        self.assertEqual(node.command_position.x, 0.1)
        node.command_publisher.publish.assert_not_called()

    def test_delayed_five_hz_feedback_does_not_rewind_twenty_hz_commands(self):
        node = self.controller()
        commands = [0.0]
        for tick in range(1, 41):
            now = 100 + tick / 20
            if tick % 4 == 0:
                # Feedback arrives at 5 Hz and represents a command three ticks old.
                with patch.object(rospy, "get_time", return_value=now):
                    node._current_position_callback(Point(commands[max(0, tick - 3)], 0, 6))
            node.last_target_message_time = now
            self.speed(node, 0.5, now)
            self.update(node, now)
            commands.append(node.command_position.x)
        self.assertTrue(all(b >= a for a, b in zip(commands, commands[1:])))
        self.assertAlmostEqual(commands[-1], 1.0)

    def test_fresh_but_stationary_feedback_bounds_command_lead(self):
        node = self.controller()
        for tick in range(40):
            now = 100 + tick / 20
            with patch.object(rospy, "get_time", return_value=now):
                node._current_position_callback(Point(0, 0, 6))
            node.last_target_message_time = now
            self.speed(node, 0.5, now)
            self.update(node, now)
        self.assertGreater(node.command_position.x, 0)
        self.assertLessEqual(node.command_position.x, 0.25 + 1e-9)
        count = node.command_publisher.publish.call_count
        self.update(node, now)
        self.assertEqual(node.command_publisher.publish.call_count, count)

    def test_tracking_wait_resumes_when_unity_catches_up(self):
        node = self.controller()
        node.command_position = Point(0.4, 0, 6)
        node.target_position = Point(0.4, 0, 6)
        self.speed(node, 0.5)
        self.update(node)
        node.command_publisher.publish.assert_not_called()
        with patch.object(rospy, "get_time", return_value=100):
            node._current_position_callback(Point(0.4, 0, 6))
            node._target_position_callback(Point(1, 0, 6))
        self.update(node)
        self.assertAlmostEqual(node.command_position.x, 0.425)
        node.command_publisher.publish.assert_called_once()

    def test_stop_and_target_reversal_preserve_last_command_on_delayed_feedback(self):
        node = self.controller()
        self.speed(node, 0.5)
        for _ in range(4): self.update(node)
        with patch.object(rospy, "get_time", return_value=100):
            node._current_position_callback(Point(0.05, 0, 6))
        self.speed(node, 0)
        self.update(node)
        self.assertAlmostEqual(node.command_position.x, 0.1)
        with patch.object(rospy, "get_time", return_value=100):
            node._target_position_callback(Point(0, 0, 6))
        self.speed(node, 0.5)
        self.update(node)
        self.assertAlmostEqual(node.command_position.x, 0.075)

    def test_invalid_speed_stops_instead_of_retaining_previous_speed(self):
        for value in (-1, 0.6, float("nan"), float("inf")):
            with self.subTest(value=value):
                node = self.controller()
                self.speed(node, 0.2)
                self.speed(node, value)
                self.update(node)
                node.command_publisher.publish.assert_not_called()

    def test_position_and_target_timeouts_stop_publication(self):
        for missing in ("last_position_message_time", "last_target_message_time"):
            with self.subTest(missing=missing):
                node = self.controller()
                self.speed(node, 0.2)
                setattr(node, missing, 99)
                self.update(node)
                node.command_publisher.publish.assert_not_called()

    def test_invalid_position_and_target_do_not_refresh_feedback(self):
        node = self.controller()
        with patch.object(rospy, "get_time", return_value=101):
            node._current_position_callback(Point(float("nan"), 0, 6))
            node._target_position_callback(Point(0, float("inf"), 6))
        self.assertEqual(node.last_position_message_time, 100)
        self.assertEqual(node.last_target_message_time, 100)

    def test_fixed_speed_mode_and_short_final_step(self):
        node = self.controller(dynamic=False, **{"~speed": 2.0})
        self.update(node)
        self.assertAlmostEqual(node.command_position.x, 0.1)
        node.command_position.x = 0.985
        node.current_position = Point(0.985, 0, 6)
        self.update(node)
        self.assertAlmostEqual(node.command_position.x, 1.0)

    def test_invalid_command_lead_is_rejected(self):
        for value in (0, -1, float("nan"), float("inf")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.controller(**{"~maximum_command_lead": value})

    def test_invalid_timeout_configuration_is_rejected(self):
        for name in ("~position_timeout", "~target_timeout", "~speed_timeout"):
            for value in (-1, float("nan"), float("inf")):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    self.controller(**{name: value})

    def test_waiting_for_first_position_does_not_hold_callback_lock(self):
        node = self.camera_node()
        node.position = None
        rate = Mock()
        rate.sleep.side_effect = lambda: self.assertFalse(node.lock.locked())
        with patch.object(rospy, "Rate", return_value=rate), \
                patch.object(rospy, "is_shutdown", side_effect=[False, True]), \
                patch.object(rospy, "get_time", return_value=100):
            node.run()
        rate.sleep.assert_called_once()

    def camera_node(self):
        with patch.object(rospy, "get_param", side_effect=lambda key, default: default), \
                patch.object(rospy, "Publisher", side_effect=lambda *args, **kwargs: Mock()), patch.object(rospy, "Subscriber"):
            node = DeliveryMission()
        node.position = (12, 55, 6)
        node.position_received_time = 99
        return node

    def test_default_mission_always_starts_with_observation_access(self):
        node = self.camera_node()
        self.assertEqual(node.guidance.phase, "ASCEND_TO_OBSERVATION")
        self.assertEqual(node.guidance.delivery.dropoff_x, 12.0)
        self.assertIsNotNone(node.guidance.access)

    def test_mission_uses_configured_destination_and_observation_point(self):
        parameters = {"~dropoff_x": -4.0, "~dropoff_y": 42.0, "~observation_x": 30.0}
        with patch.object(rospy, "get_param", side_effect=lambda key, default: parameters.get(key, default)), \
                patch.object(rospy, "Publisher"), patch.object(rospy, "Subscriber"):
            node = DeliveryMission()
        self.assertEqual(node.guidance.delivery.dropoff_x, -4.0)
        self.assertEqual(node.guidance.delivery.dropoff_y, 42.0)
        self.assertEqual(node.guidance.access.observation_x, 30.0)

    def run_camera_once(self, node):
        with patch.object(rospy, "Rate"), patch.object(rospy, "loginfo"), \
                patch.object(rospy, "is_shutdown", side_effect=[False, True]), \
                patch.object(rospy, "get_time", return_value=100):
            node.run()

    def test_delivery_stops_on_stale_feedback(self):
        from drone_sorting.mission.delivery_guidance import DeliveryGuidance
        node = self.camera_node()
        node.guidance = DeliveryGuidance()
        node.guidance.pickup.center = (32.8, 24, 0.3)
        node.guidance.stage = "TRAVEL_TO_DROPOFF"
        self.run_camera_once(node)
        self.assertEqual(node.guidance.phase, "FAILED")
        self.assertEqual(node.guidance.reason, "position_feedback_unavailable")
        self.assertEqual(node.speed.publish.call_args[0][0].data, 0)

    def test_completed_delivery_is_not_overwritten_after_unity_exits(self):
        from drone_sorting.mission.delivery_guidance import DeliveryGuidance
        from std_msgs.msg import String
        node = self.camera_node()
        node.guidance = DeliveryGuidance()
        node.guidance.stage = "COMPLETE"
        self.run_camera_once(node)
        self.assertEqual(node.guidance.phase, "COMPLETE")
        self.assertEqual(node.speed.publish.call_args[0][0].data, 0)
        with patch.object(rospy, "get_time", return_value=100):
            node.receive_course(String('{"reset_sequence": 1}'))
            node.receive_course(String('{"reset_sequence": 2}'))
        self.assertEqual(node.guidance.phase, "COMPLETE")

    def test_delivery_publishes_the_existing_public_mission_sequence(self):
        node = self.camera_node()
        node.position_received_time = 100
        node.guidance = Mock(center=(32.8, 24, 0.3), stage="PICKUP")
        for phase in ("APPROACH", "WAIT_FOR_PICKUP", "LIFT", "CARRY_ASCEND", "CARRY",
                      "LOWER", "WAIT_FOR_DROP", "SETTLE", "COMPLETE"):
            node.guidance.phase = phase
            node.guidance.update_command.return_value = {"phase": phase, "target": node.position,
                                               "speed": 0, "action": "", "reason": None,
                                               "movement": "HOLD", "requires_package": False}
            self.run_camera_once(node)
        states = [call[0][0].data for call in node.state.publish.call_args_list]
        self.assertEqual(states, ["IDLE", "GO_TO_PICKUP", "WAIT_FOR_PICKUP", "GO_TO_DROPOFF",
                                  "WAIT_FOR_DROP", "COMPLETE"])


    def test_access_stops_on_stale_feedback(self):
        from drone_sorting.mission.delivery_guidance import DeliveryGuidance, ObservationAccessSettings
        node = self.camera_node()
        node.guidance = DeliveryGuidance(access_settings=ObservationAccessSettings())
        self.run_camera_once(node)
        self.assertEqual(node.guidance.phase, "FAILED")
        self.assertEqual(node.guidance.reason, "position_feedback_unavailable")
        self.assertEqual(node.speed.publish.call_args[0][0].data, 0)

    def test_access_and_approach_publish_go_to_pickup_once(self):
        node = self.camera_node()
        node.position_received_time = 100
        node.guidance = Mock(center=None, stage="TRAVEL_TO_PICKUP")
        for phase in ("ASCEND_TO_OBSERVATION", "GO_TO_OBSERVATION", "HOVER", "OBSERVE", "APPROACH"):
            node.guidance.phase = phase
            node.guidance.update_command.return_value = {"phase": phase, "target": node.position,
                                               "speed": 0, "action": "", "reason": None,
                                               "movement": "HOLD", "requires_package": False}
            self.run_camera_once(node)
        states = [call[0][0].data for call in node.state.publish.call_args_list]
        self.assertEqual(states, ["IDLE", "GO_TO_PICKUP"])
