"""Transport-boundary checks for the sole occupancy movement owner."""
import json
import unittest
from unittest.mock import Mock, patch
from std_msgs.msg import String
from test_occupancy import snapshot
from drone_sorting.control.motion_controller import MotionController
from drone_sorting.interfaces.movement_request import MovementRequest

class OccupancyControllerTests(unittest.TestCase):

    def setUp(self):
        self.patches = [patch('rospy.get_param', side_effect=lambda name, default: [4.0, 5.0, 3.0] if name == '~destination' else default), patch('rospy.Publisher'), patch('rospy.Subscriber'), patch('rospy.get_time', return_value=100.0)]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)
        self.node = MotionController()
        self.node.receive_grid(String(json.dumps(snapshot())))
        self.node.receive_course(String(json.dumps(dict(reset_sequence=0, package_attached=True, collision_observed=False, unity_session_id='test'))))
        self.assertEqual(self.node.update(100.0), 'awaiting_confirmed_stop')
        stop = self.node.execution.pending_stop_command_number
        self.node.receive_feedback(String(json.dumps(dict(session='test', reset_sequence=0, sequence=stop, stopped=True, stamp_ms=100000, queued_segments=0, position=dict(x=4.0, y=4.0, z=3.0)))))
        self.node.update(100.0)
        self.node.publisher.reset_mock()

    def test_fresh_snapshot_commands_only_one_axis_and_pins_session(self):
        self.assertEqual(self.node.update(100.0), 'MOVING')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertEqual(packet['session'], 'test')
        self.assertEqual(packet['start']['x'], packet['end']['x'])
        self.assertEqual(packet['start']['z'], packet['end']['z'])
        self.assertGreater(packet['end']['y'], packet['start']['y'])
        self.assertLessEqual(packet['expires_ms'] - packet['issued_ms'], 200)

    def test_bad_grid_invalidates_authorization_until_a_new_valid_snapshot(self):
        self.node.receive_grid(String('{broken'))
        self.assertTrue(self.node.update(100.0).startswith('invalid_input'))
        self.assertIsNone(self.node.map.current)
        self.assertEqual(self.node.update(100.0), 'occupancy_unavailable')

    def test_lost_load_and_stale_course_hold(self):
        self.node.course[0]['package_attached'] = False
        self.assertEqual(self.node.update(100.0), 'package_not_attached')
        self.node.course[0]['package_attached'] = True
        self.assertEqual(self.node.update(100.6), 'occupancy_unavailable')

    def test_reset_ends_an_active_trial(self):
        self.node.receive_grid(String(json.dumps(snapshot(2, reset_sequence=1))))
        self.node.course[0]['reset_sequence'] = 1
        self.node.update(100.0)
        self.assertEqual(self.node.terminal, 'course_reset')

    def test_float32_altitude_does_not_prevent_exact_horizontal_goal(self):
        altitude = 2.799999952316284
        self.node.command = (4.0, 4.0, altitude)
        self.node.goal = (4.0, 5.0, 2.8)
        self.node.execution.status['position']['z'] = altitude
        self.assertEqual(self.node.update(100.0), 'MOVING')
        self.assertEqual(self.node.route[-1], (4.0, 5.0, altitude))

    def test_arrival_requires_stopped_feedback_and_an_empty_queue(self):
        self.node.command = (4.0, 5.0, 3.0)
        self.node.execution.status['position']['y'] = 5.0
        self.node.execution.status['stopped'] = False
        self.assertEqual(self.node.update(100.0), 'stopping_at_goal')
        self.assertIsNone(self.node.terminal)
        self.node.execution.status['stopped'] = True
        self.node.execution.status['queued_segments'] = 0
        self.assertEqual(self.node.update(100.0), 'ARRIVED')
        self.assertEqual(self.node.terminal, 'ARRIVED')

    def test_low_speed_segments_fit_inside_the_execution_deadline(self):
        self.node.speed = .1
        self.assertEqual(self.node.update(100.), 'MOVING')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertAlmostEqual(packet['end']['y'] - packet['start']['y'], .008)

    def assert_assembly_stop(self, data):
        self.assertEqual(self.node.update(100.0), 'MOVING')
        self.node.receive_grid(String(json.dumps(data)))
        self.assertEqual(self.node.update(100.0), 'assembly_changed')
        packet = json.loads(self.node.publisher.publish.call_args[0][0].data)
        self.assertTrue(packet['stop'])
        self.assertFalse(self.node.route)
        self.assertEqual(self.node.update(100.0), 'awaiting_confirmed_stop')
        self.node.receive_feedback(String(json.dumps(dict(
            session='test', reset_sequence=0, sequence=packet['sequence'],
            stopped=True, stamp_ms=100000, queued_segments=0,
            position=dict(x=4., y=4., z=3.)))))
        self.assertEqual(self.node.update(100.0), 'awaiting_confirmed_stop')
        self.assertEqual(self.node.command, (4., 4., 3.))

    def test_geometry_change_cancels_queue_before_replanning(self):
        data = snapshot(2)
        data['geometry'][0]['bounds'][3] += .1
        self.assert_assembly_stop(data)
        self.assertEqual(self.node.update(100.0), 'MOVING')

    def test_load_change_requires_stop_even_when_boxes_are_unchanged(self):
        self.node.loaded_trial = False
        self.node.request = MovementRequest('TRAVEL', self.node.goal, .4, 100., reset_sequence=0)
        self.assert_assembly_stop(snapshot(2, loaded=False))
        self.assertEqual(self.node.update(100.0), 'MOVING')

    def test_invalid_algorithm_is_rejected_before_publishers_are_created(self):
        with patch('rospy.get_param', side_effect=lambda name, default: 'invalid' if name == '~algorithm' else default), patch('rospy.Publisher') as publisher:
            with self.assertRaisesRegex(ValueError, 'algorithm'):
                MotionController()
            publisher.assert_not_called()

    def test_heuristic_selection_is_fixed_at_startup(self):
        with patch('rospy.get_param', side_effect=lambda name, default: 'heuristic' if name == '~algorithm' else default):
            node = MotionController()
        self.assertEqual(node.algorithm, 'heuristic')
        with patch('rospy.get_param', return_value='astar'):
            node.update(100.)
        self.assertEqual(node.algorithm, 'heuristic')

    def test_invalid_heuristic_tuning_is_rejected_before_publishers(self):
        invalid = dict(step_m=.25, opening_m=.5, divergence_m=2.5,
                       recovery_s=float('nan'), maximum_recoveries=4)
        with patch('rospy.get_param', side_effect=lambda name, default: 'heuristic' if name == '~algorithm' else invalid if name == '~heuristic' else default), patch('rospy.Publisher') as publisher:
            with self.assertRaisesRegex(ValueError, 'tuning'):
                MotionController()
            publisher.assert_not_called()
