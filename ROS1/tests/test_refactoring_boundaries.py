"""Guard the dependency boundaries needed by offline sensing and mission checks."""
import subprocess
import sys
import unittest

from drone_sorting.mission.physical_delivery import CourseFeedback, DeliveryPhase, PhysicalDelivery


class RefactoringBoundaryTests(unittest.TestCase):
    def test_offline_consumers_import_without_ros(self):
        result = subprocess.run([sys.executable, '-c', '''
import sys
import drone_sorting.mapping.observations
import drone_sorting.mission.physical_delivery
import analyze_front_sensor_coverage
import run_front_navigation_trial
assert not any(name.split('.')[0] in ('rospy', 'message_filters', 'sensor_msgs', 'geometry_msgs')
               for name in sys.modules)
'''], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_same_tick_feedback_requires_release_publication_first(self):
        physical = PhysicalDelivery()
        physical.mission_started = True
        physical.mission_course_run_number = 1
        phase = DeliveryPhase('DROPOFF', 'VERIFIED', 'WAIT_FOR_DROP', 5., 5.)
        delivered = CourseFeedback(1, False, True, False)
        physical.receive_course(delivered, 100., phase, require_confirmation=True)
        self.assertFalse(physical.delivery_confirmed)
        physical.action_published('DROP', 100.)
        self.assertFalse(physical.delivery_confirmed)
        physical.receive_course(delivered, 100., phase, require_confirmation=True)
        self.assertTrue(physical.delivery_confirmed)
        physical.receive_course(CourseFeedback(2, False, True, False), 100., phase,
                                require_confirmation=True)
        self.assertFalse(physical.delivery_confirmed)

    def test_pickup_ack_waits_for_attachment_and_keeps_original_ack_time(self):
        physical = PhysicalDelivery()
        phase = DeliveryPhase('PICKUP', 'WAIT_FOR_PICKUP', 'LOWER', 5., 5.)
        physical.mission_started = True
        physical.mission_course_run_number = 1
        physical.receive_course(CourseFeedback(1, False, False, False), 100., phase,
                                require_confirmation=True)
        physical.action_published('PICKUP', 100.)
        self.assertFalse(physical.accept_status('PICKUP_DONE', 100.1, phase))
        self.assertEqual(physical.pickup_decision(100.1, phase), (None, False))
        physical.accept_status('PICKUP_DONE', 100.2, phase)
        self.assertEqual(physical.pickup_acknowledged_time, 100.1)
        physical.receive_course(CourseFeedback(1, True, False, False), 100.3, phase,
                                require_confirmation=True)
        self.assertEqual(physical.pickup_decision(100.3, phase), (None, True))
        self.assertEqual(physical.pickup_decision(105.01, phase), ('pickup_attachment_timeout', False))
