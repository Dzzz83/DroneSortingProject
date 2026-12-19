"""Physical properties of short acceleration/cruise/braking segments."""
import json
import math
import unittest

from drone_sorting.control.speed_profile import next_segment
from drone_sorting.control.path_approval import PathApproval
from drone_sorting.control.trajectory_execution import TrajectoryExecution
from drone_sorting.control.approved_trajectory import InsufficientTrajectoryTime


class SpeedProfileTests(unittest.TestCase):
    def test_short_and_long_legs_finish_at_rest_without_overshoot(self):
        for distance in (.00001, .01, .25, 2., 10.):
            for ceiling in (.1, .4, 2.):
                with self.subTest(distance=distance, ceiling=ceiling):
                    remaining, speed = distance, 0.
                    peak = 0.
                    for _ in range(10000):
                        if remaining < 1e-9:
                            break
                        segment = next_segment(remaining, speed, ceiling)
                        self.assertGreater(segment.distance, 0)
                        self.assertLessEqual(segment.distance, remaining)
                        self.assertLessEqual(segment.duration, .0800001)
                        self.assertAlmostEqual(segment.time_remaining(segment.distance), segment.duration)
                        slope = (segment.end_speed - speed) / segment.duration
                        self.assertGreaterEqual(slope, -1.500001)
                        self.assertLessEqual(slope, 1.000001)
                        speed = segment.end_speed
                        peak = max(peak, speed)
                        remaining -= segment.distance
                    self.assertLess(remaining, 1e-9)
                    self.assertLess(speed, 1e-6)
                    self.assertLessEqual(peak, ceiling + 1e-7)
                    if distance == 10.:
                        self.assertAlmostEqual(peak, ceiling)

    def test_lower_ceiling_brakes_without_instant_speed_jump(self):
        segment = next_segment(10., 2., .5)
        self.assertAlmostEqual(segment.end_speed, 1.97)

    def test_near_peak_transition_does_not_emit_a_float32_zero_length_piece(self):
        # Captured boundary from astar12 at ROS Y=81.81165954589846.
        speed = 1.3000000000000007
        remaining = 82.375 - 81.81165954589846
        segment = next_segment(remaining, speed, 2.)
        self.assertGreater(segment.distance, .00002)
        self.assertLessEqual(segment.end_speed, speed)

    def test_unsafe_or_invalid_inputs_fail_closed(self):
        for args in ((.1, 2., 2.), (1., 0., 0.), (1., 0., 3.),
                     (math.nan, 0., 1.), (1., -1., 1.)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                next_segment(*args)


class ProfileQueueTests(unittest.TestCase):
    def setUp(self):
        self.execution = TrajectoryExecution()
        self.execution.reset(1)
        self.execution.needs_confirmed_stop = False
        self.execution.stream.clock = lambda: 100.
        self.approval = PathApproval(100., 100., 1)

    def test_refill_reserves_eighty_milliseconds_for_delivery_and_frame_timing(self):
        position = (0., 0., 3.)
        speed = 0.
        for _ in range(6):
            segment = next_segment(10., speed, 2.)
            end = (position[0] + segment.distance, 0., 3.)
            self.execution.prepare_profile(position, (0., 0., 3.), end,
                                           segment, 2., 100., self.approval)
            position, speed = end, segment.end_speed
        segment = next_segment(10., speed, 2.)
        with self.assertRaises(InsufficientTrajectoryTime):
            self.execution.prepare_profile(position, (0., 0., 3.),
                                           (position[0] + segment.distance, 0., 3.),
                                           segment, 2., 100., self.approval)

    def test_start_ramp_is_serialized_with_short_deadline(self):
        segment = next_segment(10., 0., 2.)
        packet = json.loads(self.execution.prepare_profile(
            (0., 0., 3.), (0., 0., 3.), (segment.distance, 0., 3.),
            segment, 2., 100., self.approval))
        self.assertEqual(packet['start_speed'], 0.)
        self.assertAlmostEqual(packet['end_speed'], .02)
        self.assertEqual(packet['profile'], 'linear_speed_v1')
        self.assertLessEqual(packet['expires_ms'] - packet['issued_ms'], 200)

    def test_pending_slow_ramp_uses_its_own_execution_time(self):
        first = next_segment(10., 0., 2., horizon=.08)
        start, end = (0., 0., 3.), (first.distance, 0., 3.)
        self.execution.prepare_profile(start, start, end, first, 2., 100., self.approval)
        second = next_segment(10., first.end_speed, 2., horizon=.08)
        before = self.execution.stream.sequence
        with self.assertRaises(InsufficientTrajectoryTime):
            self.execution.prepare_profile(end, start, (end[0]+second.distance, 0., 3.),
                                           second, 2., 100., self.approval)
        self.assertEqual(self.execution.stream.sequence, before)
        # Confirmed progress retires the first segment and permits the next one.
        self.execution.prepare_profile(end, end, (end[0]+second.distance, 0., 3.),
                                       second, 2., 100., self.approval)

    def test_turn_is_rejected_without_mutating_stream_and_stop_clears_profile(self):
        first = next_segment(10., 0., 2., horizon=.08)
        start, end = (0., 0., 3.), (first.distance, 0., 3.)
        self.execution.prepare_profile(start, start, end, first, 2., 100., self.approval)
        before = self.execution.stream.sequence
        with self.assertRaises(ValueError):
            self.execution.prepare_profile(end, end, (end[0], .01, 3.), first, 2., 100., self.approval)
        self.assertEqual(self.execution.stream.sequence, before)
        self.execution.request_stop(1, 100.)
        self.assertEqual(self.execution.profile_speed, 0.)
        self.assertEqual(self.execution.profile_queue, [])
