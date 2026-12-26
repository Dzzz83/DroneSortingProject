"""The course simulator's traffic against DynamicForkliftVerification's replay in Unity: a drone
that flies the measured route and never dodges meets both trucks and the flag at every speed.

  python Training/ppo_avoidance/test_course_traffic.py
"""
import math
import unittest

import numpy as np

import fly_course

TRUCK = dict(trigger_seconds=6., speed=2.5, half_width=4.536148, reverse_range=0., turn_radius=0., hold=5., stop_at_end=False)
FIRST = dict(TRUCK, name="first", lo=[38.463852, 82.24086, 0.], hi=[47.536148, 87.75914, 4.466], travel=[4.],
             reverse_range=14., approach=[[30, 80.5], [49.3, 80.5], [49.3, 85]])
# Starts across the first truck's direction: 5.5 m wide on X, 9.1 m long on Y.
SECOND = dict(TRUCK, name="second", lo=[27.74086, 119.463852, 0.], hi=[33.25914, 128.536148, 4.466], travel=[12.5],
              turn_radius=4., half_width=2.75914, hold=0., stop_at_end=True,
              approach=[[49.3, 90], [46.3, 96.5], [48, 96.5], [48, 102.3], [47, 103.5], [41.5, 120]])
FLAG = dict(TRUCK, name="flag", lo=[38.97, 129.3325, 2.64], hi=[39.67, 129.3875, 3.36], travel=[-10.], speed=1.5,
            lane=[39.32, 129.36], half_width=0., hold=0., stop_at_end=True,
            approach=[[41.5, 120], [39.5, 126], [37.1, 129.36]])
ROUTE = [(30, 80.5), (49.3, 80.5), (49.3, 90), (46.3, 96.5), (48, 96.5), (48, 102.3), (47, 103.5), (39.5, 126),
         (37.1, 129.36), (34, 129.5), (34, 134)]


def replay(speed, specs, dt=.02):
    movers, hits, launches, seconds = [fly_course.Mover(s) for s in specs], set(), {}, 0.
    at = np.array(ROUTE[0], float)
    for target in np.array(ROUTE[1:], float):
        while math.dist(at, target) > 1e-9:
            gap = target - at
            at = at + gap * min(1., speed * dt / float(np.hypot(*gap)))
            seconds += dt
            for m in movers:
                before = m.phase
                m.advance((*at, 3.), dt)
                if m.phase and not before:
                    launches[m.spec["name"]] = seconds
                if m.velocity.any() and m.touches((*at, 3.)):
                    hits.add(m.spec["name"])
    return movers, hits, launches


class CourseTraffic(unittest.TestCase):
    def test_every_mover_meets_a_drone_that_never_dodges(self):
        for speed in (.6, 1.2, 2., 3.):
            with self.subTest(speed=speed):
                self.assertEqual(replay(speed, (FIRST, SECOND, FLAG))[1], {"first", "second", "flag"})

    def test_second_truck_turns_and_parks_across_the_yard(self):
        truck = replay(1.2, (SECOND,))[0][0]
        np.testing.assert_allclose(truck.centre[:2], (43., 120.), atol=1e-6)
        lo, hi = truck.box()
        np.testing.assert_allclose((hi - lo)[:2], (9.0723, 5.51828), atol=1e-3)

    def test_first_truck_reverses_for_a_drone_on_its_other_side(self):
        for x, sign in ((30., -1.), (46., 1.)):
            truck, y = fly_course.Mover(FIRST), 77.
            while not truck.phase and y < 85:
                y += .02
                truck.advance((x, y, 3.), .02)
            self.assertEqual(truck.direction, sign)
            for _ in range(299):
                truck.advance((x, y, 3.), .02)
            self.assertAlmostEqual(truck.centre[0], x, delta=.1)


if __name__ == "__main__":
    unittest.main()
