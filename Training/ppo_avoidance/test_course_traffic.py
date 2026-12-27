"""The course simulator's traffic against DynamicForkliftVerification's replay in Unity: a drone
that flies the measured route and never dodges meets both trucks and the flag at every speed.

  python Training/ppo_avoidance/test_course_traffic.py
"""
import json
import math
import unittest
from collections import Counter

import numpy as np

import fly_course

TRUCK = dict(half_width=4.536148, reverse_range=0., turn_radius=0., hold=5., stop_at_end=True, advance_seconds=.5)
FIRST = dict(TRUCK, name="first", lo=[38.463852, 82.24086, 0.], hi=[47.536148, 87.75914, 4.466], travel=[4.],
             reverse_range=14., speed=2.5, trigger_seconds=8., recheck_seconds=4.,
             approach=[[30, 80.5], [49.3, 80.5], [49.3, 85]])
# Starts across the first truck's direction: 5.5 m wide on X, 9.1 m long on Y.
SECOND = dict(TRUCK, name="second", lo=[27.74086, 119.463852, 0.], hi=[33.25914, 128.536148, 4.466], travel=[12.5],
              turn_radius=4., half_width=2.75914, speed=2.7, trigger_seconds=5.5, recheck_seconds=3.,
              initial_speed=2., fallback_radius=6., fallback_seconds=10.,
              approach=[[49.3, 90], [46.3, 96.5], [48, 96.5], [48, 102.3], [47, 103.5], [41.5, 120]])
FLAG = dict(TRUCK, name="flag", lo=[38.97, 129.3325, 2.64], hi=[39.67, 129.3875, 3.36], travel=[-10.], speed=1.5,
            lane=[39.32, 129.36], door=[34., 129.], door_radius=5., exit_distance=4., half_width=0., trigger_seconds=7.5,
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


def start(truck, at, step, until, frames=150):
    """Fly from `at` by `step` metres a frame until the truck leaves; returns where the drone is then."""
    at = np.array(at, float)
    truck.advance((*at, 3.), .02)
    for _ in range(frames):
        if until():
            break
        at = at + step
        truck.advance((*at, 3.), .02)
    return at


class CourseTraffic(unittest.TestCase):
    """The numbers are DynamicForkliftVerification's, measured on the scene itself."""

    def test_both_trucks_meet_a_drone_that_never_dodges(self):
        # With no head start, as in the scene's own check. At the shorter lead the flag may be missed there too.
        for speed in (.6, 1.2, 2., 3.):
            with self.subTest(speed=speed):
                specs = [dict(s, advance_seconds=0.) for s in (FIRST, SECOND, FLAG)]
                _, hits, launches = replay(speed, specs)
                self.assertLessEqual({"first", "second"}, hits)
                self.assertIn("flag", launches)

    def test_first_truck_passes_early_on_either_side_and_stays(self):
        for x, end in ((30., 29.), (46., 47.)):
            truck = fly_course.Mover(FIRST)
            start(truck, (x, 75.), (0., .02), lambda: truck.phase)
            self.assertAlmostEqual(truck.prediction.eta, 8.5, delta=.04)
            for _ in range(399):
                truck.advance((86. - x, 80., 3.), .02)
            self.assertAlmostEqual(truck.centre[0], x, delta=.1)  # half a second before the drone
            for _ in range(600):
                truck.advance((86. - x, 80., 3.), .02)
            self.assertAlmostEqual(truck.centre[0], end, delta=.01)
            self.assertFalse(truck.velocity.any())

    def test_second_truck_starts_at_a_fixed_pace_then_corrects_it(self):
        truck = fly_course.Mover(SECOND)
        at = start(truck, (40., 112.), (0., .02), lambda: truck.phase)
        self.assertAlmostEqual(truck.prediction.eta, 6., delta=.04)
        self.assertEqual(truck.prediction.launch, 2.)
        for _ in range(274):
            at = at + (0., .02)
            truck.advance((*at, 3.), .02)
        self.assertIsNone(truck.recheck)
        self.assertAlmostEqual(truck.centre[0], 40., delta=.1)
        for _ in range(600):
            truck.advance((*at, 3.), .02)
        np.testing.assert_allclose(truck.centre[:2], (43., 120.), atol=1e-6)
        lo, hi = truck.box()
        np.testing.assert_allclose((hi - lo)[:2], (9.0723, 5.51828), atol=1e-3)

    def test_second_truck_also_starts_when_a_detour_comes_near(self):
        truck = fly_course.Mover(SECOND)
        for x in (48., 47.97):  # too far
            truck.advance((x, 116., 3.), .02)
        self.assertEqual(truck.phase, 0)
        for x in (46., 46., 46., 46., 46., 46.03):  # hovering, then retreating
            truck.prediction.previous = np.array((x, 116.)) if x == 46. else truck.prediction.previous
            truck.advance((x, 116., 3.), .02)
        self.assertEqual(truck.phase, 0)
        truck.advance((45.99, 116., 3.), .02)
        self.assertEqual(truck.phase, 1)
        self.assertAlmostEqual(truck.prediction.launch, truck.length / 10., delta=.01)

    def test_worker_starts_on_a_sideways_approach_and_clears_the_door(self):
        worker = fly_course.Mover(FLAG)
        for x in [36.] * 10 + [36.03]:
            worker.advance((x, 128.36, 3.), .02)
        self.assertEqual(worker.phase, 0)
        worker.advance((36., 128.36, 3.), .02)
        self.assertAlmostEqual(worker.velocity[0], -1.5, places=6)
        for _ in range(500):
            worker.advance((36., 128.36, 3.), .02)
        self.assertAlmostEqual(worker.centre[0] - worker.home[0], -14., places=6)


class TrainingTraffic(unittest.TestCase):
    """The mission arenas PPO trains in move their traffic as this simulator does (MissionTrafficCheck.Run)."""

    def test_same_places_at_every_step(self):
        path = fly_course.ROOT / "Training/results/course/mission_traffic.json"
        if not path.exists():
            self.skipTest("run CourseVoxelDump.Run and MissionTrafficCheck.Run in Unity first")
        specs = json.loads((path.parent / "cells.json").read_text())["traffic"]
        self.assertEqual(len(specs), 5)
        moved = Counter()
        for number, flight in enumerate(json.loads(path.read_text())["flights"]):
            movers = [fly_course.Mover(s) for s in specs]
            centres = np.array([[c[a] for a in "xyz"] for c in flight["centres"]]).reshape(-1, len(movers), 3)
            for at, there in zip(flight["drone"], centres):
                before = [m.phase for m in movers]
                for m in movers:
                    m.advance((at["x"], at["y"], 2.8), .02)
                here = np.array([m.centre for m in movers])
                # Training starts a mover one step later, and arena positions are float32.
                self.assertLess(np.abs(here - there).max(), .12, (number, flight["speed"], here - there))
                moved.update(m.spec["name"] for m, b in zip(movers, before) if m.phase and not b)
        self.assertEqual(len(moved), 5, moved)


class Visibility(unittest.TestCase):
    def test_a_wall_hides_what_is_behind_it(self):
        states = np.ones((48, 48, 24), np.uint8)
        indices = np.zeros(states.shape, "<u2")
        states[30, 10:38, :] = 2
        states[36:38, 22:26, 10:14] = 2  # hidden behind the wall
        states[14:16, 22:26, 10:14] = 2  # in view on the other side
        indices[36:38, 22:26, 10:14], indices[14:16, 22:26, 10:14] = 2, 3
        velocities = [(0., 0., 0.), (0., 0., 0.), (1., 0., 0.), (0., 1., 0.)]
        seen, kept, samples = fly_course.visible((.1, .1, .1), (-24, -24, -12), states, indices, velocities)
        self.assertTrue((seen[30, 20:28, 12] == 2).all())
        self.assertTrue((seen[31:, 24, 12] == 0).all())
        self.assertEqual(seen[15, 24, 12], 2)
        self.assertEqual(samples, [(0., 0., 0.), (0., 0., 0.), (0., 1., 0.)])
        self.assertEqual(set(np.unique(kept)), {0, 2})
        self.assertFalse(kept[seen != 2].any())


if __name__ == "__main__":
    unittest.main()
