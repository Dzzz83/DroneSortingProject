"""The teacher against the controller's own clearance rule, the traffic at its shortest warning, and an off-route start.

  python Training/ppo_avoidance/test_teacher.py      # about a minute; needs Training/results/course
"""
import logging
import sys
import unittest
from types import SimpleNamespace

import numpy as np

import fly_course

logging.disable(logging.CRITICAL)
if "rospy" not in sys.modules:
    fly_course.install_fake_ros()
import teacher  # noqa: E402  needs the stand-in ROS

COURSE = fly_course.Course(fly_course.ROOT / "Training/results/course")


def fly(speed, start=(34., 50., 2.8), warning=1.):
    traffic = [dict(s, trigger_seconds=s["trigger_seconds"] * warning) for s in COURSE.traffic]
    return fly_course.fly(COURSE, start, (34., 143.5, 2.8), "teacher", speed,
                          fly_course.planner_params("teacher", None), traffic=traffic)


class TeacherFlights(unittest.TestCase):
    def test_sweeps_match_the_controller(self):
        box = SimpleNamespace(half_x=1.58, half_y=1.58, below=1.5, above=.772)
        terrain, rng = teacher.Terrain(COURSE, box, 2.8), np.random.default_rng(0)
        x, y, h = rng.uniform(21, 55, 2000), rng.uniform(46, 149, 2000), rng.uniform(-3.14, 3.14, 2000)
        X, Y = x + .1 * np.cos(h), y + .1 * np.sin(h)
        clearance = object.__new__(teacher.ObservedClearance)
        clearance.__dict__.update(
            envelope=box, resolution=.25, lower=tuple(COURSE.origin), prefix=terrain.query.prefix, checked={},
            bounds=tuple((int(o), int(o + n - 1)) for o, n in zip(COURSE.origin, COURSE.cells.shape)))
        expected = [clearance.sweep_free((a, b, 2.8), (c, d, 2.8)) for a, b, c, d in zip(x, y, X, Y)]
        found = terrain.swept(np.column_stack((x, X)), np.column_stack((y, Y)))[:, 0]
        self.assertFalse((found & ~np.array(expected)).any())
        self.assertGreater(np.mean(found == expected), .98)

    def arrives(self, **trip):
        r = fly(**trip)
        self.assertTrue(r["arrived"], f"{trip}: {r['terminal']} at {r['end']}")
        self.assertIsNone(r["contact"])
        self.assertIn("Longitudinal forklift collision", r["launched"])  # it opened the door itself

    def test_shortest_warning(self):
        self.arrives(speed=1.2, warning=.6)

    def test_mission_at_top_speed(self):
        self.arrives(speed=2.)

    def test_from_east_of_the_trigger_lane(self):  # where PPO finds the door shut for good
        self.arrives(speed=1.4, start=(51., 116., 2.8))


if __name__ == "__main__":
    unittest.main()
