"""The student's inputs, memory and exported networks.

  python Training/ppo_avoidance/test_student.py      # under a minute; needs Training/results/course and torch
"""
import logging
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

import fly_course

logging.disable(logging.CRITICAL)
if "rospy" not in sys.modules:
    fly_course.install_fake_ros()
import student  # noqa: E402  needs the stand-in ROS
from drone_sorting.mapping import ppo_history  # noqa: E402
import train_student  # noqa: E402

COURSE = fly_course.Course(fly_course.ROOT / "Training/results/course")


def networks(context, folder):
    import torch
    torch.manual_seed(3)
    net = train_student.build(context)
    for p in net.parameters():  # so that nothing under test is zero
        if not p.any():
            torch.nn.init.normal_(p, std=.3)
    net.eval()
    train_student.export(net, context, str(Path(folder) / "net"))
    return net, str(Path(folder) / "net")


class Watcher:
    """Drives by a fixed script and keeps what the student saw."""

    def __init__(self, script):
        self.script, self.views, self.scores = script, [], []

    def attach(self, course, movers):
        self.movers = movers

    def step(self, planner, view, choice, start, physical, destination, now):
        self.views.append(dict(view, start=start, heading=planner.heading, planner=id(planner)))
        return self.script[(len(self.views) - 1) % len(self.script)]


def fly(watcher, model=None, seconds=20., start=(34., 50., 2.8)):
    student.StudentPlanner.recorder = watcher
    try:
        return fly_course.fly(COURSE, start, (34., 143.5, 2.8), "student", 1.4,
                              fly_course.planner_params("student", model), limit=seconds)
    finally:
        student.StudentPlanner.recorder = None


class StudentTests(unittest.TestCase):
    def test_memory_and_networks_match_training(self):
        """Flown step by step, through waits and stops, the exported networks score as the trained one does at once."""
        import torch
        for context in (student.CONTEXT, 1):
            with tempfile.TemporaryDirectory() as folder:
                net, path = networks(context, folder)
                flown, call = [], student.Policy.__call__
                student.Policy.__call__ = lambda self, view: flown.append(call(self, view)) or flown[-1]
                try:
                    watcher = Watcher([2, 3, 6, 5, 6, 2, 1, 7])  # turns, flight and waits
                    fly(watcher, path)
                finally:
                    student.Policy.__call__ = call
            views = watcher.views
            self.assertGreater(len(views), student.CONTEXT + 20)
            self.assertEqual(len({v["planner"] for v in views}), 1)
            image = torch.from_numpy(np.stack([student.unpack(v["masks"], v["velocities"]) for v in views]))
            vector = torch.from_numpy(np.stack([v["vector"] for v in views]))
            with torch.no_grad():
                tokens = net.step(image, vector)
                for t in (0, 1, 5, student.CONTEXT - 1, len(views) - 1):
                    low = max(0, t + 1 - student.CONTEXT)
                    whole = net.head(tokens[None, low:t + 1], torch.ones(1, t + 1 - low))[0, -1].numpy()
                    np.testing.assert_allclose(flown[t], whole, atol=2e-3)

    def test_history_is_all_that_differs(self):
        """The version without history ignores earlier steps; the transformer does not; neither sees later ones."""
        import torch
        rng, seen = torch.Generator().manual_seed(0), torch.ones(1, 20)
        x = torch.randn(1, 20, train_student.GRID["width"], generator=rng)
        early, late = x.clone(), x.clone()
        early[:, 3], late[:, 15] = 0., 0.
        sizes = []
        for context in (student.CONTEXT, 1):
            torch.manual_seed(0)
            net = train_student.build(context).eval()
            sizes.append(sum(p.numel() for p in net.parameters()))
            with torch.no_grad():
                a, b, c = (net.head(v, seen)[0, 10] for v in (x, early, late))
            self.assertEqual(bool((a - b).abs().max() > 1e-6), context > 1)
            self.assertLess(float((a - c).abs().max()), 1e-6)
        self.assertEqual(*sizes)

    def test_picture_shows_what_is_there(self):
        """The packed picture keeps the walls, and a passing truck's cells carry its velocity."""
        from drone_sorting.mapping.occupancy_projection import project_loaded_grid
        kept, original = [], ppo_history.picture

        def picture(evidence, altitude, envelope):
            packed = original(evidence, altitude, envelope)
            kept.append((student.unpack(*packed), project_loaded_grid(evidence, altitude, envelope)))
            return packed
        ppo_history.picture = picture
        try:
            fly(train_student.Recorder(1, True), seconds=80.)  # the teacher goes round truck 1 and launches truck 2
        finally:
            ppo_history.picture = original
        moving = 0
        for small, full in kept:
            np.testing.assert_array_equal(small[0], full[0])
            np.testing.assert_array_equal(small[1], full[1])
            solid = full[0] > 0
            np.testing.assert_allclose(small[2:] * 2.5, full[2:4] * solid, atol=1e-5)
            moving += bool(small[2:].any())
        self.assertGreater(moving, 5)

    def test_teacher_labels_do_not_change_the_flight(self):
        """The teacher only watches: with it labelling or not, the same script flies the same path."""
        class Labelled(train_student.Recorder):
            def step(self, planner, view, choice, *where):
                super().step(planner, view, 2, *where)
                return script[(len(self.rows) - 1) % len(script)]
        script = [2, 3, 2, 1, 6]
        plain, labelled = fly(Watcher(script), seconds=12.), fly(Labelled(0, False), seconds=12.)
        self.assertEqual(plain["path"], labelled["path"])


if __name__ == "__main__":
    unittest.main()
