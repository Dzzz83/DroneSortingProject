"""Bench readiness, dwell clocks and stopping preserve the acceptance contract."""

import importlib.util
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

try:
    import rospy
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, "Requires sourced ROS Noetic")
class BenchCheckTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "tools/check_physics_bench.py"
        spec = importlib.util.spec_from_file_location("bench_check_under_test", path)
        self.tool = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.tool)

    def run_failed_check(self, output, owns_bench=True, stop_error=None):
        checker = Mock(owns_bench=owns_bench, results=[])
        checker.run.side_effect = RuntimeError("yaw did not settle")

        def stop():
            self.assertFalse((output / "ros-checks.done").exists())
            if stop_error:
                raise RuntimeError(stop_error)

        checker.hold.side_effect = stop
        with patch.object(self.tool, "BenchCheck", return_value=checker), \
                patch.object(self.tool.rospy, "init_node"), \
                patch("sys.argv", ["check", "--output", str(output)]):
            with self.assertRaisesRegex(RuntimeError, "yaw did not settle"):
                self.tool.main()
        checker.close.assert_called_once()
        self.assertTrue((output / "ros-checks.done").exists())
        result = json.loads((output / "ros-checks.json").read_text())
        self.assertFalse(result["passed"])
        self.assertEqual(result["error"], "yaw did not settle")
        return checker, result

    def test_failed_check_awaits_hold_before_signalling_completion(self):
        with tempfile.TemporaryDirectory() as directory:
            checker, result = self.run_failed_check(Path(directory))
        checker.hold.assert_called_once()
        self.assertEqual(result["failure_shutdown"], "measured HOLD")

    def test_failed_stop_preserves_original_failure_and_records_stop_error(self):
        with tempfile.TemporaryDirectory() as directory:
            _, result = self.run_failed_check(Path(directory), stop_error="stale feedback")
        self.assertEqual(result["failure_shutdown_error"], "stale feedback")

    def test_unverified_graph_does_not_publish_cleanup_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            checker, result = self.run_failed_check(Path(directory), owns_bench=False)
        checker.hold.assert_not_called()
        self.assertNotIn("failure_shutdown", result)

    def test_readiness_timeout_does_not_start_the_motion_checks(self):
        with tempfile.TemporaryDirectory() as directory:
            checker = self.tool.BenchCheck.__new__(self.tool.BenchCheck)
            checker.output = Path(directory)
            checker.lock = threading.Lock()
            checker.state = None
            checker.graph_check = Mock()
            checker.hold = Mock()
            with patch.object(self.tool.rospy, "is_shutdown", return_value=False), \
                    patch.object(self.tool.time, "monotonic", side_effect=[0, 91]):
                with self.assertRaisesRegex(RuntimeError, "observer readiness"):
                    checker.run()
            checker.graph_check.assert_not_called()
            checker.hold.assert_not_called()

    def test_readiness_honors_ros_shutdown_before_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            checker = self.tool.BenchCheck.__new__(self.tool.BenchCheck)
            checker.output = Path(directory)
            checker.graph_check = Mock()
            checker.hold = Mock()
            with patch.object(self.tool.rospy, "is_shutdown", return_value=True):
                with self.assertRaisesRegex(RuntimeError, "ROS shutdown"):
                    checker.run()
            checker.graph_check.assert_not_called()
            checker.hold.assert_not_called()

    def test_position_and_yaw_dwell_use_simulation_time_with_wall_deadlines(self):
        class CheckedDwell(Exception):
            pass

        with tempfile.TemporaryDirectory() as directory:
            checker = self.tool.BenchCheck.__new__(self.tool.BenchCheck)
            checker.output = Path(directory)
            (checker.output / "unity-ready").write_text("fixture")
            checker.lock = threading.Lock()
            base = dict(unity_session_id="fixture", stamp_utc_s=100,
                        simulation_time_s=0, position=dict(x=-200, y=-200, z=10))
            checker.state = base
            checker.graph_check = Mock()
            checker.hold = Mock()
            checker.sample = Mock(return_value=base)
            checked = []

            def verify_dwell(name, predicate, timeout):
                if name == "20 simulated seconds hover":
                    return base
                checked.append(name)
                self.assertEqual(timeout, 20 if name == "5 m position step" else 5)
                candidate = dict(base, position=dict(zip("xyz", checker.target)),
                    linear_velocity=dict(x=0, y=0, z=0), angular_velocity=dict(x=0, y=0, z=0),
                    orientation=dict(x=0, y=0, z=0, w=1))
                simulated_start = 10 if name == "5 m position step" else 20
                for simulation_delta, wall_now, expected in [(0, 100, False), (.2, 110, False), (.5, 110.1, True)]:
                    candidate["simulation_time_s"] = simulated_start + simulation_delta
                    wall_clock.return_value = wall_now
                    self.assertEqual(predicate(candidate), expected)
                if name == "90 degree settled physical yaw":
                    raise CheckedDwell()
                return candidate

            checker.wait = Mock(side_effect=verify_dwell)
            with patch.object(self.tool.time, "time", return_value=100), \
                    patch.object(self.tool.time, "monotonic", return_value=100) as wall_clock, \
                    patch.object(self.tool.rospy, "is_shutdown", return_value=False):
                with self.assertRaises(CheckedDwell):
                    checker.run()
            self.assertEqual(checked, ["5 m position step", "90 degree settled physical yaw"])


if __name__ == "__main__":
    unittest.main()
