"""Bench parameters fail before publication; valid requests expire to HOLD."""

import importlib.util
import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

try:
    import rospy
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, "Requires sourced ROS Noetic")
class PhysicsDemoTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "package/nodes/physics_demo.py"
        spec = importlib.util.spec_from_file_location("physics_demo_under_test", path)
        self.node = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.node)
        self.parameters = {}
        self.publisher = Mock()
        replacements = (
            (self.node.rospy, "init_node", Mock()),
            (self.node.rospy, "get_param", lambda name, default: self.parameters.get(name, default)),
            (self.node.rospy, "Publisher", Mock(return_value=self.publisher)),
            (self.node.rospy, "is_shutdown", Mock(side_effect=[False, True])),
            (self.node.time, "time", Mock(return_value=100.0)),
            (self.node.time, "monotonic", Mock(side_effect=[0.0, 0.0])),
            (self.node.time, "sleep", Mock()),
        )
        for owner, name, replacement in replacements:
            patcher = patch.object(owner, name, replacement)
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_defaults_publish_valid_hold_request(self):
        self.node.main()
        data = json.loads(self.publisher.publish.call_args[0][0].data)
        self.assertEqual(data["mode"], "HOLD")
        self.assertEqual(data["target"], dict(x=-200, y=-200, z=10))
        self.assertEqual(data["heading"], dict(x=0, y=-1, z=0))
        self.assertEqual(data["issued_utc_s"], 100)

    def test_integer_and_float_parameters_preserve_ros_coordinate_order(self):
        self.parameters = {"~mode": "VELOCITY", "~target": [1, 2.5, 3],
                           "~velocity": [.5, 0, 0], "~heading": [0, -1, 0],
                           "~duration": 1.5}
        self.node.main()
        data = json.loads(self.publisher.publish.call_args[0][0].data)
        self.assertEqual(data["target"], dict(x=1, y=2.5, z=3))
        self.assertEqual(data["velocity"], dict(x=.5, y=0, z=0))

    def assert_invalid_parameters(self, cases):
        for parameters in cases:
            with self.subTest(parameters=parameters):
                self.parameters = parameters
                self.node.rospy.Publisher.reset_mock()
                with self.assertRaises(ValueError):
                    self.node.main()
                self.node.rospy.Publisher.assert_not_called()
        self.publisher.publish.assert_not_called()

    def test_duration_rejects_wrong_types_nonfinite_and_out_of_range(self):
        values = [True, False, "1", None, [], {}, 0, -1, 30.001,
                  float("nan"), float("inf"), -float("inf"), 10**400]
        self.assert_invalid_parameters([{"~duration": value} for value in values])

    def test_vectors_require_three_finite_numeric_coordinates(self):
        values = [None, {}, "123", (1, 2, 3), [], [1, 2], [1, 2, 3, 4],
                  [True, 0, 0], ["1", 0, 0], [None, 0, 0],
                  [float("nan"), 0, 0], [float("inf"), 0, 0], [10**400, 0, 0]]
        self.assert_invalid_parameters([
            {name: value} for name in ("~target", "~velocity", "~heading")
            for value in values
        ])

    def test_complete_protocol_validation_precedes_publisher_creation(self):
        self.assert_invalid_parameters([
            {"~mode": "INVALID"}, {"~mode": True},
            {"~velocity": [2.01, 0, 0]}, {"~velocity": [0, 0, .51]},
            {"~heading": [0, 0, 0]}, {"~heading": [0, 0, 1]},
        ])

    def test_duration_upper_boundary_and_hold_transition(self):
        self.parameters = {"~mode": "VELOCITY", "~velocity": [.5, 0, 0], "~duration": 30}
        self.node.rospy.is_shutdown.side_effect = [False, False, False, True]
        self.node.time.monotonic.side_effect = [0.0, 0.0, 30.0, 30.001]
        self.node.main()
        modes = [json.loads(call[0][0].data)["mode"]
                 for call in self.publisher.publish.call_args_list]
        self.assertEqual(modes, ["VELOCITY", "VELOCITY", "HOLD"])


if __name__ == "__main__":
    unittest.main()
