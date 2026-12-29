"""The supported warehouse launch has one movement owner and optional observation."""
from pathlib import Path
import unittest
from unittest.mock import patch
import roslaunch
import roslaunch.substitution_args
import rospkg
ROOT = Path(__file__).resolve().parents[2]

class WarehouseLaunchTests(unittest.TestCase):

    def resolve(self, arguments=()):
        paths = [str(ROOT / 'ROS1/package'), str(ROOT / 'ROS1/build/ROS-TCP-Endpoint'), '/opt/ros/noetic/share']
        with patch.object(roslaunch.substitution_args, '_rospack', rospkg.RosPack(paths)):
            result = roslaunch.ROSLaunchConfig()
            roslaunch.XmlLoader().load(str(ROOT / 'ROS1/package/launch/warehouse.launch'), result, argv=list(arguments), verbose=False)
        return result

    def test_loaded_trial_starts_neither_camera_mapper_nor_detector(self):
        result = self.resolve()
        self.assertCountEqual([n.name for n in result.nodes], ['unity_endpoint', 'motion_controller'])
        self.assertTrue(result.params['/motion_controller/loaded_navigation'].value)
        self.assertEqual(result.params['/motion_controller/destination'].value, [34.0, 143.5, 2.8])

    def test_dashboard_is_optional_and_does_not_change_movement_settings(self):
        baseline = self.resolve()
        observed = self.resolve(['dashboard:=true'])
        self.assertCountEqual([n.name for n in observed.nodes], ['unity_endpoint', 'motion_controller', 'course_dashboard'])
        for key, value in baseline.params.items():
            self.assertEqual(observed.params[key].value, value.value)

    def test_algorithm_argument_selects_one_controller_with_shared_speed(self):
        for algorithm in ('astar', 'heuristic', 'dstar_lite', 'ppo', 'transformer'):
            defaults = self.resolve(['algorithm:=' + algorithm])
            self.assertEqual(defaults.params['/motion_controller/speed'].value, 2.)
            result = self.resolve(['algorithm:=' + algorithm, 'speed:=1.8'])
            self.assertEqual(result.params['/motion_controller/algorithm'].value, algorithm)
            self.assertEqual(result.params['/motion_controller/motion_profile'].value, 'dynamic')
            if algorithm == 'ppo':
                model = Path(result.params['/motion_controller/ppo/model'].value)
                self.assertTrue(model.is_file())
            self.assertEqual(result.params['/motion_controller/speed'].value, 1.8)
            self.assertCountEqual([n.name for n in result.nodes], ['unity_endpoint', 'motion_controller'])

    def test_ppo_defaults_to_traffic_model_and_supported_speed(self):
        result = self.resolve(['algorithm:=ppo', 'motion_profile:=constant'])
        self.assertEqual(result.params['/motion_controller/ppo_contract'].value, 'traffic_v1')
        self.assertEqual(result.params['/motion_controller/speed'].value, 1.6)
        model = Path(result.params['/motion_controller/ppo/model'].value)
        self.assertEqual(model.name, 'ppo_traffic.onnx')
        self.assertTrue(model.is_file())

    def test_ppo_approach_wait_is_explicit_and_preserves_speed_and_contract(self):
        baseline = self.resolve(['algorithm:=ppo'])
        enabled = self.resolve(['algorithm:=ppo', 'ppo_approach_wait:=true'])
        self.assertFalse(baseline.params['/motion_controller/ppo_approach_wait'].value)
        self.assertTrue(enabled.params['/motion_controller/ppo_approach_wait'].value)
        for key, value in baseline.params.items():
            if key != '/motion_controller/ppo_approach_wait':
                self.assertEqual(enabled.params[key].value, value.value)

    def test_transformer_uses_both_networks_and_supported_speed(self):
        result = self.resolve(['algorithm:=transformer', 'motion_profile:=constant'])
        self.assertEqual(result.params['/motion_controller/speed'].value, 1.4)
        model = result.params['/motion_controller/transformer/model'].value
        for part in ('_step.onnx', '_head.onnx'):
            self.assertTrue(Path(model + part).is_file(), model + part)

    def test_ppo_visual_defaults_false_and_preserves_movement_settings(self):
        baseline = self.resolve(['algorithm:=ppo'])
        self.assertFalse(baseline.params['/motion_controller/ppo_visual'].value)
        observed = self.resolve(['algorithm:=ppo', 'ppo_visual:=true'])
        self.assertTrue(observed.params['/motion_controller/ppo_visual'].value)
        self.assertCountEqual([n.name for n in observed.nodes], ['unity_endpoint', 'motion_controller'])
        for key, value in baseline.params.items():
            if key != '/motion_controller/ppo_visual':
                self.assertEqual(observed.params[key].value, value.value)
