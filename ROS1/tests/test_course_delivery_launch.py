"""Resolve real launch graphs without starting ROS or taking control of Unity."""

import unittest
from pathlib import Path
from unittest.mock import patch

try:
    import roslaunch
    import roslaunch.substitution_args
    import rospkg
except ImportError:
    roslaunch = None


ROOT = Path(__file__).resolve().parents[2]


@unittest.skipIf(roslaunch is None, "Requires ROS Noetic launch packages")
class CourseDeliveryLaunchTests(unittest.TestCase):
    def test_physics_bench_can_omit_only_its_default_intent_source(self):
        baseline = self.resolve('physics_demo.launch')
        checked = self.resolve('physics_demo.launch', ['start_intent:=false'])
        self.assertCountEqual([node.name for node in baseline.nodes],
                              ['unity_endpoint', 'motion_controller', 'physics_demo'])
        self.assertCountEqual([node.name for node in checked.nodes],
                              ['unity_endpoint', 'motion_controller'])
        self.assertEqual(checked.params['/motion_controller/flight_profile'].value, 'physics_bench')

    def test_physics_sensing_workload_has_one_endpoint_and_no_package_mission(self):
        checked = self.resolve('physics_demo.launch', ['start_intent:=false', 'sensing_workload:=true'])
        self.assertCountEqual([node.name for node in checked.nodes],
                              ['unity_endpoint', 'motion_controller', 'depth_mapping', 'package_perception'])
        self.assertEqual(checked.params['/motion_controller/flight_profile'].value, 'physics_bench')
        standalone = self.resolve('fixed_sensor_benchmark.launch')
        self.assertCountEqual([node.name for node in standalone.nodes],
                              ['unity_endpoint', 'depth_mapping', 'package_perception'])

    def test_dashboard_is_optional_nonfatal_and_does_not_change_movement_parameters(self):
        for launch in ('course_delivery.launch', 'navigation_demo.launch'):
            with self.subTest(launch=launch):
                baseline = self.resolve(launch)
                enabled = self.resolve(launch, ['dashboard:=true'])
                self.assertCountEqual([node.name for node in enabled.nodes],
                                      [node.name for node in baseline.nodes] + ['course_dashboard'])
                dashboard = next(node for node in enabled.nodes if node.name == 'course_dashboard')
                self.assertFalse(dashboard.required)
                for name, parameter in baseline.params.items():
                    self.assertEqual(enabled.params[name].value, parameter.value)

    def test_standalone_dashboard_launch_has_no_flight_nodes(self):
        self.assertEqual([node.name for node in self.resolve('dashboard.launch').nodes], ['course_dashboard'])

    def resolve(self, launch, arguments=None):
        package_paths = [str(ROOT / 'ROS1/package'), str(ROOT / 'ROS1/build/ROS-TCP-Endpoint'),
                         '/opt/ros/noetic/share']
        with patch.object(roslaunch.substitution_args, '_rospack', rospkg.RosPack(package_paths)):
            config = roslaunch.ROSLaunchConfig()
            roslaunch.XmlLoader().load(str(ROOT / 'ROS1/package/launch' / launch), config,
                                       argv=arguments or [], verbose=False)
        return config

    def test_combined_graph_has_one_mission_controller_endpoint_and_mapper(self):
        config = self.resolve('course_delivery.launch')
        names = [node.name for node in config.nodes]
        self.assertCountEqual(names, ['unity_endpoint', 'depth_mapping', 'package_perception',
                                     'camera_pickup', 'motion_controller'])
        values = {name: parameter.value for name, parameter in config.params.items()}
        self.assertTrue(values['/camera_pickup/require_delivery_confirmation'])
        self.assertFalse(values['/camera_pickup/stop_after_pickup'])
        self.assertFalse(values['/camera_pickup/navigate_after_pickup'])
        self.assertEqual(values['/motion_controller/avoidance_mode'], 'depth')
        self.assertTrue(values['/motion_controller/use_movement_requests'])
        self.assertTrue(values['/motion_controller/depth_smooth_trajectory_enabled'])
        self.assertEqual(values['/motion_controller/update_rate'], 50)
        self.assertEqual(values['/motion_controller/maximum_command_lead'], .25)
        for speed in ('access_speed', 'carry_speed', 'approach_speed', 'descent_speed', 'lift_speed', 'lowering_speed'):
            self.assertLessEqual(values['/camera_pickup/' + speed], values['/motion_controller/speed'])
        for flag in ('volume_scan', 'planner_allow_vertical', 'clear_range_evidence', 'select_local_goals'):
            self.assertTrue(values['/depth_mapping/' + flag])
        self.assertEqual(values['/depth_mapping/update_rate'], 8)
        self.assertEqual(values['/depth_mapping/maximum_age'], 6)

    def test_legacy_graphs_and_endpoint_defaults_remain_separate(self):
        for launch, names in (
                ('demo.launch', ['unity_endpoint', 'package_perception', 'camera_pickup', 'motion_controller']),
                ('navigation_demo.launch', ['unity_endpoint', 'depth_mapping', 'motion_controller', 'navigation_demo']),
                ('perception.launch', ['unity_endpoint', 'package_perception']),
                ('depth_mapping.launch', ['unity_endpoint', 'depth_mapping'])):
            with self.subTest(launch=launch):
                self.assertCountEqual([node.name for node in self.resolve(launch).nodes], names)
        for launch in ('demo.launch', 'perception.launch', 'depth_mapping.launch'):
            with self.subTest(endpoint_disabled=launch):
                self.assertNotIn('unity_endpoint', [node.name for node in self.resolve(
                    launch, ['start_endpoint:=false']).nodes])

    def test_avoidance_selection_keeps_mission_settings_and_one_endpoint(self):
        baseline = self.resolve('course_delivery.launch')
        for mode in ('depth', 'heuristic'):
            for dashboard in (False, True):
                with self.subTest(mode=mode, dashboard=dashboard):
                    config = self.resolve('course_delivery.launch', [
                        'avoidance:=' + mode, 'dashboard:=' + str(dashboard).lower()])
                    names = ['unity_endpoint', 'package_perception', 'camera_pickup', 'motion_controller']
                    if mode == 'depth':
                        names.append('depth_mapping')
                    if dashboard:
                        names.append('course_dashboard')
                    self.assertCountEqual([node.name for node in config.nodes], names)
                    for name, parameter in baseline.params.items():
                        if name.startswith('/camera_pickup/') and not name.endswith('/avoidance_mode'):
                            self.assertEqual(config.params[name].value, parameter.value)
                    values = {name: parameter.value for name, parameter in config.params.items()}
                    self.assertEqual(values['/motion_controller/avoidance_mode'], mode)
                    self.assertEqual(values['/camera_pickup/avoidance_mode'], mode)
                    self.assertEqual(values['/motion_controller/require_course_feedback'], mode == 'heuristic')
                    self.assertEqual(values['/motion_controller/obstacle_timeout'], .5 if mode == 'heuristic' else 0.)
        explicit = self.resolve('course_delivery.launch', ['avoidance:=depth'])
        self.assertEqual({name: param.value for name, param in baseline.params.items()},
                         {name: param.value for name, param in explicit.params.items()})

    def test_invalid_avoidance_is_rejected_by_direct_launch(self):
        with self.assertRaises(roslaunch.XmlParseException):
            self.resolve('course_delivery.launch', ['avoidance:=unknown'])
