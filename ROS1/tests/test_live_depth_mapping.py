"""Focused ROS adapter checks without a master or Unity."""
import json
import math
import struct
import threading
import unittest
from unittest.mock import Mock, patch

try:
    import rospy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Float32, Header, String
    from drone_sorting.mapping.live_mapping import DepthMappingNode
    from drone_sorting.interfaces import ros_topics as topics
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, "Requires ROS Noetic message packages")
class LiveMappingTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.publishers = {}
        def publisher(topic, *args, **kwargs):
            self.publishers[topic] = Mock()
            return self.publishers[topic]
        for name, replacement in [('Publisher',publisher),('Subscriber',Mock()),('Timer',Mock()),
                                  ('on_shutdown',Mock()),('get_time',lambda:self.now),
                                  ('get_param',lambda name,default:1 if name=='~pixel_stride' else default)]:
            context = patch.object(rospy,name,replacement)
            context.start()
            self.addCleanup(context.stop)
        clock = patch.object(rospy.Time,'now',side_effect=lambda:rospy.Time.from_sec(self.now))
        clock.start()
        self.addCleanup(clock.stop)
        self.node = DepthMappingNode()
        self.node.receive_range(Float32(15))

    def messages(self, stamp=100):
        stamp = rospy.Time.from_sec(stamp)
        depth = Image(header=Header(seq=1,stamp=stamp,frame_id='forward_camera_optical'),
                      width=3,height=3,encoding='32FC1',step=12,
                      data=struct.pack('<9f',*([3.]*9)))
        info = CameraInfo(header=Header(seq=17,stamp=stamp,frame_id='forward_camera_optical'),
                          width=3,height=3,distortion_model='plumb_bob',D=[0]*5,K=[2,0,1,0,2,1,0,0,1])
        camera = PoseStamped(header=Header(seq=22,stamp=stamp,frame_id='warehouse'))
        camera.pose.position.x,camera.pose.position.y,camera.pose.position.z=34,50,2.5
        camera.pose.orientation.x,camera.pose.orientation.w=-math.sqrt(.5),math.sqrt(.5)
        drone = PoseStamped(header=Header(seq=3,stamp=stamp,frame_id='warehouse'))
        drone.pose.position.x,drone.pose.position.y,drone.pose.position.z=34,50,3
        drone.pose.orientation.w=1
        return depth,info,camera,drone

    def status(self):
        return json.loads(self.publishers[topics.LOCAL_MAP_STATUS].publish.call_args[0][0].data)

    def accept(self, stamp=100):
        self.node.receive_bundle(*self.messages(stamp))
        self.node.process_once(self.now)

    def test_exact_stamp_sync_ignores_independent_topic_sequence_counters(self):
        messages=self.messages()
        for index in (3,0,2):self.node.subscribers[index].signalMessage(messages[index])
        self.assertIsNone(self.node.pending)
        unmatched=self.messages(99)[1]
        self.node.subscribers[1].signalMessage(unmatched)
        self.assertIsNone(self.node.pending)
        self.node.subscribers[1].signalMessage(messages[1])
        self.node.process_once(self.now)
        self.assertEqual(self.status()['accepted'],1)
        self.assertEqual(self.status()['state'],'ACTIVE')
        for topic in (topics.COMMAND_POSITION,topics.TARGET_POSITION,topics.PACKAGE_ACTION):
            self.assertNotIn(topic,self.publishers)
        self.assertEqual(self.publishers[topics.LOCAL_MAP_OCCUPIED].publish.call_args[0][0].header.frame_id,'warehouse')

    def test_newest_pending_bundle_replaces_backlog(self):
        self.node.receive_bundle(*self.messages(99.9))
        self.node.receive_bundle(*self.messages(100))
        self.node.process_once(100)
        self.assertEqual(self.node.last_stamp,100)
        self.assertEqual(self.status()['superseded'],1)
        self.assertEqual(self.status()['accepted'],1)
        self.assertFalse(self.node.pending_ready.is_set())

    def test_next_view_is_requested_after_planning_not_during_it(self):
        self.node.volume_scan = True
        events = []
        self.node.heading_publisher.publish.side_effect = lambda _: events.append('next_view')
        with patch.object(self.node, 'publish', side_effect=lambda *args: events.append('plan')):
            self.node.receive_bundle(*self.messages())
            self.assertTrue(self.node.pending_ready.is_set())
            self.node.process_once(100)
        self.assertEqual(events, ['plan', 'next_view'])

    def test_old_view_captured_during_planning_cannot_wake_next_integration(self):
        self.node.volume_scan = True
        self.node.receive_bundle(*self.messages())
        def finish_plan(*args):
            self.now = 100.2
        with patch.object(self.node, 'publish', side_effect=finish_plan):
            self.node.process_once()
        self.node.receive_bundle(*self.messages(100.1))
        self.assertIsNone(self.node.pending)
        self.assertFalse(self.node.pending_ready.is_set())
        self.node.receive_bundle(*self.messages(100.3))
        self.assertTrue(self.node.pending_ready.is_set())

    def test_waiting_for_next_view_does_not_replan_fresh_old_data_but_still_expires(self):
        self.node.volume_scan = True
        self.accept()
        with patch.object(self.node, 'publish', wraps=self.node.publish) as publish:
            self.node.process_once(100.1)
            publish.assert_not_called()
            self.node.process_once(100.6)
            self.assertEqual(self.status()['reason'], 'stale_observation')

    def test_corner_mount_is_accepted_and_arbitrary_sensor_offsets_are_rejected(self):
        messages = self.messages()
        messages[2].pose.position.x -= 1.25
        messages[2].pose.position.y -= 1.25
        self.node.receive_bundle(*messages)
        self.node.process_once(100)
        self.assertEqual(self.status()['accepted'], 1)
        messages = self.messages(100.1)
        messages[2].pose.position.x += .5
        self.node.receive_bundle(*messages)
        self.node.process_once(100.1)
        self.assertEqual(self.status()['reason'], 'unexpected_camera_mount')

    def test_self_geometry_uses_acquired_root_pose_only_while_attached(self):
        self.node.carried_package_box = [-.3, .3, -.3, .3, -1.25, -.65]
        with patch.object(self.node.map, 'integrate', wraps=self.node.map.integrate) as integrate:
            self.accept()
            self.assertIsNone(integrate.call_args.kwargs['attached_bounds'])
            self.node.receive_course(String('{"reset_sequence":0,"package_attached":true}'))
            self.now = 100.1
            self.accept(100.1)
            self.assertEqual(integrate.call_args.kwargs['attached_bounds'], (33.7,34.3,49.7,50.3,1.75,2.35))
            self.node.receive_course(String('{"reset_sequence":0,"package_attached":false}'))
            self.now = 100.2
            self.accept(100.2)
            self.assertIsNone(integrate.call_args.kwargs['attached_bounds'])

    def test_self_geometry_rejects_invalid_or_outside_envelope_bounds(self):
        for box in ([], [0]*5, [0]*6, [-.3,.3,-.3,.3,float('nan'),-.65],
                    [-2,2,-.3,.3,-1.25,-.65]):
            params = {'~planner_envelope': [1.55,1.55,1.26,.772],
                      '~planner_carried_envelope': [1.55,1.55,1.51,.772],
                      '~carried_package_box': box}
            with self.subTest(box=box), patch.object(
                    rospy, 'get_param', side_effect=lambda name, default: params.get(name, default)):
                with self.assertRaises(ValueError):
                    DepthMappingNode()

    def test_camera_callback_does_not_wait_for_the_map_worker_lock(self):
        received = threading.Event()
        messages = self.messages()
        def receive():
            self.node.receive_bundle(*messages)
            received.set()
        worker = threading.Thread(target=receive)
        try:
            with self.node.lock:
                worker.start()
                self.assertTrue(received.wait(.5), 'Camera receipt waited for mapping/planning')
                self.assertIs(self.node.pending[0], messages[0])
        finally:
            worker.join(timeout=1)

    def test_live_clock_is_checked_again_after_slow_integration(self):
        integrate = self.node.map.integrate
        def slow_integration(observation, now, attached_bounds=None):
            integrate(observation, now, attached_bounds=attached_bounds)
            self.now = 103.
        self.node.receive_bundle(*self.messages())
        with patch.object(self.node.map, 'integrate', side_effect=slow_integration):
            self.node.process_once()
        self.assertEqual(self.node.last_stamp, 100.)
        self.assertEqual(self.status()['stamp'], 103.)
        self.assertEqual(self.status()['reason'], 'stale_observation')
        self.assertEqual(self.status()['free_cells'], 0)
        plan_status = json.loads(self.publishers[topics.LOCAL_PLAN_STATUS].publish.call_args[0][0].data)
        self.assertEqual(plan_status['stamp'], 103.)
        self.assertEqual(plan_status['observation_stamp'], 100.)

    def test_volume_scan_advances_only_after_the_requested_view_arrives(self):
        self.node.volume_scan = True
        self.accept(100)
        self.assertEqual(self.node.scan_index, 1)
        heading = self.publishers[topics.FORWARD_CAMERA_HEADING].publish.call_args[0][0]
        self.assertEqual((heading.x, heading.y, heading.z), (1, 0, 0))
        self.now = 100.1
        self.accept(100.1)  # Still looking +Y, not the requested +X.
        self.assertEqual(self.node.scan_index, 1)

    def test_malformed_observations_do_not_refresh_accepted_age(self):
        for issue in ('layout','calibration','pose','stamp','optical_frame','root_rotation'):
            with self.subTest(issue=issue):
                self.node.map.reset();self.node.last_stamp=None
                self.accept()
                messages=self.messages(100.1)
                depth,info,camera,drone=messages
                if issue=='layout':depth.data=b''
                if issue=='calibration':info.K=[0]*9
                if issue=='pose':camera.pose.orientation.w=4
                if issue=='stamp':drone.header.stamp=rospy.Time(99)
                if issue=='optical_frame':depth.header.frame_id='package_camera_optical'
                if issue=='root_rotation':drone.pose.orientation.w=float('nan')
                self.node.receive_bundle(*messages)
                self.node.process_once(100.1)
                self.assertEqual(self.node.last_stamp,100)
                self.assertEqual(self.status()['state'],'WAITING')

    def test_stale_stream_expires_clouds_without_new_callbacks(self):
        self.accept()
        self.node.process_once(100.6)
        self.assertEqual(self.status()['reason'],'stale_observation')
        self.assertGreater(self.status()['occupied_cells'],0)
        self.node.process_once(102.1)
        self.assertEqual(self.status()['occupied_cells'],0)
        self.assertEqual(self.status()['free_cells'],0)
        self.assertEqual(self.publishers[topics.LOCAL_MAP_OCCUPIED].publish.call_args[0][0].width,0)

    def test_course_reset_clears_pending_map_and_rejects_earlier_acquisitions(self):
        self.node.receive_course(String('{"reset_sequence":0}'))
        self.accept()
        self.node.receive_bundle(*self.messages(100.1))
        self.now=100.2
        self.node.receive_course(String('{"reset_sequence":1,"package_position":{"x":999}}'))
        self.node.process_once(self.now)
        self.assertEqual(self.node.map.snapshot(self.now),[])
        self.node.receive_bundle(*self.messages(100.1))
        self.node.process_once(self.now)
        self.assertEqual(self.status()['reason'],'observation_precedes_reset')
        self.now=100.3
        self.accept(100.3)
        self.assertEqual(self.status()['state'],'ACTIVE')
        self.assertEqual(self.status()['reset_sequence'],1)

    def test_stream_gap_discards_old_trial_history_on_recovery(self):
        self.accept()
        old_point=(34,53,2.5)
        self.assertEqual(self.node.map.state_at(old_point,100),'occupied')
        messages=self.messages(101)
        messages[2].pose.orientation.x=0
        messages[2].pose.orientation.w=1
        self.node.receive_bundle(*messages)
        self.node.process_once(101)
        self.assertEqual(self.node.map.state_at(old_point,101),'unknown')

    def test_volume_scan_keeps_unexpired_views_across_a_short_transport_gap(self):
        self.node.volume_scan = True
        self.accept()
        self.now = 100.7
        messages = self.messages(100.7)
        messages[2].pose.orientation.x = 0
        messages[2].pose.orientation.w = 1
        self.node.receive_bundle(*messages)
        self.node.process_once(self.now)
        self.assertEqual(self.node.map.state_at((34,53,2.5),self.now), 'occupied')

    def test_capture_sequence_restart_discards_previous_session_views(self):
        self.node.volume_scan = True
        self.accept()
        self.now = 100.1
        messages = self.messages(100.1)
        messages[0].header.seq = 0
        messages[2].pose.orientation.x = 0
        messages[2].pose.orientation.w = 1
        self.node.receive_bundle(*messages)
        self.node.process_once(self.now)
        self.assertEqual(self.node.map.state_at((34,53,2.5),self.now), 'unknown')

    def test_range_declaration_and_acquisition_age_are_required(self):
        self.node.receive_range(Float32(10))
        self.accept()
        self.assertEqual(self.status()['accepted'],0)
        self.node.receive_range(Float32(15))
        self.node.receive_bundle(*self.messages(99))
        self.node.process_once(100)
        self.assertEqual(self.status()['reason'],'stale_or_future_observation')

    def test_startup_retries_and_shutdown_release_camera(self):
        self.node.request_camera()
        self.assertTrue(self.publishers[topics.FORWARD_CAMERA_ENABLED].publish.call_args[0][0].data)
        self.node.shutdown()
        self.assertFalse(self.publishers[topics.FORWARD_CAMERA_ENABLED].publish.call_args[0][0].data)
        self.node.request_timer.shutdown.assert_called_once()
        count=self.publishers[topics.FORWARD_CAMERA_ENABLED].publish.call_count
        self.node.request_camera()
        self.assertEqual(self.publishers[topics.FORWARD_CAMERA_ENABLED].publish.call_count,count)

@unittest.skipIf(rospy is None, 'Requires ROS Noetic message packages')
class CoordinatedScanTests(unittest.TestCase):
    setUp = LiveMappingTests.setUp
    messages = LiveMappingTests.messages
    status = LiveMappingTests.status
    def coordinated_node(self):
        params = {'~volume_scan': True, '~coordinated_scan': True}
        with patch.object(rospy, 'get_param', side_effect=lambda name, default: params.get(name, default)):
            node = DepthMappingNode()
        node.receive_range(Float32(15))
        node.receive_course(String('{"reset_sequence":0}'))
        return node

    def view_messages(self, request, stamp):
        from drone_sorting.interfaces.depth_scan import DepthViewCapture
        depth, info, camera, drone = self.messages(stamp)
        image = [float('nan')]*81
        offset = request.pixel_offset
        image[offset*9+offset] = 3.
        depth.width = depth.height = info.width = info.height = 9
        depth.step = 36
        depth.data = struct.pack('<81f', *image)
        info.K = [4,0,4,0,4,4,0,0,1]
        half = math.sqrt(.5)
        rotations = ((-half,0,0,half), (0,half,0,half), (half,0,0,half),
                     (0,-half,0,half), (0,0,0,1), (1,0,0,0))
        q = camera.pose.orientation
        q.x,q.y,q.z,q.w = rotations[request.view_index%6]
        if (request.view_index//6)%2:
            x,y,z = request.direction
            offset = (1.25,0,0) if z else (-1.25*(y+x),1.25*(x-y),0)
            camera.pose.position.x += offset[0]
            camera.pose.position.y += offset[1]
        metadata = dict(request=json.loads(request.encode()), capture_sequence=depth.header.seq,
                        seconds=depth.header.stamp.secs, nanoseconds=depth.header.stamp.nsecs)
        return depth,info,camera,drone,DepthViewCapture.decode(json.dumps(metadata))

    def test_disposable_captures_cannot_skip_any_of_the_24_views(self):
        node = self.coordinated_node()
        accepted_views = []
        for index in range(48):
            self.now = 100+index*.25
            request = node.view_request
            accepted_views.append(request.view_index)
            bundle = self.view_messages(request, self.now)
            node.receive_bundle(*bundle)
            def slow_plan(*args):
                # This capture advances a producer's image sequence, but has no
                # authority to advance the requested mount or grid.
                node.receive_bundle(*self.view_messages(request, self.now+.1))
                self.now += .2
            with patch.object(node, 'publish', side_effect=slow_plan):
                node.process_once()
            self.assertIsNone(node.pending)
            self.assertEqual(node.accepted, index+1)
        self.assertEqual(accepted_views, list(range(24))*2)

    def test_metadata_must_join_the_same_acquisition_despite_topic_arrival_order(self):
        node = self.coordinated_node()
        messages = self.view_messages(node.view_request, 100)
        messages[0].header.seq = 543  # ROS transport counters are independent.
        for index in (2,0,3): node.subscribers[index].signalMessage(messages[index])
        node.view_filter.signalMessage(self.view_messages(node.view_request, 99.9)[4])
        node.subscribers[1].signalMessage(messages[1])
        self.assertIsNone(node.pending)
        node.view_filter.signalMessage(messages[4])
        node.process_once(100)
        self.assertEqual(node.accepted, 1)

    def test_old_request_wrong_pose_and_wrong_grid_never_advance_the_scan(self):
        node = self.coordinated_node()
        old_request = node.view_request
        node.receive_bundle(*self.view_messages(old_request, 100))
        node.process_once(100)
        request = node.view_request
        for condition in ('old_request', 'mount', 'direction', 'grid'):
            self.now += .01
            messages = list(self.view_messages(request, self.now))
            if condition == 'old_request': messages = list(self.view_messages(old_request, self.now))
            if condition == 'mount': messages[2].pose.position.x += .1
            if condition == 'direction': messages[2].pose.orientation.w = 1
            if condition == 'grid': messages[0].data = struct.pack('<81f', *([3.]*81))
            node.receive_bundle(*messages)
            node.process_once(self.now)
            self.assertEqual(node.accepted, 1, condition)
            self.assertEqual(node.view_request, request, condition)

    def test_reset_invalidates_outstanding_view_and_missing_capture_expires(self):
        node = self.coordinated_node()
        previous = node.view_request
        node.receive_bundle(*self.view_messages(previous, 100))
        node.process_once(100)
        self.now = 100.1
        node.receive_course(String('{"reset_sequence":1}'))
        self.assertNotEqual(previous.session, node.view_request.session)
        node.receive_bundle(*self.view_messages(previous, 100.2))
        node.process_once(100.2)
        self.assertEqual(node.accepted, 1)
        node.receive_bundle(*self.view_messages(node.view_request, 100.3))
        node.process_once(100.3)
        node.process_once(100.9)
        self.assertEqual(node.problem, None)
        self.assertEqual(self.status()['reason'], 'stale_observation')

    def test_delayed_previous_view_cannot_revoke_fresh_evidence_or_extend_its_age(self):
        node = self.coordinated_node()
        previous = node.view_request
        node.receive_bundle(*self.view_messages(previous, 100))
        node.process_once(100)
        node.receive_bundle(*self.view_messages(previous, 100.1))
        self.assertIsNone(node.pending)
        with patch.object(node, 'publish', wraps=node.publish) as publish:
            node.process_once(100.1)
            publish.assert_not_called()
            node.process_once(100.6)
        self.assertEqual(node.last_stamp, 100)
        self.assertEqual(self.status()['reason'], 'stale_observation')

    def test_next_identified_view_can_arrive_during_planning_without_being_discarded(self):
        node = self.coordinated_node()
        node.receive_bundle(*self.view_messages(node.view_request, 100))
        def plan(*args):
            self.assertEqual(node.view_request.view_index, 1)
            node.receive_bundle(*self.view_messages(node.view_request, 100.05))
            self.now = 100.2
        with patch.object(node, 'publish', side_effect=plan): node.process_once()
        self.assertIsNotNone(node.pending)
        node.process_once(100.2)
        self.assertEqual(node.accepted, 2)
        self.assertAlmostEqual(node.last_stamp, 100.05, places=8)
        self.assertEqual(node.view_request.view_index, 2)
