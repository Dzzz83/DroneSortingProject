"""Fixed-mount geometry, honest return semantics and independently aged sources."""
import copy
import json
import math
import unittest
from unittest.mock import patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header, String

from drone_sorting.mapping.fixed_sensors import CaptureMetadata, decode_lidar, decode_package_depth
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.live_mapping import DepthMappingNode
import test_live_depth_mapping as legacy_tests


class FixedSensorTests(unittest.TestCase):
    @staticmethod
    def camera():
        stamp=rospy.Time(100)
        header=Header(stamp=stamp,frame_id='package_camera_optical')
        values=np.full((600,800),np.nan,dtype='<f4')
        values[300,400]=2.45/math.sin(math.radians(55))
        depth=Image(header=header,width=800,height=600,step=3200,encoding='32FC1',data=values.tobytes())
        focal=600/(2*math.tan(math.radians(55)))
        info=CameraInfo(header=header,width=800,height=600,distortion_model='plumb_bob',
            D=[0.]*5,K=[focal,0,399.5,0,focal,299.5,0,0,1])
        camera=PoseStamped(header=Header(stamp=stamp,frame_id='warehouse'))
        camera.pose.position.x,camera.pose.position.y,camera.pose.position.z=34,54.4,2.45
        camera.pose.orientation.x=math.cos(math.radians(17.5))
        camera.pose.orientation.w=-math.sin(math.radians(17.5))
        drone=PoseStamped(header=Header(stamp=stamp,frame_id='warehouse'))
        drone.pose.position.x,drone.pose.position.y,drone.pose.position.z=34,55,3
        drone.pose.orientation.z,drone.pose.orientation.w=-math.sqrt(.5),math.sqrt(.5)
        return depth,info,camera,drone

    def test_camera_observes_floor_using_calibrated_mount(self):
        observation=decode_package_depth(*self.camera(),100,.5)
        points,_,_=observation.sampled_rays(4)
        self.assertEqual(len(points),1)
        self.assertAlmostEqual(points[0,2],0,delta=.01)

    def test_selected_depth_preserves_rays_invalids_and_thin_surface(self):
        full = list(self.camera())
        pixels = np.full((600, 800), np.nan, dtype='<f4')
        pixels[0, 0] = .2
        pixels[300, 400] = 2.0
        pixels[596, 796] = 15.0
        pixels[100, 104] = .4  # Single measured obstacle pixel must survive selection.
        full[0].data = pixels.tobytes()
        selected = copy.deepcopy(full)
        selected[0].width, selected[0].height, selected[0].step = 200, 150, 800
        selected[0].data = pixels[::4, ::4].tobytes()
        selected[1].width, selected[1].height = 200, 150
        selected[1].K = [value/4 if index in (0,2,4,5) else value
                         for index, value in enumerate(selected[1].K)]
        geometry = dict(seconds=100, nanoseconds=0,
                        self_min=[dict(x=0, y=0, z=0)], self_max=[dict(x=.01, y=.01, z=.01)])
        original = decode_package_depth(*full, 100, .5, geometry).sampled_rays(4)
        reduced = decode_package_depth(*selected, 100, .5, geometry).sampled_rays(4)
        for expected, actual in zip(original, reduced):
            np.testing.assert_allclose(actual, expected)
        self.assertEqual(len(reduced[0]), 4)
        selected[1].K[2] = 99.5  # A centred resized lens is not calibrated pixel selection.
        with self.assertRaisesRegex(ValueError, 'lens'):
            decode_package_depth(*selected, 100, .5)

    def test_camera_self_return_is_not_an_obstacle_or_clear_space_behind_it(self):
        messages=self.camera()
        observation=decode_package_depth(*messages,100,.5)
        points,_,_=observation.sampled_rays(4)
        point=points[0]
        geometry=dict(seconds=100,nanoseconds=0,
            self_min=[dict(zip('xyz',point-.01))],self_max=[dict(zip('xyz',point+.01))])
        masked=decode_package_depth(*messages,100,.5,geometry)
        self.assertEqual(masked.hits.tolist(),[False])
        self.assertTrue(np.allclose(masked.points,points),'Mask must not extend a ray')
        original=np.frombuffer(messages[0].data,dtype='<f4')
        self.assertEqual(np.isfinite(original).sum(),1,'Perception stream must retain the return')

    def test_many_self_boxes_preserve_endpoint_classification_and_rays(self):
        messages = self.camera()
        pixels = np.full((600, 800), 2.5, dtype='<f4')
        messages[0].data = pixels.tobytes()
        observation = decode_package_depth(*messages, 100, .5)
        points, _, _ = observation.sampled_rays(4)
        selected = points[::500]
        low, high = selected - .01, selected + .01
        geometry = dict(seconds=100, nanoseconds=0,
                        self_min=[dict(zip('xyz', point)) for point in low],
                        self_max=[dict(zip('xyz', point)) for point in high])
        masked = decode_package_depth(*messages, 100, .5, geometry)
        expected = np.ones(len(points), dtype=bool)
        for minimum, maximum in zip(low, high):
            expected &= ~((points >= minimum-.002) & (points <= maximum+.002)).all(axis=1)
        np.testing.assert_array_equal(masked.hits, expected)
        np.testing.assert_array_equal(masked.points, points)
        self.assertTrue(masked.hits.any())
        self.assertTrue((~masked.hits).any())

    def test_camera_rejects_changed_mount_lens_stale_or_undeclared_clear_depth(self):
        for issue in ('mount','rotation','lens','stamp','clear'):
            messages=self.camera()
            if issue=='mount':messages[2].pose.position.x+=.1
            if issue=='rotation':messages[2].pose.orientation.w=1
            if issue=='lens':messages[1].K[0]+=1
            if issue=='stamp':messages[3].header.stamp=rospy.Time(99)
            if issue=='clear':
                data=np.frombuffer(messages[0].data,dtype='<f4').copy()
                data[0]=np.inf;messages[0].data=data.tobytes()
            with self.subTest(issue=issue),self.assertRaises(ValueError):
                decode_package_depth(*messages,100,.5)

    @staticmethod
    def lidar(stamp=100., state=1, sector=0):
        records = np.zeros(4096, dtype=np.dtype({'names':['point','state'],
            'formats':[('<f4',3),'u1'], 'offsets':[0,12], 'itemsize':16}))
        records['point'][:] = np.nan
        distance = 15 if state == 2 else 3
        records['point'][0] = (distance/math.sqrt(2)*math.cos(sector*math.pi/2),
                              distance/math.sqrt(2)*math.sin(sector*math.pi/2), -distance/math.sqrt(2))
        records['state'][0] = state
        cloud = PointCloud2(header=Header(stamp=rospy.Time.from_sec(stamp), frame_id='lidar_link'),
            height=32,width=128,point_step=16,row_step=2048,data=records.tobytes(),
            fields=[PointField(name=name,offset=offset,datatype=kind,count=1)
                    for name,offset,kind in [('x',0,7),('y',4,7),('z',8,7),('return_state',12,2)]])
        metadata = dict(session='a'*32, reset_sequence=0,source='fixed_lidar',sector=sector,
            channels=32,columns=512,minimum_range=.3,maximum_range=15,
            seconds=cloud.header.stamp.secs,nanoseconds=cloud.header.stamp.nsecs,capture_sequence=1,
            root=dict(x=0,y=0,z=3),position=dict(x=0,y=0,z=3.85),
            rotation=dict(x=0,y=0,z=0,w=1),body_rotation=dict(x=0,y=0,z=0,w=1))
        return cloud,metadata

    def decode(self, cloud, metadata):
        return decode_lidar(cloud,metadata,100.,.5,'a'*32,0)

    def test_hit_clear_and_self_returns_have_distinct_endpoints(self):
        for state in (1,2,3):
            with self.subTest(state=state):
                observation = self.decode(*self.lidar(state=state))
                self.assertEqual(len(observation.points),1)
                self.assertEqual(observation.hits.tolist(),[state == 1])
                self.assertAlmostEqual(observation.ranges[0],15 if state == 2 else 3,places=5)

    def test_invalid_measurements_supply_no_clear_ray(self):
        observation = self.decode(*self.lidar(state=0))
        self.assertEqual(len(observation.points),0)

    def test_clear_range_requires_explicit_mapping_opt_in(self):
        observation=self.decode(*self.lidar(state=2))
        self.assertEqual(len(observation.sampled_rays(1,False)[0]),0)
        self.assertEqual(len(observation.sampled_rays(1,True)[0]),1)

    def test_bad_mount_age_run_layout_and_beam_are_rejected(self):
        for problem in ('mount','rotation','age','run','layout','beam','stamp','state'):
            cloud,metadata = self.lidar()
            if problem=='mount': metadata['position']['x']=1
            if problem=='rotation':metadata['rotation']['w']=4
            if problem=='age':cloud.header.stamp=rospy.Time(99)
            if problem=='run':metadata['reset_sequence']=1
            if problem=='layout':cloud.point_step=12
            if problem=='beam':metadata['sector']=1
            if problem=='stamp':metadata['nanoseconds']=1
            if problem=='state':
                data=bytearray(cloud.data);data[12]=4;cloud.data=bytes(data)
            with self.subTest(problem=problem),self.assertRaises(ValueError):
                self.decode(cloud,metadata)

    def test_rigid_mount_rotates_with_body(self):
        cloud,metadata=self.lidar()
        metadata['rotation']=metadata['body_rotation']=dict(x=0,y=0,z=math.sqrt(.5),w=math.sqrt(.5))
        observation=self.decode(cloud,metadata)
        self.assertAlmostEqual(observation.points[0,0],0,places=5)
        self.assertGreater(observation.points[0,1],2)

    def test_source_order_preserves_acquisition_times_and_reset(self):
        local=LocalDepthMap(MapSettings(pixel_stride=1))
        observation=self.decode(*self.lidar())
        local.integrate(observation,100,source='lidar')
        older=copy.copy(observation)
        object.__setattr__(older,'stamp',99.9)
        local.integrate(older,100,source='package')
        self.assertEqual(local.last_stamp,100)
        self.assertEqual(max(times[1] for times in local.cells.values()),100)
        with self.assertRaises(ValueError):local.integrate(older,100,source='package')
        local.reset()
        self.assertEqual(local.source_stamps,{})
        local.integrate(older,100,source='package')

    def test_self_return_does_not_clear_shadow(self):
        local=LocalDepthMap(MapSettings(pixel_stride=1))
        observation=self.decode(*self.lidar(state=3))
        local.integrate(observation,100,source='lidar')
        endpoint=observation.points[0]
        beyond=endpoint+(endpoint-np.asarray(observation.position))*.2
        self.assertEqual(local.state_at(beyond,100),'unknown')
        self.assertFalse(any(item[1]=='occupied' for item in local.snapshot(100)))


class FixedSensorNodeTests(unittest.TestCase):
    setUp=legacy_tests.LiveMappingTests.setUp

    def create_fixed_node(self):
        with patch.object(rospy,'get_param',side_effect=lambda name,default:
                'fixed_lidar_rgbd' if name=='~sensor_profile' else default):
            node=DepthMappingNode()
        node.receive_course(String(json.dumps(dict(unity_session_id='a'*32,reset_sequence=0))))
        node.process_once(100)
        return node

    def test_metadata_joins_cloud_and_each_source_expires_independently(self):
        node=self.create_fixed_node()
        cloud,metadata=FixedSensorTests.lidar(100.1)
        adapter=node.fixed_sensors
        adapter.receive_metadata(String(json.dumps(metadata)))
        adapter.cloud_filter.signalMessage(cloud)
        node.process_once(100.1)
        self.assertEqual(node.accepted,1)
        self.assertIsNone(node.last_stamp,'LiDAR alone must not make both sources available')
        adapter.stamps['package']=99.5
        node.process_once(100.1)
        self.assertEqual(node.last_stamp,99.5,'New LiDAR must not refresh old camera evidence')
        self.assertEqual(json.loads(node.status_publisher.publish.call_args[0][0].data)['reason'],'stale_observation')
        node.local_goal=(1.,2.,3.)
        node.receive_course(String(json.dumps(dict(unity_session_id='b'*32,reset_sequence=0))))
        self.assertEqual(adapter.stamps,{})
        self.assertEqual(adapter.session,'b'*32)
        self.assertIsNone(node.local_goal,'A new Unity session must not reuse the prior goal')
        node.process_once(100.2)
        self.assertEqual(node.map.snapshot(100.2),[])

    def test_failed_integration_does_not_commit_source_order(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors
        cloud, metadata = FixedSensorTests.lidar(100.1)
        adapter.receive_metadata(String(json.dumps(metadata)))
        adapter.cloud_filter.signalMessage(cloud)
        with patch.object(node.map, 'integrate', side_effect=ValueError('rejected integration')):
            node.process_once(100.1)
        self.assertEqual(adapter.stamps, {})
        self.assertEqual(adapter.sequences, {})
        self.assertEqual(node.rejected, 1)
        adapter.receive_metadata(String(json.dumps(metadata)))
        adapter.cloud_filter.signalMessage(cloud)
        node.process_once(100.1)
        self.assertEqual(node.accepted, 1)
        self.assertEqual(adapter.sequences, {'lidar': 1})

    def test_worker_receives_all_four_sectors_without_an_unbounded_queue(self):
        node=self.create_fixed_node()
        adapter=node.fixed_sensors
        for sector in range(4):
            cloud,metadata=FixedSensorTests.lidar(100.1+sector*.01,sector=sector)
            metadata['capture_sequence']=sector+1
            adapter.receive_metadata(String(json.dumps(metadata)))
            adapter.cloud_filter.signalMessage(cloud)
        self.assertEqual(len(adapter.pending),4)
        node.process_once(100.2)
        self.assertEqual(node.accepted,4)
        self.assertEqual(node.rejected,0)

    def test_arrival_during_integration_replaces_waiting_sector(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors

        def enqueue(stamp, sector, sequence):
            cloud, metadata = FixedSensorTests.lidar(stamp, sector=sector)
            metadata['capture_sequence'] = sequence
            adapter.receive_metadata(String(json.dumps(metadata)))
            adapter.cloud_filter.signalMessage(cloud)

        enqueue(100.1, 0, 1)
        enqueue(100.2, 1, 2)
        integrate = node.map.integrate
        processed = []

        def integrate_with_arrival(observation, *args, **kwargs):
            processed.append(observation.stamp)
            if len(processed) == 1:
                enqueue(100.3, 1, 3)
            return integrate(observation, *args, **kwargs)

        with patch.object(node.map, 'integrate', side_effect=integrate_with_arrival):
            node.process_once(100.4)
        np.testing.assert_allclose(processed, [100.1, 100.3], rtol=0, atol=1e-8)
        self.assertEqual(adapter.superseded_by_source, {'lidar': 1})
        self.assertEqual(node.rejected, 0)
        self.assertFalse(node.pending_ready.is_set())

    def test_replaced_camera_slot_is_serviced_before_another_lidar_sector(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors
        camera_stamp = [100.03]

        def enqueue_camera():
            messages = FixedSensorTests.camera()
            stamp = rospy.Time.from_sec(camera_stamp[0])
            for message in messages:
                message.header.stamp = stamp
            geometry = dict(session='a'*32, reset_sequence=0,
                            seconds=stamp.secs, nanoseconds=stamp.nsecs,
                            self_min=[dict(x=0, y=0, z=0)],
                            self_max=[dict(x=.01, y=.01, z=.01)])
            adapter.enqueue('package', (*messages, CaptureMetadata(Header(stamp=stamp), geometry)))

        for sector in range(3):
            cloud, metadata = FixedSensorTests.lidar(100.01 + sector * .01, sector=sector)
            metadata['capture_sequence'] = sector + 1
            adapter.receive_metadata(String(json.dumps(metadata)))
            adapter.cloud_filter.signalMessage(cloud)
        enqueue_camera()
        integrate = node.map.integrate
        sources = []

        def integrate_with_new_camera(observation, *args, **kwargs):
            sources.append(kwargs['source'])
            if kwargs['source'] == 'lidar':
                camera_stamp[0] += .01
                enqueue_camera()
            return integrate(observation, *args, **kwargs)

        with patch('drone_sorting.mapping.live_mapping.time.perf_counter', return_value=0), \
                patch.object(node.map, 'integrate', side_effect=integrate_with_new_camera):
            node.process_once(100.2)
        self.assertEqual(sources[:2], ['lidar', 'package'])
        self.assertEqual(node.rejected, 0)

    def test_long_integration_yields_to_publication_with_remaining_work_signalled(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors
        for sector in range(2):
            cloud, metadata = FixedSensorTests.lidar(100.1 + sector * .01, sector=sector)
            metadata['capture_sequence'] = sector + 1
            adapter.receive_metadata(String(json.dumps(metadata)))
            adapter.cloud_filter.signalMessage(cloud)
        elapsed = [0.0]
        integrate = node.map.integrate

        def slow_integration(observation, *args, **kwargs):
            result = integrate(observation, *args, **kwargs)
            elapsed[0] = .2
            return result

        with patch('drone_sorting.mapping.live_mapping.time.perf_counter',
                   side_effect=lambda: elapsed[0]), patch.object(
                       node.map, 'integrate', side_effect=slow_integration):
            node.process_once(100.2)
        self.assertEqual(node.accepted, 1)
        self.assertEqual(len(adapter.pending), 1)
        self.assertTrue(node.pending_ready.is_set())
        self.assertEqual(json.loads(node.status_publisher.publish.call_args[0][0].data)['accepted'], 1)
        node.process_once(100.2)
        self.assertEqual(node.accepted, 2)
        self.assertFalse(adapter.pending)

    def test_continuous_arrivals_leave_work_signalled_after_bounded_pass(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors
        sequence = 0

        def enqueue():
            nonlocal sequence
            sequence += 1
            cloud, metadata = FixedSensorTests.lidar(100 + sequence * .01)
            metadata['capture_sequence'] = sequence
            adapter.receive_metadata(String(json.dumps(metadata)))
            adapter.cloud_filter.signalMessage(cloud)

        enqueue()
        integrate = node.map.integrate

        def integrate_with_arrival(observation, *args, **kwargs):
            enqueue()
            return integrate(observation, *args, **kwargs)

        # Isolate the capture-count bound from the separately tested time budget.
        with patch('drone_sorting.mapping.live_mapping.time.perf_counter', return_value=0), \
                patch.object(node.map, 'integrate', side_effect=integrate_with_arrival):
            node.process_once(100.2)
        self.assertEqual(node.accepted, 5)
        self.assertEqual(len(adapter.pending), 1)
        self.assertTrue(node.pending_ready.is_set())

    def test_incomplete_camera_bundles_do_not_refresh_evidence(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors
        messages = FixedSensorTests.camera()
        adapter.camera_subscribers[0].signalMessage(messages[0])
        adapter.camera_subscribers[1].signalMessage(messages[1])
        node.process_once(100.1)
        self.assertEqual(node.accepted, 0)
        self.assertIsNone(node.last_stamp)
        self.assertEqual(adapter.completed_bundles.get('package', 0), 0)
        self.assertEqual(adapter.received_parts, {0: 1, 1: 1})

    def test_newer_sector_replaces_only_same_sector(self):
        node = self.create_fixed_node()
        adapter = node.fixed_sensors
        for stamp, sector in ((100.1, 0), (100.2, 1), (100.3, 0)):
            cloud, metadata = FixedSensorTests.lidar(stamp, sector=sector)
            metadata['capture_sequence'] = int(stamp*100)
            adapter.receive_metadata(String(json.dumps(metadata)))
            adapter.cloud_filter.signalMessage(cloud)
        self.assertEqual(len(adapter.pending), 2)
        self.assertEqual(adapter.superseded_by_source, {'lidar': 1})
        node.process_once(100.4)
        self.assertAlmostEqual(adapter.stamps['lidar'], 100.3, places=8)



if __name__=='__main__':
    unittest.main()
