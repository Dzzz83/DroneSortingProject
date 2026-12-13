#!/usr/bin/env python3
"""Study transport and mapping. Only the explicit first-stop profile can publish plans."""
import hashlib
import json
from pathlib import Path
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as RosPath
from drone_sorting.mapping.kinematic_clearance import FirstStopClearance, screen_first_step
from drone_sorting.mapping.observations import vector
from sensor_msgs.msg import Image
from std_msgs.msg import String

from drone_sorting.interfaces import ros_topics
from drone_sorting.interfaces.parameters import read_bool, read_float
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.study_capture import validate_configuration
from drone_sorting.mapping.study_geometry import AssemblyShape
from drone_sorting.mapping.study_transport import StudyImage, StudyTransport


class StudyMappingNode:
    def __init__(self):
        configuration_path = rospy.get_param('~configuration')
        if not isinstance(configuration_path, str) or not configuration_path:
            raise ValueError('configuration must be a file path')
        self.configuration_bytes = Path(configuration_path).read_bytes()
        configuration = json.loads(self.configuration_bytes)
        validate_configuration(configuration)
        self.configuration_id = configuration['id']
        self.loaded = rospy.get_param('~loaded', False)
        if type(self.loaded) is not bool:
            raise ValueError('loaded must be a boolean')
        accelerated_rays = read_bool('accelerated_rays', False)
        self.surround = read_bool('surround_course', False)
        self.first_stop = read_bool('first_stop', False)
        self.second_stop = read_bool('second_stop', False)
        self.access = read_bool('observation_access', False)
        if self.second_stop and self.access:
            raise ValueError('Choose one bounded course trial')
        if (self.second_stop or self.access) and not self.first_stop:
            raise ValueError('Movement trials require the first-stop profile')
        self.trial = None
        self.feedback = None
        self.origin = None
        self.goal = None
        self.pose = None
        self.shape = None
        if self.first_stop:
            if not self.surround or self.loaded or self.configuration_id != 'warehouse-corners-v10':
                raise ValueError('First stop requires the unloaded v10 course')
            self.paths = rospy.Publisher(ros_topics.LOCAL_PLAN_PATH, RosPath, queue_size=1)
            self.plans = rospy.Publisher(ros_topics.LOCAL_PLAN_STATUS, String, queue_size=1)
        if self.surround:
            rospy.Subscriber(ros_topics.LOCAL_PLAN_GOAL, Point, self.receive_goal, queue_size=1)
        self.receiver = None
        self.setup_payload = None
        self.setup_fault = False
        self.lock = threading.Lock()
        if self.first_stop:
            rospy.Subscriber(ros_topics.TRAJECTORY_STATUS, String, self.receive_feedback, queue_size=1)
        self.snapshot_dir = None
        directory = rospy.get_param('~snapshot_dir', '')
        if not isinstance(directory, str):
            raise ValueError('snapshot_dir must be a path string')
        if self.surround and directory:
            self.snapshot_dir = Path(directory)
            self.snapshot_dir.mkdir(parents=True, exist_ok=False)
            for topic in (ros_topics.APPROVED_TRAJECTORY, ros_topics.TRAJECTORY_STATUS,
                          ros_topics.PACKAGE_CANDIDATES, ros_topics.STUDY_DETECTIONS):
                rospy.Subscriber(topic, String, self.record_event, callback_args=topic)
        resolution = read_float('map_resolution', .1)
        if not .1 <= resolution <= .25:
            raise ValueError('Passive study resolution must be between 0.1 and 0.25 metres')
        self.local = LocalDepthMap(MapSettings(resolution=resolution, radius=read_float('map_radius', 8.), maximum_age=6,
                                               accelerated_rays=accelerated_rays,
                                               pixel_stride=4, clear_range_evidence=True))
        self.integrated = {}
        self.metadata_received = 0
        self.images_received = 0
        self.rejected = 0
        self.last_error = ''
        self.status = rospy.Publisher(ros_topics.STUDY_STATUS, String, queue_size=1)
        # One shared topic carries all heads; preserve a whole maximum-size burst.
        rospy.Subscriber(ros_topics.STUDY_SETUP, String, self.setup, queue_size=1)
        rospy.Subscriber(ros_topics.STUDY_CAPTURE, String, self.metadata, queue_size=16)
        rospy.Subscriber(ros_topics.STUDY_SAMPLES, Image, self.image, queue_size=16, buff_size=16*1024*1024)

    def receive_feedback(self, message):
        try:
            self.feedback = json.loads(message.data)
        except ValueError:
            self.feedback = None

    def record_event(self, message, topic):
        with self.lock:
            if self.snapshot_dir is not None:
                with (self.snapshot_dir / 'events.jsonl').open('a') as stream:
                    print(json.dumps([time.time(), topic, json.loads(message.data)]), file=stream)

    def receive_goal(self, message):
        self.goal = (message.x, message.y, message.z)

    def reject(self, error):
        self.rejected += 1
        self.last_error = str(error)

    def setup(self, message):
        with self.lock:
            try:
                setup = json.loads(message.data)
                canonical = json.dumps(setup, sort_keys=True, allow_nan=False)
                if self.setup_payload is not None:
                    if canonical != self.setup_payload:
                        raise ValueError('study_setup_changed_restart_required')
                    return
                if (setup.get('schema_version') != 1 or setup.get('configuration') != self.configuration_id
                        or setup.get('configuration_sha256') != hashlib.sha256(self.configuration_bytes).hexdigest()
                        or setup.get('loaded') is not self.loaded):
                    raise ValueError('study_setup_identity')
                receiver = StudyTransport(self.configuration_bytes, setup['session'], setup['reset_sequence'], self.loaded)
                self.shape = AssemblyShape.from_capture(setup['assembly'], setup['session'], setup['reset_sequence'], self.loaded)
                if self.surround:
                    x, y, z = vector(setup['assembly']['root_unity_world'])
                    self.origin = (x, z, y)
                    if self.first_stop:
                        self.trial = FirstStopClearance(
                            setup['session'], setup['reset_sequence'], self.shape, self.origin,
                            second_stop=self.second_stop, access=self.access)
                self.receiver = receiver
                self.setup_payload = canonical
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.setup_fault = True
                self.reject(error)

    def metadata(self, message):
        with self.lock:
            if self.receiver is None or self.setup_fault:
                return
            self.metadata_received += 1
            try:
                self.receiver.metadata(json.loads(message.data), time.time())
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.reject(error)

    def image(self, message):
        with self.lock:
            if self.receiver is None or self.setup_fault:
                return
            self.images_received += 1
            try:
                header = message.header
                image = StudyImage(header.frame_id, header.seq, header.stamp.secs, header.stamp.nsecs,
                                   message.width, message.height, message.encoding, message.is_bigendian,
                                   message.step, bytes(message.data))
                self.receiver.image(image, time.time())
            except (ValueError, KeyError, TypeError) as error:
                self.reject(error)

    def process(self):
        # Each source gets one turn per sweep; a busy camera cannot starve ranging.
        sweep_started = time.monotonic()
        with self.lock:
            receiver = self.receiver
            names = tuple(receiver.heads) if receiver is not None else ()
        for name in names:
            try:
                decode_started = time.monotonic()
                with self.lock:
                    pair = receiver.take(name, time.time()) if receiver is not None and not self.setup_fault else None
                if pair is None:
                    continue
                decode_ms = (time.monotonic()-decode_started)*1000
                record, observation = pair
                started = time.monotonic()
                if self.surround:
                    self.pose = observation.drone_position, vector(record['body_rotation'], 'xyzw')
                self.local.integrate(observation, time.time(), source=name)
                self.integrated[name] = dict(sequence=record['sequence'], acquired_utc_s=observation.stamp,
                                             decode_ms=decode_ms,
                                             integration_ms=(time.monotonic()-started)*1000)
            except (ValueError, KeyError, TypeError) as error:
                with self.lock:
                    if receiver is not None:
                        receiver.readiness.unhealthy.add(name)
                    self.reject(error)
        now = time.time()
        # Exercise the same finite evidence snapshot used by maneuver screening.
        snapshot_started = time.monotonic()
        evidence = self.local.grid_evidence(now)
        counts = evidence.counts()
        snapshot_ms = (time.monotonic()-snapshot_started)*1000
        now = time.time()
        with self.lock:
            stamp = receiver.oldest_required_stamp(now) if receiver is not None and not self.setup_fault else None
            payload = dict(schema_version=1, published_utc_s=now, capture_ready=stamp is not None,
                           oldest_required_acquired_utc_s=stamp,
                           maximum_required_age_s=None if stamp is None else now-stamp,
                           integrated=self.integrated, evidence_counts=counts, rejected=self.rejected,
                           setup_fault=self.setup_fault, last_error=self.last_error, motion_admitted=False,
                           snapshot_ms=snapshot_ms, processing_sweep_ms=(time.monotonic()-sweep_started)*1000)
            payload.update(metadata_received=self.metadata_received, images_received=self.images_received,
                           map_settings=dict(resolution_m=self.local.settings.resolution,
                                             radius_m=self.local.settings.radius,
                                             vertical_radius_m=self.local.settings.vertical_radius,
                                             ray_traversal='native' if self.local.settings.accelerated_rays else 'numpy'),
                           session=None if receiver is None else receiver.readiness.session,
                           pending_pairs={} if receiver is None else
                           {name: len(pairs) for name, pairs in receiver.pending.items()})
        goal = self.goal
        feedback = self.feedback
        if self.trial is not None and self.pose is not None:
            payload['screen'] = self.trial.screen(self.local, evidence, self.pose[1], goal,
                                                  feedback, time.time(), stamp is not None)
        elif self.surround and stamp is not None and self.pose is not None and self.shape is not None:
            payload['screen'] = screen_first_step(self.local, evidence, self.shape, *self.pose, goal, self.origin)
        if self.surround and stamp is not None:
            payload['published_utc_s'] = time.time()
            payload['maximum_required_age_s'] = payload['published_utc_s'] - stamp
            if payload['maximum_required_age_s'] > .5:
                payload.update(capture_ready=False, screen=None)
        if self.first_stop and receiver is not None:
            payload['motion_admitted'] = self.publish_trial_plan(payload, receiver, evidence.stamp, goal)
        self.status.publish(String(data=json.dumps(payload, allow_nan=False)))
        # The ROS graph can outlive Play Mode. Never record the same dead
        # camera stream indefinitely after the verifier exits.
        if (self.snapshot_dir is not None and self.pose is not None and evidence.bounds is not None
                and self.setup_payload is not None
                and any(0 <= now-source['acquired_utc_s'] <= .5 for source in self.integrated.values())):
            np.savez(self.snapshot_dir / f'{evidence.stamp:.6f}.npz',
                     states=evidence.states, bounds=evidence.bounds, stamp=evidence.stamp,
                     position=self.pose[0], rotation=self.pose[1], setup=self.setup_payload,
                     feedback=json.dumps(feedback), status=json.dumps(payload, allow_nan=False))

    def publish_trial_plan(self, payload, receiver, stamp, goal):
        screen = payload.get('screen') or {}
        observation = payload['oldest_required_acquired_utc_s']
        now = time.time()
        with self.lock:
            ready = (not self.setup_fault and payload['capture_ready'] and screen.get('direct_clear')
                     and screen['reason'] == 'observed_route' and observation is not None
                     and 0 <= now-observation < .5 and 0 <= now-stamp < .35
                     and receiver.oldest_required_stamp(now) is not None)
        if ready and self.trial is not None and self.trial.confirmed is not None:
            poses = []
            route = RosPath(poses=poses)
            route.header.frame_id = 'warehouse'
            route.header.stamp = rospy.Time.from_sec(stamp)
            for point in (self.trial.confirmed, screen['goal']):
                pose = PoseStamped(header=route.header)
                pose.pose.position = Point(*point)
                pose.pose.orientation.w = 1.
                poses.append(pose)
            self.paths.publish(route)
        status = dict(state='READY' if ready else 'HOLD', reason=screen.get('reason', 'missing_source'),
                      request_goal=goal, goal=screen.get('goal'), stamp=stamp, observation_stamp=observation,
                      reset_sequence=receiver.readiness.reset_sequence, session=receiver.readiness.session,
                      package_attached=False)
        self.plans.publish(String(data=json.dumps(status, allow_nan=False)))
        return bool(ready)


def main():
    rospy.init_node('study_mapping')
    node = StudyMappingNode()
    while not rospy.is_shutdown():
        node.process()
        time.sleep(.02)


if __name__ == '__main__':
    main()
