"""Sole movement publisher for the motion node's isolated physics profile."""

import threading
import time

import rospy
from std_msgs.msg import String

from drone_sorting.control.physics_execution import PhysicsExecution
from drone_sorting.interfaces import ros_topics


class PhysicsRos:
    def __init__(self, *, hold_only=False):
        self.execution = PhysicsExecution()
        self.lock = threading.Lock()
        self.last_failure = None
        self.publisher = rospy.Publisher(ros_topics.FLIGHT_COMMAND, String, queue_size=1)
        if not hold_only:
            rospy.Subscriber(ros_topics.FLIGHT_REQUEST, String, self.receive_request, queue_size=1)
        rospy.Subscriber(ros_topics.FLIGHT_STATE, String, self.receive_state, queue_size=1)

    def receive_request(self, message):
        with self.lock:
            header = getattr(message, "_connection_header", None) or {}
            self.execution.receive_request(message.data, time.time(), header.get("callerid", "unknown"))

    def receive_state(self, message):
        with self.lock:
            self.execution.receive_state(message.data, time.time())

    def update(self):
        with self.lock:
            command = self.execution.next_command(time.time())
            failure = self.execution.failure
        if failure is not None and failure != self.last_failure:
            rospy.logerr("Physics flight held until physical reset: %s", failure)
        self.last_failure = failure
        if command is not None:
            self.publisher.publish(String(data=command))

    def run(self):
        # Wall time: paused /clock must not extend command authorization.
        while not rospy.is_shutdown():
            self.update()
            time.sleep(.02)
