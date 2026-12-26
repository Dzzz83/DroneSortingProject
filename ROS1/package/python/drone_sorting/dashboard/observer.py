"""ROS-only subscription adapter. No movement publishers or service calls."""

import rospy
from std_msgs.msg import String

from drone_sorting.dashboard.telemetry import Telemetry, decode_object
from drone_sorting.interfaces import ros_topics as topics


class DashboardObserver:
    def __init__(self, metrics):
        self.metrics = metrics
        self.subscribers = []
        for topic, callback in (
            (topics.TELEMETRY, lambda data: metrics.accept(Telemetry.decode(data))),
            (topics.PICKUP_TRIAL_STATUS, lambda data: metrics.accept_workflow(decode_object(data))),
            (topics.NAVIGATION_DIAGNOSTICS, lambda data: metrics.accept_inspection(decode_object(data))),
            (topics.NAVIGATION_STATUS, self.receive_navigation),
            (topics.COURSE_OBSERVATIONS, lambda data: metrics.accept_course(decode_object(data))),
            (topics.PPO_VISUAL, lambda data: metrics.accept_ppo_visual(decode_object(data))),
        ):
            def receive(message, handler=callback):
                try:
                    handler(message.data)
                except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as error:
                    rospy.logwarn_throttle(5, "Dashboard ignored invalid observation: %s", error)
            self.subscribers.append(rospy.Subscriber(topic, String, receive, queue_size=1))

    def receive_navigation(self, payload):
        data = decode_object(payload)
        self.metrics.accept_workflow(data)
        if type(data.get('reset_sequence')) is int:
            self.metrics.accept_diagnostic(data)

    def close(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
