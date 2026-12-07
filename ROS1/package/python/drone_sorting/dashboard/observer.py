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
            (topics.NAVIGATION_STATUS, lambda data: metrics.accept_workflow(decode_object(data))),
            (topics.COURSE_OBSERVATIONS, lambda data: metrics.accept_course(decode_object(data))),
            (topics.LOCAL_PLAN_STATUS, lambda data: metrics.accept_diagnostic(decode_object(data))),
        ):
            def receive(message, handler=callback):
                try:
                    handler(message.data)
                except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as error:
                    rospy.logwarn_throttle(5, "Dashboard ignored invalid observation: %s", error)
            try:
                self.subscribers.append(rospy.Subscriber(topic, String, receive, queue_size=1))
            except Exception:
                self.close()
                raise

    def close(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
