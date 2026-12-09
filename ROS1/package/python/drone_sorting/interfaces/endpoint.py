"""Keep ROS transports intact when the Unity connector repeats registrations."""

from ros_tcp_endpoint.server import SysCommands, TcpServer
import rospy


class StableRegistrations(SysCommands):
    """The connector sends startup registrations both directly and from its queue.

    Upstream unregisters/recreates even identical publishers. A subscriber TCP
    handshake can then fail between those operations and never reconnect.
    Preserve existing transports for identical requests, including reconnects.
    """

    def __init__(self, server):
        super().__init__(server)
        self.publisher_settings = {}
        self.subscriber_types = {}

    def publish(self, topic, message_name, queue_size=10, latch=False):
        settings = (message_name, queue_size, latch)
        if (self.publisher_settings.get(topic) == settings
                and topic in self.tcp_server.publishers_table):
            return
        previous = self.tcp_server.publishers_table.get(topic)
        super().publish(topic, message_name, queue_size, latch)
        registered = self.tcp_server.publishers_table.get(topic)
        if registered is not None and registered is not previous:
            self.publisher_settings[topic] = settings

    def subscribe(self, topic, message_name):
        if (self.subscriber_types.get(topic) == message_name
                and topic in self.tcp_server.subscribers_table):
            return
        previous = self.tcp_server.subscribers_table.get(topic)
        super().subscribe(topic, message_name)
        registered = self.tcp_server.subscribers_table.get(topic)
        if registered is not None and registered is not previous:
            self.subscriber_types[topic] = message_name


def main():
    rospy.init_node("unity_endpoint")
    server = TcpServer(rospy.get_name())
    server.syscommands = StableRegistrations(server)
    server.start()
    rospy.spin()
