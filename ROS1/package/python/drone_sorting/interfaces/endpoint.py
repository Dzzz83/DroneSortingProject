"""Keep ROS transports intact when the Unity connector repeats registrations."""

import socket

from ros_tcp_endpoint.server import SysCommands, TcpServer
from ros_tcp_endpoint.client import ClientThread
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


class PromptAckSocket:
    """Acknowledge Unity's short writes promptly on Linux.

    Unity's pinned connector uses a default TCP client. Re-arm QUICKACK after
    reads so delayed acknowledgements do not hold its next small feedback write.
    All other socket behavior remains owned by the upstream endpoint.
    """

    def __init__(self, connection):
        self.connection = connection

    def recv_into(self, buffer, size, flags=0):
        received = self.connection.recv_into(buffer, size, flags)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)
        return received

    def __getattr__(self, name):
        return getattr(self.connection, name)


class LowLatencyTcpServer(TcpServer):
    """Send short motion packets promptly instead of waiting for TCP batching."""

    def listen_loop(self):
        self.loginfo('Starting low-latency server on {}:{}'.format(self.tcp_ip, self.tcp_port))
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((self.tcp_ip, self.tcp_port))
            listener.listen(self.connections)
            listener.settimeout(.5)
            while True:
                if rospy.is_shutdown():
                    # Upstream's listener has a non-returning thread contract.
                    raise SystemExit()
                try:
                    connection, (ip, port) = listener.accept()
                except socket.timeout:
                    continue
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                ClientThread(PromptAckSocket(connection), self, ip, port).start()


def main():
    rospy.init_node("unity_endpoint")
    server = LowLatencyTcpServer(rospy.get_name())
    server.syscommands = StableRegistrations(server)
    server.start()
    rospy.spin()
