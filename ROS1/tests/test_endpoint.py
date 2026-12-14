"""Repeated connector registrations must not tear down healthy ROS transports."""
import socket
import unittest
from unittest.mock import MagicMock, Mock, patch

from drone_sorting.interfaces.endpoint import StableRegistrations, LowLatencyTcpServer, PromptAckSocket


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.server = Mock(publishers_table={}, subscribers_table={})
        self.commands = StableRegistrations(self.server)
        self.commands.resolve_message_name = Mock(return_value=object)

    def test_duplicate_publish_preserves_transport_but_changed_settings_replace_it(self):
        first, second = Mock(), Mock()
        with patch('ros_tcp_endpoint.server.RosPublisher', side_effect=[first, second]) as publisher:
            self.commands.publish('/depth', 'sensor_msgs/Image', 1)
            self.commands.publish('/depth', 'sensor_msgs/Image', 1)
            self.assertEqual(publisher.call_count, 1)
            self.server.unregister_node.assert_not_called()
            self.commands.publish('/depth', 'sensor_msgs/Image', 2)
            self.assertEqual(publisher.call_count, 2)
            self.server.unregister_node.assert_called_once_with(first)

    def test_duplicate_subscribe_preserves_transport_but_type_change_replaces_it(self):
        first, second = Mock(), Mock()
        with patch('ros_tcp_endpoint.server.RosSubscriber', side_effect=[first, second]) as subscriber:
            self.commands.subscribe('/command', 'std_msgs/String')
            self.commands.subscribe('/command', 'std_msgs/String')
            self.assertEqual(subscriber.call_count, 1)
            self.server.unregister_node.assert_not_called()
            self.commands.subscribe('/command', 'std_msgs/Bool')
            self.assertEqual(subscriber.call_count, 2)
            self.server.unregister_node.assert_called_once_with(first)

    def test_rejected_registration_does_not_poison_the_successful_settings_cache(self):
        for method, table, cache in ((self.commands.publish, self.server.publishers_table,
                                     self.commands.publisher_settings),
                                    (self.commands.subscribe, self.server.subscribers_table,
                                     self.commands.subscriber_types)):
            with self.subTest(method=method.__name__):
                table['/existing'] = Mock()
                self.commands.resolve_message_name.return_value = None
                method('/existing', 'missing/Message')
                method('/existing', 'missing/Message')
                self.assertNotIn('/existing', cache)
        self.assertEqual(self.server.send_unity_error.call_count, 4)


class LowLatencyEndpointTests(unittest.TestCase):
    def test_accepted_connection_disables_batching_before_client_starts(self):
        server = LowLatencyTcpServer.__new__(LowLatencyTcpServer)
        server.tcp_ip, server.tcp_port, server.connections = '127.0.0.1', 10000, 10
        server.loginfo = Mock()
        listener = MagicMock()
        connection = Mock()
        listener.__enter__.return_value = listener
        listener.accept.return_value = (connection, ('127.0.0.1', 12345))
        with patch('drone_sorting.interfaces.endpoint.socket.socket', return_value=listener), \
                patch('rospy.is_shutdown', side_effect=[False, True]), \
                patch('drone_sorting.interfaces.endpoint.ClientThread') as client:
            with self.assertRaises(SystemExit):
                server.listen_loop()
        connection.setsockopt.assert_called_once_with(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        wrapped = client.call_args[0][0]
        self.assertIsInstance(wrapped, PromptAckSocket)
        self.assertIs(wrapped.connection, connection)
        self.assertEqual(client.call_args[0][1:], (server, '127.0.0.1', 12345))
        client.return_value.start.assert_called_once()

    def test_feedback_reads_rearm_quick_ack_and_keep_upstream_socket_operations(self):
        connection = Mock()
        connection.recv_into.return_value = 3
        wrapped = PromptAckSocket(connection)
        buffer = bytearray(3)
        self.assertEqual(wrapped.recv_into(buffer, 3), 3)
        connection.setsockopt.assert_called_once_with(socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1)
        wrapped.sendall(b'reply')
        connection.sendall.assert_called_once_with(b'reply')
