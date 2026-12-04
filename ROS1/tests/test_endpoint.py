"""Repeated connector registrations must not tear down healthy ROS transports."""
import unittest
from unittest.mock import Mock, patch

from drone_sorting.interfaces.endpoint import StableRegistrations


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
