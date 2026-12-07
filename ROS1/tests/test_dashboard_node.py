"""ROS-only dashboard smoke tests; no Unity, detector or flight nodes are started."""

import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
from urllib.request import urlopen
from xmlrpc.client import ServerProxy

from drone_sorting.dashboard.diagnostics import create_report, probe

ROOT = Path(__file__).resolve().parents[2]


def available_port():
    with socket.socket() as connection:
        connection.bind(('127.0.0.1', 0))
        return connection.getsockname()[1]


@unittest.skipUnless(Path('/opt/ros/noetic/bin/roscore').exists(), 'Requires ROS Noetic')
class DashboardNodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory(prefix='dashboard ROS smoke ')
        cls.directory = Path(cls.temporary.name)
        port = available_port()
        cls.environment = dict(os.environ, ROS_MASTER_URI=f'http://127.0.0.1:{port}',
            ROS_IP='127.0.0.1', ROS_LOG_DIR=str(cls.directory / 'ros-logs'),
            ROS_PACKAGE_PATH=str(ROOT / 'ROS1/package') + ':/opt/ros/noetic/share',
            CMAKE_PREFIX_PATH='/opt/ros/noetic', LD_LIBRARY_PATH='/opt/ros/noetic/lib',
            PATH='/opt/ros/noetic/bin:' + os.environ['PATH'], PYTHONUNBUFFERED='1')
        cls.environment.pop('ROS_HOSTNAME', None)
        cls.core_log = (cls.directory / 'roscore.log').open('w')
        cls.core = subprocess.Popen(['/opt/ros/noetic/bin/roscore', '-p', str(port)],
            env=cls.environment, stdout=cls.core_log, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            try:
                with ServerProxy(cls.environment['ROS_MASTER_URI']) as master:
                    if master.getPid('/dashboard_test')[0] == 1:
                        return
            except OSError:
                if cls.core.poll() is not None:
                    break
                time.sleep(.1)
        cls.tearDownClass()
        raise RuntimeError('Isolated roscore did not start')

    @classmethod
    def tearDownClass(cls):
        cls.core.send_signal(signal.SIGINT)
        try:
            cls.core.wait(timeout=10)
        finally:
            if cls.core.poll() is None:
                cls.core.kill()
                cls.core.wait(timeout=5)
            cls.core_log.close()
            cls.temporary.cleanup()

    def start_node(self, port, *parameters):
        report = create_report(self.directory)
        output = (self.directory / (Path(report).stem + '-stdout.log')).open('w')
        process = subprocess.Popen([sys.executable, str(ROOT / 'ROS1/package/nodes/dashboard.py'),
            '__name:=diagnostic_test_' + str(port), '_port:=' + str(port), *parameters],
            env=dict(self.environment, DASHBOARD_DIAGNOSTIC_LOG=report),
            stdout=output, stderr=subprocess.STDOUT)
        self.addCleanup(output.close)
        self.addCleanup(self.stop_node, process)
        return process, Path(report)

    @staticmethod
    def stop_node(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)

    def test_real_http_assets_map_and_normal_shutdown_are_logged(self):
        port = available_port()
        process, report = self.start_node(port)
        url = f'http://127.0.0.1:{port}'
        deadline = time.monotonic() + 10
        while not probe(url + '/api/health')[0]:
            self.assertIsNone(process.poll(), report.read_text() +
                (self.directory / (report.stem + '-stdout.log')).read_text() +
                (self.directory / 'roscore.log').read_text())
            self.assertLess(time.monotonic(), deadline, report.read_text())
            time.sleep(.1)
        with urlopen(url, timeout=2) as response:
            self.assertIn(b'Course Monitor', response.read())
        with urlopen(url + '/api/course', timeout=2) as response:
            self.assertIn('revision', json.load(response))
        self.stop_node(process)
        self.assertEqual(process.returncode, 0, report.read_text())
        events = [json.loads(line) for line in report.read_text().splitlines()]
        self.assertTrue(any(e['event'] == 'dashboard_listening' for e in events))
        self.assertEqual(events[-1]['event'], 'dashboard_shutdown')
        self.assertFalse(any(e['event'] == 'dashboard_failed' for e in events))

    def test_partial_observer_startup_unregisters_existing_subscriptions(self):
        from drone_sorting.dashboard.observer import DashboardObserver
        subscriber = Mock()
        with patch('rospy.Subscriber', side_effect=[subscriber, RuntimeError('subscription failed')]):
            with self.assertRaisesRegex(RuntimeError, 'subscription failed'):
                DashboardObserver(Mock())
        subscriber.unregister.assert_called_once_with()

    def test_invalid_map_and_occupied_port_keep_startup_tracebacks(self):
        with socket.socket() as occupied:
            occupied.bind(('127.0.0.1', 0))
            occupied.listen()
            for port, parameters, expected in (
                (occupied.getsockname()[1], (), 'OSError'),
                (available_port(), ('_course:=/nonexistent/dashboard-course.json',), 'FileNotFoundError')):
                with self.subTest(expected=expected):
                    process, report = self.start_node(port, *parameters)
                    self.assertEqual(process.wait(timeout=10), 1, report.read_text())
                    events = [json.loads(line) for line in report.read_text().splitlines()]
                    failure = next(e for e in events if e['event'] == 'dashboard_failed')
                    self.assertIn('Traceback (most recent call last)', failure['traceback'])
                    self.assertIn(expected, failure['traceback'])
                    self.assertFalse(any(e['event'] == 'dashboard_listening' for e in events))


if __name__ == '__main__':
    unittest.main(buffer=True)
