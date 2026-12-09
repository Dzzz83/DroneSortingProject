"""Exercise durable reports, HTTP identity and failures before node startup."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
import unittest
from unittest.mock import patch

from drone_sorting.dashboard import diagnostics
import processes

ROOT = Path(__file__).resolve().parents[2]
NODE = ROOT / 'ROS1/package/nodes/dashboard.py'


@contextmanager
def http_listener(payload, port=0):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode())

        def log_message(self, *args):
            pass

    server = HTTPServer(('127.0.0.1', port), Handler)
    thread = threading.Thread(target=server.serve_forever)
    thread.start()
    try:
        yield f'http://127.0.0.1:{server.server_port}/api/health'
    finally:
        server.shutdown()
        thread.join(timeout=5)
        server.server_close()


class DashboardDiagnosticTests(unittest.TestCase):
    def test_report_survives_real_cleanup_and_appends_after_reuse(self):
        with tempfile.TemporaryDirectory(prefix='dashboard project ') as directory:
            report = diagnostics.create_report(directory)
            diagnostics.record(report, 'first_launcher')
            run = Path(directory) / 'ROS1/build/camera-demo-old'
            run.mkdir()
            (run / 'systemd-scope.txt').touch()
            with patch.object(processes, 'processes', return_value=[]):
                processes.discard_finished_runs(Path(directory))
            diagnostics.record(report, 'reexecuted_launcher')
            entries = [json.loads(line) for line in Path(report).read_text().splitlines()]
            self.assertEqual([entry['event'] for entry in entries],
                             ['report_created', 'first_launcher', 'reexecuted_launcher'])
            self.assertFalse(run.exists())

    def test_probe_rejects_other_http_services_and_connection_refusal(self):
        with http_listener({'service': diagnostics.SERVICE, 'ready': True}) as url:
            self.assertTrue(diagnostics.probe(url)[0])
        self.assertFalse(diagnostics.probe(url)[0])
        for payload in ({}, {'service': 'other', 'ready': True}, 'not an object'):
            with self.subTest(payload=payload), http_listener(payload) as url:
                ready, detail = diagnostics.probe(url)
                self.assertFalse(ready)
                self.assertIn('health identity', detail)

    def test_timeout_and_health_transitions_are_logged_without_spam(self):
        with tempfile.TemporaryDirectory() as directory:
            report = diagnostics.create_report(directory)
            with patch.object(diagnostics, 'probe', return_value=(False, 'connection refused')):
                self.assertFalse(diagnostics.wait_for_dashboard(report, 0))
                with patch.object(sys, 'argv', ['diagnostics', '--log', report, 'check']):
                    self.assertEqual(diagnostics.main(), 1)
                with patch.object(sys, 'argv', ['diagnostics', '--log', report, 'check', '--previous', 'unavailable']):
                    self.assertEqual(diagnostics.main(), 1)
            with patch.object(diagnostics, 'probe', return_value=(True, 'HTTP 200')):
                with patch.object(sys, 'argv', ['diagnostics', '--log', report, 'check', '--previous', 'unavailable']):
                    self.assertEqual(diagnostics.main(), 0)
            events = [json.loads(line) for line in Path(report).read_text().splitlines()]
            self.assertEqual([e.get('state') for e in events if e['event'] == 'http_health_changed'],
                             ['unavailable', 'ready'])
            self.assertEqual(events[1]['event'], 'http_startup_failed')

    def test_dependency_import_failure_has_full_traceback_before_ros_init(self):
        with tempfile.TemporaryDirectory(prefix='dashboard import ') as directory:
            report = diagnostics.create_report(directory)
            (Path(directory) / 'aiohttp.py').write_text("raise ImportError('fixture aiohttp import failed')\n")
            result = subprocess.run([sys.executable, str(NODE)], env=dict(
                os.environ, DASHBOARD_DIAGNOSTIC_LOG=report,
                PYTHONPATH=os.pathsep.join([directory, str(ROOT / 'ROS1/package/python')])),
                capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 1, result.stderr)
            entries = [json.loads(line) for line in Path(report).read_text().splitlines()]
            failure = next(entry for entry in entries if entry['event'] == 'dashboard_failed')
            self.assertIn('Traceback (most recent call last)', failure['traceback'])
            self.assertIn('fixture aiohttp import failed', failure['traceback'])

    def test_launch_errors_are_preserved_with_bounded_excerpts(self):
        with tempfile.TemporaryDirectory() as directory:
            report = diagnostics.create_report(directory)
            source = Path(directory) / 'ros.log'
            source.write_text('x' * 40000 + '\nCannot execute dashboard.py: permission denied\n')
            diagnostics.append_source_logs(report, directory)
            entries = [json.loads(line) for line in Path(report).read_text().splitlines()]
            excerpt = next(e for e in entries if e['event'] == 'source_log_excerpt')
            self.assertTrue(excerpt['truncated'])
            self.assertLessEqual(len(excerpt['content']), 32768)
            self.assertIn('permission denied', excerpt['content'])
            self.assertTrue(any(e['event'] == 'source_log_unavailable' for e in entries))

    def test_unwritable_report_warns_and_preserves_error_on_stderr(self):
        with tempfile.TemporaryDirectory() as directory, patch('sys.stderr') as stderr:
            diagnostics.record(str(Path(directory) / 'missing.log'), 'dashboard_failed', detail='original error')
            output = ' '.join(str(call) for call in stderr.write.call_args_list)
            self.assertIn('Cannot write dashboard diagnostics', output)
            self.assertIn('original error', output)


if __name__ == '__main__':
    unittest.main(buffer=True)
