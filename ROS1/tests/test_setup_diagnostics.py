"""Protect read-only setup collection and preserve unavailable/ambiguous evidence."""

import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import diagnose_setup as diagnostics


class SetupDiagnosticTests(unittest.TestCase):
    def test_workspace_records_cached_python_shebang_and_permissions(self):
        with tempfile.TemporaryDirectory(prefix='workspace with spaces ') as temporary:
            root = Path(temporary)
            (root / 'build').mkdir()
            (root / 'build/CMakeCache.txt').write_text(
                'PYTHON_EXECUTABLE:FILEPATH=/home/user/.pyenv/versions/3.11/bin/python3\n'
                'catkin_DIR:PATH=/opt/ros/noetic/share/catkin/cmake\n'
                'UNRELATED_TOKEN:STRING=do not collect\n')
            launcher = root / 'devel/lib/drone_sorting/dashboard.py'
            launcher.parent.mkdir(parents=True)
            launcher.write_text('#!/home/user/.pyenv/versions/3.11/bin/python3\n')
            result = diagnostics.inspect_workspace(root)
            self.assertEqual(result['python_cache']['PYTHON_EXECUTABLE'],
                             '/home/user/.pyenv/versions/3.11/bin/python3')
            self.assertNotIn('UNRELATED_TOKEN', result['python_cache'])
            dashboard = result['launchers']['dashboard.py']
            self.assertIn('3.11', dashboard['prefix']['text'])
            self.assertEqual(dashboard['attributes']['uid'], os.getuid())
            self.assertIn('error', result['launchers']['mission.py']['attributes'])

    def test_container_probes_only_exec_running_ros_candidates(self):
        commands = []

        def run(arguments, **kwargs):
            commands.append((arguments, kwargs))
            if arguments[1] == 'ps':
                return dict(exit_code=0, stdout='ros-noetic\trunning\tros:noetic\n'
                    'old-ros\texited\tros:noetic\nother\trunning\tubuntu:latest\n')
            return dict(exit_code=0, stdout='{}')

        with patch.object(diagnostics.shutil, 'which', side_effect=lambda name: '/usr/bin/podman' if name == 'podman' else None), \
                patch.object(diagnostics, 'run_command', side_effect=run):
            result = diagnostics.inspect_containers('/project with spaces', '/workspace with spaces', 'probe source')
        self.assertEqual(len(commands), 2)
        command, options = commands[1]
        self.assertEqual(command[:4], ['podman', 'exec', '-i', 'ros-noetic'])
        self.assertIn('/project with spaces', command)
        self.assertEqual(options['input_text'], 'probe source')
        self.assertEqual(result['podman']['probes'][1]['skipped'], 'Not running; left stopped')
        self.assertEqual(result['docker'], {'available': False})
        self.assertFalse(any(word in command for word in ('start', 'create', 'sudo', 'install')))

    def test_container_access_failure_is_not_treated_as_absent_ros(self):
        with patch.object(diagnostics.shutil, 'which', return_value='/engine'), \
                patch.object(diagnostics, 'run_command', return_value=dict(exit_code=1, stderr='permission denied')) as run:
            result = diagnostics.inspect_containers('/project', '/workspace', 'source')
        self.assertEqual(run.call_count, 2)
        self.assertEqual(result['podman']['listing']['stderr'], 'permission denied')
        self.assertEqual(result['podman']['probes'], [])

    def test_configured_container_is_not_omitted_from_large_inventory(self):
        listing = ''.join(f'ros-old-{index}\trunning\tros:noetic\n' for index in range(4))
        listing += 'custom-selected\trunning\tubuntu:20.04\n'
        with patch.dict(os.environ, {'ROS_CONTAINER': 'custom-selected'}), \
                patch.object(diagnostics.shutil, 'which', side_effect=lambda name: '/engine' if name == 'podman' else None), \
                patch.object(diagnostics, 'run_command', side_effect=lambda args, **kwargs:
                    dict(exit_code=0, stdout=listing if args[1] == 'ps' else '{}')):
            result = diagnostics.inspect_containers('/project', '/workspace', 'source')
        self.assertEqual(result['podman']['probes'][0]['name'], 'custom-selected')
        self.assertEqual(len(result['podman']['probes']), 3)
        self.assertEqual(result['podman']['omitted_candidates'], 2)

    def test_environment_is_allowlisted_and_interpreters_disable_bytecode(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch.dict(os.environ, {'UNRELATED_SECRET': 'never collect me'}), \
                    patch.object(diagnostics.shutil, 'which', return_value=None), \
                    patch.object(diagnostics, 'run_command', return_value=dict(exit_code=1)) as run:
                result = diagnostics.inspect_environment(temporary, temporary)
            self.assertNotIn('UNRELATED_SECRET', result['environment'])
            self.assertNotIn('never collect me', json.dumps(result))
            for call in run.call_args_list:
                self.assertEqual(call.args[0][1:3], ['-B', '-c'])
            self.assertIn('cache_error', result['workspace'])

    def test_timeout_and_missing_command_are_reported(self):
        result = diagnostics.run_command([sys.executable, '-c', 'import time; time.sleep(1)'], timeout=.01)
        self.assertIn('TimeoutExpired', result['error'])
        missing = diagnostics.run_command(['/nonexistent/setup-diagnostic-command'])
        self.assertIn('FileNotFoundError', missing['error'])

    def test_report_is_one_private_file_outside_demo_cleanup(self):
        with tempfile.TemporaryDirectory(prefix='setup report ') as temporary:
            with patch.object(sys, 'argv', ['diagnose_setup.py', '--project', temporary]), \
                    patch.object(diagnostics.Path, 'home', return_value=Path(temporary)), \
                    patch.object(diagnostics, 'inspect_environment', return_value={'uid': os.getuid()}), \
                    patch.object(diagnostics, 'inspect_containers', return_value={'podman': {'available': False}}), \
                    patch.object(diagnostics, 'dashboard_status', return_value={'error': 'connection refused'}), \
                    patch.object(diagnostics, 'run_command', return_value={'exit_code': 0}):
                self.assertEqual(diagnostics.main(), 0)
            files = list(Path(temporary).iterdir())
            self.assertEqual(len(files), 1)
            report = json.loads(files[0].read_text())
            self.assertTrue(report['complete'])
            self.assertEqual(report['dashboard_http_from_host']['error'], 'connection refused')
            self.assertTrue(any('Root-owned' in limit for limit in report['limits']))
            self.assertEqual(files[0].stat().st_mode & 0o777, 0o600)


if __name__ == '__main__':
    unittest.main(buffer=True)
