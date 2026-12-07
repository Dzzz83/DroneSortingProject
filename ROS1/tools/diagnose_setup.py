#!/usr/bin/env python3
"""Collect setup evidence without installing, rebuilding, starting or stopping services.

Run from a normal host terminal. Only the report file is created. Container probes
use exec in existing running ROS containers, without sourcing shell startup files.
"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import time
from urllib.request import ProxyHandler, build_opener


PYTHON_PROBE = r'''
import importlib
import json
import os
import sys
from pathlib import Path
result = dict(executable=sys.executable, version=sys.version, prefix=sys.prefix,
              base_prefix=sys.base_prefix, original_sys_path=sys.path[:])
ros_library = '/opt/ros/noetic/lib/python3/dist-packages'
result['added_noetic_library'] = Path(ros_library).is_dir() and ros_library not in sys.path
if result['added_noetic_library']:
    sys.path.append(ros_library)
result['modules'] = {}
for name in ('numpy', 'aiohttp', 'rospy', 'rospkg', 'catkin_pkg', 'em'):
    try:
        module = importlib.import_module(name)
        result['modules'][name] = dict(file=getattr(module, '__file__', None),
                                      version=getattr(module, '__version__', None))
    except Exception as error:
        result['modules'][name] = dict(error=type(error).__name__ + ': ' + str(error))
print(json.dumps(result))
'''

# These are project configuration values, not a dump of the user's environment.
ENVIRONMENT_KEYS = (
    'PATH', 'PYTHONPATH', 'VIRTUAL_ENV', 'PYENV_VERSION', 'ROS_ENVIRONMENT',
    'ROS_CONTAINER', 'ROS_DISTRO', 'ROS_MASTER_URI', 'ROS_PACKAGE_PATH',
    'CMAKE_PREFIX_PATH', 'CAMERA_DEMO_WORKSPACE', 'ROS_TCP_ENDPOINT_SOURCE',
    'DETECTOR_PYTHON', 'UNITY_MODE', 'UNITY_EDITOR',
    'CONTAINER_ID', 'CONTAINER_MANAGER', 'container',
)
CACHE_KEYS = re.compile(r'^(PYTHON_EXECUTABLE|Python3_EXECUTABLE|PYTHON_VERSION[^:]*|'
                        r'PYTHON_INCLUDE_DIR[^:]*|PYTHON_LIBRARY[^:]*|catkin_DIR):[^=]*=(.*)$')


def run_command(arguments, timeout=10, input_text=None):
    """Bound each external probe and keep errors as evidence, rather than aborting."""
    started = time.monotonic()
    try:
        result = subprocess.run(arguments, input=input_text, capture_output=True, text=True,
            timeout=timeout, env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1', GIT_OPTIONAL_LOCKS='0'))
        return dict(command=arguments, exit_code=result.returncode,
                    stdout=result.stdout[-65536:], stderr=result.stderr[-16384:],
                    output_truncated=len(result.stdout) > 65536 or len(result.stderr) > 16384,
                    elapsed_seconds=round(time.monotonic() - started, 2))
    except (OSError, subprocess.TimeoutExpired) as error:
        return dict(command=arguments, error=type(error).__name__ + ': ' + str(error),
                    elapsed_seconds=round(time.monotonic() - started, 2))


def describe_path(path):
    path = Path(path)
    result = dict(path=str(path))
    try:
        attributes = path.stat()
        result.update(resolved=str(path.resolve()), uid=attributes.st_uid, gid=attributes.st_gid,
                      mode=stat.filemode(attributes.st_mode), writable=os.access(path, os.W_OK))
    except OSError as error:
        result['error'] = type(error).__name__ + ': ' + str(error)
    return result


def read_prefix(path, maximum_bytes=8192):
    try:
        with Path(path).open('rb') as stream:
            content = stream.read(maximum_bytes + 1)
        return dict(text=content[:maximum_bytes].decode(errors='replace'),
                    truncated=len(content) > maximum_bytes)
    except OSError as error:
        return dict(error=type(error).__name__ + ': ' + str(error))


def inspect_workspace(workspace):
    workspace = Path(workspace)
    cache = workspace / 'build/CMakeCache.txt'
    result = dict(path=describe_path(workspace), cache=describe_path(cache), python_cache={})
    try:
        with cache.open() as stream:
            for line in stream:
                match = CACHE_KEYS.match(line.rstrip())
                if match:
                    result['python_cache'][match[1]] = match[2]
    except OSError as error:
        result['cache_error'] = str(error)
    result['launchers'] = {}
    for name in ('dashboard.py', 'mission.py', 'motion_controller.py', 'depth_mapping.py'):
        path = workspace / 'devel/lib/drone_sorting' / name
        result['launchers'][name] = dict(attributes=describe_path(path), prefix=read_prefix(path, 2048))
    return result


def inspect_environment(project, workspace):
    """Inspect this process environment; never source user profiles or ROS setup."""
    project = Path(project)
    workspace_info = inspect_workspace(workspace)
    commands = {name: shutil.which(name) for name in
                ('python3', 'catkin_make', 'roslaunch', 'distrobox', 'podman', 'docker', 'pyenv')}
    candidates = ['/usr/bin/python3', commands['python3'],
                  workspace_info['python_cache'].get('PYTHON_EXECUTABLE'),
                  os.environ.get('DETECTOR_PYTHON', str(project / 'ROS1/build/detector-venv/bin/python'))]
    interpreters = {}
    for candidate in candidates:
        if candidate and candidate not in interpreters:
            interpreters[candidate] = dict(attributes=describe_path(candidate),
                probe=run_command([candidate, '-B', '-c', PYTHON_PROBE], timeout=15))
    paths = [project, project / 'ROS1/build', workspace,
             project / 'ROS1/build/dashboard-diagnostics',
             Path(workspace) / 'src/drone_sorting', '/opt/ros/noetic/setup.bash']
    result = dict(uid=os.getuid(), gid=os.getgid(), platform=platform.platform(),
        os_release=read_prefix('/etc/os-release'), commands=commands,
        container_markers={path: Path(path).exists() for path in ('/.dockerenv', '/run/.containerenv')},
        environment={key: os.environ[key] for key in ENVIRONMENT_KEYS if key in os.environ},
        paths=[describe_path(path) for path in paths], workspace=workspace_info,
        interpreters=interpreters)
    if shutil.which('dpkg-query'):
        result['system_packages'] = run_command(['dpkg-query', '-W',
            '-f=${Package}\t${Version}\n', 'ros-noetic-catkin', 'python3-aiohttp', 'python3-numpy'])
    if shutil.which('ss'):
        sockets = run_command(['ss', '-ltnH'])
        if 'stdout' in sockets:
            sockets['stdout'] = '\n'.join(line for line in sockets['stdout'].splitlines()
                if any(re.search(r':' + str(port) + r'\s', line) for port in (10000, 10001, 10002, 11311)))
        result['demo_listeners'] = sockets
    return result


def inspect_containers(project, workspace, source):
    """List current-user stores; exec only running ROS candidates, never enter/start."""
    results = {}
    selected = os.environ.get('ROS_CONTAINER', 'ros-noetic')
    for engine in ('podman', 'docker'):
        if not shutil.which(engine):
            results[engine] = dict(available=False)
            continue
        listing = run_command([engine, 'ps', '--all', '--format', '{{.Names}}\t{{.State}}\t{{.Image}}'])
        result = dict(listing=listing, probes=[])
        results[engine] = result
        if listing.get('exit_code') != 0:
            continue
        candidates = []
        for line in listing['stdout'].splitlines():
            fields = line.split('\t')
            if len(fields) != 3:
                continue
            name, state, image = fields
            if name == selected or re.search(r'noetic|(^|[-_/])ros([:/_-]|$)', name + '/' + image, re.I):
                candidates.append((name, state))
        # Always include the configured container even if other ROS containers
        # appear first in a large inventory.
        candidates.sort(key=lambda candidate: candidate[0] != selected)
        for name, state in candidates[:3]:
            if state.lower() != 'running':
                result['probes'].append(dict(name=name, state=state, skipped='Not running; left stopped'))
                continue
            command = [engine, 'exec', '-i', name, '/usr/bin/python3', '-B', '-', '--probe',
                       '--project', str(project), '--workspace', str(workspace)]
            result['probes'].append(dict(name=name, state=state,
                result=run_command(command, timeout=75, input_text=source)))
        if len(candidates) > 3:
            result['omitted_candidates'] = len(candidates) - 3
    return results


def dashboard_status():
    url = 'http://127.0.0.1:10002/api/health'
    try:
        with build_opener(ProxyHandler({})).open(url, timeout=2) as response:
            return dict(url=url, http_status=response.status,
                        body=response.read(4096).decode(errors='replace'))
    except (OSError, ValueError) as error:
        return dict(url=url, error=type(error).__name__ + ': ' + str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path)
    parser.add_argument('--workspace', type=Path)
    parser.add_argument('--output-dir', type=Path, default=Path.home(),
                        help='Existing writable report folder (default: home folder)')
    parser.add_argument('--probe', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    project = args.project or Path(os.environ.get('PROJECT_ROOT', Path.cwd()))
    project = project.resolve()
    if not args.project and not (project / 'ROS1/package/package.xml').is_file():
        parser.error('Run from the project folder, or pass --project /path/to/DroneSortingProject')
    workspace = args.workspace or Path(os.environ.get('CAMERA_DEMO_WORKSPACE',
                                                       project / 'ROS1/build/linux-camera-workspace'))
    workspace = workspace.resolve()
    if args.probe:
        print(json.dumps(inspect_environment(project, workspace), indent=2))
        return 0
    # Home is outside demo cleanup and normally writable even after sudo builds.
    descriptor, report_path = tempfile.mkstemp(prefix='drone-setup-' +
        datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ-'), suffix='.log', dir=args.output_dir)
    report = dict(schema_version=1, complete=False, time_utc=datetime.now(timezone.utc).isoformat(),
        scope='Current-user host and existing running ROS containers; no sudo or login shells',
        limits=['Stopped containers are listed but not started.',
                'Root-owned container stores may be invisible to this user.',
                'Container exec environment differs from a Distrobox login shell.',
                'Only the report file is created; Python probes disable bytecode writes.'])
    with os.fdopen(descriptor, 'w') as output:
        def save():
            output.seek(0)
            json.dump(report, output, indent=2)
            output.write('\n')
            output.truncate()
            output.flush()

        save()
        print('Collecting setup evidence. No install/build/permission changes.', flush=True)
        print('Report: ' + report_path, flush=True)
        report['host'] = inspect_environment(project, workspace)
        report['git'] = {name: run_command(['git', '-C', str(project), *arguments]) for name, arguments in
            (('revision', ['rev-parse', 'HEAD']), ('branch', ['branch', '--show-current']),
             ('status', ['status', '--short']))}
        report['dashboard_http_from_host'] = dashboard_status()
        save()
        print('Checking current-user container inventory; stopped containers stay stopped.', flush=True)
        report['containers'] = inspect_containers(project, workspace, Path(__file__).read_text())
        report['complete'] = True
        save()
    print('Send this file: ' + report_path, flush=True)
    if os.getuid() == 0:
        print('WARNING: collected as root; normal-user container access was not checked.', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
