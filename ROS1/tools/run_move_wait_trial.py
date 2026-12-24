"""Own an isolated loaded Move/Wait trial and validate its physical STOP/restarts."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


def analyze(folder):
    report = json.loads((folder / 'controller.json').read_text())
    physical = [json.loads(line) for line in (folder / 'physical.jsonl').read_text().splitlines()]
    trace = [json.loads(row['trajectory']) for row in physical]
    violations = []
    if report['terminal'] != 'ARRIVED':
        violations.append('not_arrived')
    if any(row['contact'] for row in physical):
        violations.append('physical_contact')
    attached = next((i for i, row in enumerate(physical) if row['attached']), len(physical))
    if attached == len(physical) or any(not row['attached'] for row in physical[attached:]):
        violations.append('attachment_lost')
    reasons = {row['stop_reason'] for row in trace} - {'', 'initial', 'requested_stop', 'chain_complete'}
    if reasons or max(row['starvation_count'] for row in trace):
        violations.append('executor_failure: ' + str(sorted(reasons)))
    waits = []
    start = None
    for row in trace:
        if row['stop_reason'] == 'requested_stop' and row['stopped']:
            if start is None:
                start = row
            if row['queued_segments'] or math.dist(tuple(start['position'].values()), tuple(row['position'].values())) > 1e-5:
                violations.append('wait_not_stationary_or_empty')
        elif start is not None:
            waits.append(row['simulation_time'] - start['simulation_time'])
            start = None
    if not any(seconds >= 34 for seconds in waits) or not any(1.5 <= seconds <= 3 for seconds in waits):
        violations.append('missing_long_or_repeated_wait')
    restarts = 0
    commands = [row for row in report['records'] if row['topic'] == 'command']
    stop = None
    for row in commands:
        packet = row['data']
        if packet['stop']:
            stop = packet
        elif stop is not None:
            acknowledgements = [event['data'] for event in report['records'] if event['topic'] == 'feedback'
                and event['wall_time'] <= row['wall_time'] and event['data']['sequence'] == stop['sequence']
                and event['data']['stopped']]
            if not acknowledgements or math.dist(tuple(acknowledgements[-1]['position'].values()),
                                                 tuple(packet['start'].values())) > 1e-5:
                violations.append('restart_without_measured_stop_anchor')
            restarts += 1
            stop = None
    if restarts < 3:
        violations.append('missing_restarts')
    if len(report['actions']) < 370:
        violations.append('missing_wait_decisions')
    decisions = [row['decisions'] for row in report['records'] if row['topic'] == 'controller']
    if max(decisions, default=0) != len(report['actions']):
        violations.append('lost_planner_decision_state')
    final = trace[-1]
    if not final['stopped'] or final['queued_segments'] or math.dist(tuple(final['position'].values()), (34, 53, 2.8)) > .025:
        violations.append('final_pose_or_queue')
    return dict(passed=not violations, violations=sorted(set(violations)), waits_s=waits,
                confirmed_restarts=restarts, decisions=len(report['actions']),
                starvation_count=max(row['starvation_count'] for row in trace), final=final)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--project', type=Path, required=True)
    parser.add_argument('--analyze-only', action='store_true')
    args = parser.parse_args()
    root = Path.cwd()
    folder = args.output.resolve()
    if args.analyze_only:
        result = analyze(folder)
        print(json.dumps(result, indent=2))
        return 0 if result['passed'] else 1
    project = args.project.resolve()
    if (project / 'Temp/UnityLockfile').exists():
        parser.error('Project locked; use a closed isolated copy')
    for port in (11311, 10000, 10002):
        with socket.socket() as probe:
            if probe.connect_ex(('127.0.0.1', port)) == 0:
                parser.error('Occupied ROS port ' + str(port))
    folder.mkdir(parents=True, exist_ok=False)
    sources = [*Path('ROS1/package/python').rglob('*.py'), *project.glob('Assets/**/*.cs'),
               project / 'Assets/Scenes/TwoWarehouseDelivery.unity', Path(__file__), Path(__file__).with_name('verify_move_wait.py')]
    (folder / 'source-hashes.json').write_text(json.dumps({str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}, indent=2))
    container = ['distrobox', 'enter', '--name', 'ros-noetic', '--']
    owned = []
    editor = None
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    with Path('ROS1/build/warehouse.lock').open('a') as lock, (folder / 'ros.log').open('w') as log:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        def start_ros(name, command):
            pidfile = folder / (name + '.pid')
            process = subprocess.Popen(container + ['bash', '-c',
                'source /opt/ros/noetic/setup.bash; source "$1/devel/setup.bash"; '
                'export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1; unset ROS_HOSTNAME; '
                'export MOVE_WAIT_TRIAL="$2" PYTHONPATH="$4:$PYTHONPATH"; echo $$ > "$3"; shift 4; exec "$@"', 'bash',
                str(root / 'ROS1/build/linux-camera-workspace'), str(folder), str(pidfile), str(root / 'ROS1/package/python'), *command],
                stdout=log, stderr=subprocess.STDOUT)
            owned.append((process, pidfile))
            return process
        try:
            endpoint = start_ros('endpoint', ['roslaunch', 'drone_sorting', 'unity_endpoint.launch'])
            for attempt in range(80):
                if endpoint.poll() is not None:
                    raise RuntimeError('Endpoint exited before readiness')
                with socket.socket() as probe:
                    if probe.connect_ex(('127.0.0.1', 10000)) == 0:
                        break
                time.sleep(.25)
            else:
                raise TimeoutError('Endpoint did not open')
            worker = start_ros('controller', ['/usr/bin/python3', str(root / 'ROS1/tools/verify_move_wait.py'), str(folder / 'controller.json')])
            editor = subprocess.Popen([str(Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity'),
                '-batchmode', '-nographics', '-projectPath', str(project), '-executeMethod',
                'MoveWaitWarehouseVerification.Run', '-logFile', str(folder / 'unity.log')],
                env=dict(os.environ, MOVE_WAIT_OUTPUT=str(folder)))
            deadline = time.monotonic() + 240
            while editor.poll() is None:
                if time.monotonic() > deadline:
                    raise TimeoutError('Move/Wait Editor deadline')
                if endpoint.poll() is not None or (worker.poll() not in (None, 0)):
                    raise RuntimeError('ROS process failed')
                time.sleep(.25)
            if editor.returncode:
                raise RuntimeError('Unity recorder failed')
            worker.wait(timeout=15)
            result = analyze(folder)
            (folder / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result, indent=2))
            return 0 if result['passed'] else 1
        finally:
            if editor is not None and editor.poll() is None:
                editor.terminate()
                try:
                    editor.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    editor.kill()
                    editor.wait(timeout=10)
            for process, pidfile in reversed(owned):
                if process.poll() is None and pidfile.exists():
                    subprocess.run(container + ['bash', '-c',
                        'grep -Fzxq "MOVE_WAIT_TRIAL=$2" "/proc/$1/environ" && kill -INT "$1"',
                        'bash', str(int(pidfile.read_text())), str(folder)], check=False, timeout=15)
                    process.wait(timeout=30)


if __name__ == '__main__':
    sys.exit(main())
