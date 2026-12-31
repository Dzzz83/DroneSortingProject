"""Run one loaded navigation attempt with fresh ROS and Unity processes."""
import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import signal
import socket
import subprocess
import sys
import time
import uuid

from history_queue import enqueue


def sample_host(editor_pid):
    """Linux counters are cumulative. Sample off the simulation thread."""
    cpu = Path('/proc/stat').read_text().splitlines()[0].split()[1:9]
    others = []
    for exe in Path('/proc').glob('[0-9]*/exe'):
        try:
            if int(exe.parent.name) != editor_pid and Path(os.readlink(exe)).name == 'Unity':
                args = (exe.parent / 'cmdline').read_bytes().split(b'\0')
                if not any(arg.startswith(b'AssetImportWorker') for arg in args):
                    others.append(int(exe.parent.name))
        except OSError:
            continue  # Processes may exit while /proc is being sampled.
    return dict(stamp=time.time(), cpu_ticks=list(map(int, cpu)), other_editors=others)


root = Path.cwd()
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('algorithm', choices=('astar', 'heuristic', 'dstar_lite', 'ppo', 'transformer'))
parser.add_argument('output', type=Path)
parser.add_argument('--profile', choices=('constant', 'dynamic'), default='constant')
parser.add_argument('--speed', type=float, required=True)
parser.add_argument('--project', type=Path, default=Path('Unity'))
parser.add_argument('--diagnostics', action='store_true', help='Enable live planner inspection')
parser.add_argument('--ppo-approach-wait', action='store_true', help='Test bounded Round 7 traffic waits and retained approach targets')
parser.add_argument('--record', action='store_true', help='Queue closed metrics for local PostgreSQL')
parser.add_argument('--developer', default='local')
parser.add_argument('--experiment', type=uuid.UUID)
parser.add_argument('--timeout', type=int, default=740, help='Editor wall seconds including startup')
parser.add_argument('--run-id', type=uuid.UUID)
args = parser.parse_args()
if args.timeout <= 0:
    parser.error('timeout must be positive')
if args.ppo_approach_wait and args.algorithm != 'ppo':
    parser.error('--ppo-approach-wait requires ppo')
if args.algorithm == 'transformer' and args.speed < 1.2:
    parser.error('Transformer requires at least 1.2 m/s')
if args.algorithm == 'ppo' and args.speed < .6:
    parser.error('traffic_v1 requires at least 0.6 m/s')
if not 0 < args.speed <= 2:
    parser.error('speed must be in (0, 2] m/s')
if not args.developer.strip():
    parser.error('developer label cannot be empty')
algorithm = args.algorithm
output = root / args.output
project = root / args.project
container = ['distrobox', 'enter', '--name', 'ros-noetic', '--']
lock = (root / 'ROS1/build/warehouse.lock').open('a')
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
if (project / 'Temp/UnityLockfile').exists():
    raise RuntimeError('Unity project locked. Use a closed project or an isolated copy.')
for port in (11311, 10000, 10002):
    with socket.socket() as probe:
        if probe.connect_ex(('127.0.0.1', port)) == 0:
            raise RuntimeError(f'Port {port} is already in use; refusing a shared run')
output.parent.mkdir(parents=True, exist_ok=True)
output.mkdir(exist_ok=False)
paths = set(subprocess.check_output(['git', 'diff', '--name-only'], text=True).splitlines())
paths.update(subprocess.check_output(['git', 'ls-files', '--others', '--exclude-standard'], text=True).splitlines())
for name in paths:
    source = root / name
    if source.is_file():
        target = output / 'source-snapshot' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(source.read_bytes())
(output / 'worktree.patch').write_bytes(subprocess.check_output(['git', 'diff', '--binary']))
scene = project / 'Assets/Scenes/TwoWarehouseDelivery.unity'
model_dir = root / 'ROS1/package/models'
models = [model_dir / 'ppo_traffic.onnx']
if algorithm == 'transformer':
    models = [model_dir / 'ppo_history_step.onnx', model_dir / 'ppo_history_head.onnx']
sources = (
    list((root / 'ROS1/package/python').rglob('*.py'))
    + list((project / 'Assets/Scripts').rglob('*.cs'))
    + list((project / 'Assets/Editor').rglob('*.cs'))
    + [root / 'ROS1/package/config/navigation.yaml', *models, scene]
)
hashes = {os.path.relpath(path, root): hashlib.sha256(path.read_bytes()).hexdigest()
          for path in sources}
(output / 'source-hashes.json').write_text(json.dumps(hashes, indent=2))
(output / 'configuration.json').write_text(json.dumps(dict(
    run_id=str(args.run_id or uuid.uuid4()), algorithm=algorithm, speed=args.speed, motion_profile=args.profile,
    experiment_id=str(args.experiment or uuid.uuid4()), developer=args.developer,
    started_at=datetime.now(timezone.utc).isoformat(), scenario='TwoWarehouseDelivery',
    load='fixture-attached', occupancy_side=os.environ.get('DRONE_OCCUPANCY_SIDE', '48'),
    ros='noetic', os=platform.platform(),
    hardware=platform.machine() + ' ' + next((line.split(':', 1)[1].strip()
        for line in Path('/proc/cpuinfo').read_text().splitlines() if line.startswith('model name')), 'unknown'),
    scene_sha256=hashes[os.path.relpath(scene, root)],
    # The history schema stores a single digest. Hash the two networks in inference order.
    model_sha256=hashlib.sha256(b''.join(path.read_bytes() for path in models)).hexdigest(),
    dirty=bool(subprocess.check_output(['git', 'status', '--porcelain'])),
    observer_report=True, rejection_report=True, ppo_approach_wait=args.ppo_approach_wait,
    head=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
    tuning=(root / 'ROS1/package/config/navigation.yaml').read_text(), unity='6000.6.0f1'), indent=2))
ros_pid = output / 'roslaunch.pid'
observer_pid = output / 'observations.pid'
ros = observer = editor = None
result = dict(algorithm=algorithm, accepted=False)

def interrupt(signum, frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, interrupt)


def stop_container_process(process, pidfile):
    if process is None or process.poll() is not None:
        return
    # A Distrobox PID is only meaningful inside its namespace. Check ownership
    # before signaling, including when a child exited and its PID was reused.
    if pidfile.exists():
        subprocess.run(container + ['bash', '-c',
            'grep -Fzxq "WAREHOUSE_TRIAL=$2" "/proc/$1/environ" && kill -INT "$1"',
            'bash', str(int(pidfile.read_text())), str(output)], check=False, timeout=15)
    try:
        process.wait(timeout=30)
    except subprocess.TimeoutExpired:
        process.terminate()
        process.wait(timeout=10)
        raise RuntimeError(f'Unconfirmed shutdown of {pidfile.name}')


with (output / 'ros.log').open('w') as roslog:
    try:
        ros = subprocess.Popen(container + ['bash', '-c',
            'source /opt/ros/noetic/setup.bash; source "$1/devel/setup.bash"; '
            'export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1; unset ROS_HOSTNAME; '
            'if [ "$3" = ppo ] || [ "$3" = transformer ]; then export PYTHONPATH="$4:$PYTHONPATH"; fi; '
            'export WAREHOUSE_TRIAL="$6"; echo $$ > "$2"; exec roslaunch drone_sorting warehouse.launch motion_profile:="$8" algorithm:="$3" speed:="$5" dashboard:=true diagnostics:="$7" ppo_approach_wait:="$9"',
            'bash', str(root / 'ROS1/build/linux-camera-workspace'), str(ros_pid),
            algorithm, str(root / 'ROS1/build/ppo-deps'), str(args.speed), str(output),
            str(args.diagnostics).lower(), args.profile, str(args.ppo_approach_wait).lower()], stdout=roslog, stderr=subprocess.STDOUT)
        for _ in range(40):
            if ros.poll() is not None:
                raise RuntimeError('ROS launch exited before the endpoint was ready')
            with socket.socket() as probe:
                if probe.connect_ex(('127.0.0.1', 10000)) == 0:
                    break
            time.sleep(.25)
        else:
            raise RuntimeError('ROS endpoint did not open')
        observer = subprocess.Popen(container + ['bash', '-c',
            'source /opt/ros/noetic/setup.bash; export WAREHOUSE_TRIAL="$3"; '
            'export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1; unset ROS_HOSTNAME; '
            'exec /usr/bin/python3 "$1" "$2"', 'bash',
            str(root / 'ROS1/tools/observe_speed_trial.py'),
            str(output / 'observations.jsonl'), str(output)], stdout=roslog, stderr=subprocess.STDOUT)
        environment = dict(os.environ, WAREHOUSE_VERIFY_OUTPUT=str(output))
        editor = subprocess.Popen([str(Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity'),
            '-batchmode', '-nographics', '-projectPath', str(project), '-executeMethod',
            'WarehouseVerification.Begin', '-logFile', str(output / 'unity.log')], env=environment)
        (output / 'unity.pid').write_text(str(editor.pid))
        print('STARTED ' + str(output), flush=True)
        deadline = time.monotonic() + args.timeout
        next_sample = time.monotonic()
        competing_editors = set()
        while editor.poll() is None:
            if time.monotonic() >= next_sample:
                sample = sample_host(editor.pid)
                competing_editors.update(sample['other_editors'])
                with (output / 'host.jsonl').open('a') as host:
                    host.write(json.dumps(sample) + '\n')
                next_sample = time.monotonic() + 1.
            if time.monotonic() >= deadline:
                result['timeout'] = True
                raise TimeoutError('Editor deadline exceeded')
            if ros.poll() is not None or observer.poll() is not None:
                raise RuntimeError('ROS or observer exited during trial')
            time.sleep(.25)
        result['unity_exit'] = editor.returncode
        result['other_editors'] = sorted(competing_editors)
        stop_container_process(observer, observer_pid)
        stop_container_process(ros, ros_pid)
        analysis = subprocess.run([sys.executable, str(root / 'ROS1/tools/verify_warehouse.py'),
            str(output / 'physical.jsonl')], capture_output=True, text=True)
        (output / 'analysis.txt').write_text(analysis.stdout + analysis.stderr)
        result['physical_accepted'] = analysis.returncode == 0
        speed_analysis = subprocess.run([sys.executable, str(root / 'ROS1/tools/analyze_speed_trial.py'),
            str(output)], capture_output=True, text=True)
        (output / 'speed-summary.json').write_text(speed_analysis.stdout)
        if speed_analysis.stderr:
            (output / 'speed-analysis-errors.txt').write_text(speed_analysis.stderr)
        result['accepted'] = result['unity_exit'] == 0 and speed_analysis.returncode == 0
        result['speed_analyzer_exit'] = speed_analysis.returncode
        result['analyzer_exit'] = analysis.returncode
    except BaseException as error:
        result['error'] = repr(error)
        raise
    finally:
        if editor is not None and editor.poll() is None:
            editor.terminate()
            try:
                editor.wait(timeout=15)
            except subprocess.TimeoutExpired:
                editor.kill()
                editor.wait(timeout=10)
        try:
            stop_container_process(observer, observer_pid)
        finally:
            stop_container_process(ros, ros_pid)
        (output / 'results.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result), flush=True)
        # Read only closed traces, including partial attempts. Collection has no
        # ROS publisher and never runs while commands are being issued.
        report = subprocess.run([sys.executable, str(root / 'ROS1/tools/analyze_run.py'), str(output)],
                                env=dict(os.environ, PYTHONPATH=str(root / 'ROS1/package/python')),
                                capture_output=True, text=True)
        if report.returncode:
            print(report.stderr, file=sys.stderr)
        else:
            (output / 'run-record.json').write_text(report.stdout)
            if args.record:
                try:
                    print('Queued for history:', enqueue(output), flush=True)
                except (OSError, ValueError) as error:
                    print(f'History queue failed: {error}. Recover from {output}', file=sys.stderr)
                    raise

raise SystemExit(0 if result['accepted'] and report.returncode == 0 else 1)
