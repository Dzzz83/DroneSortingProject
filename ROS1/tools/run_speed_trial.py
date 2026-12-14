"""Run one speed-profile acceptance attempt; never overwrite existing evidence."""
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

root = Path.cwd()
algorithm = sys.argv[1]
if algorithm not in ('astar', 'heuristic', 'dstar_lite'):
    raise ValueError('Invalid algorithm')
output = root / sys.argv[2]
container = ['distrobox', 'enter', '--name', 'ros-noetic', '--']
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
sources = (
    list((root / 'ROS1/package/python').rglob('*.py'))
    + list((root / 'Unity/Assets/Scripts').rglob('*.cs'))
    + list((root / 'Unity/Assets/Editor').rglob('*.cs'))
    + [root / 'ROS1/package/config/navigation.yaml',
       root / 'Unity/Assets/Scenes/TwoWarehouseDelivery.unity']
)
hashes = {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
          for path in sources}
(output / 'source-hashes.json').write_text(json.dumps(hashes, indent=2))
(output / 'configuration.json').write_text(json.dumps(dict(algorithm=algorithm, speed=2.,
    head=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
    tuning=(root / 'ROS1/package/config/navigation.yaml').read_text(), unity='6000.6.0f1'), indent=2))
ros_pid = output / 'roslaunch.pid'
observer_pid = output / 'observations.pid'
ros = observer = editor = None
result = dict(algorithm=algorithm, accepted=False)

def stop_container_process(pidfile):
    if pidfile.exists():
        subprocess.run(container + ['kill', '-INT', str(int(pidfile.read_text()))], check=False, timeout=15)

with (output / 'ros.log').open('w') as roslog:
    try:
        ros = subprocess.Popen(container + ['bash', '-c',
            'source /opt/ros/noetic/setup.bash; source "$1/devel/setup.bash"; '
            'export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1; unset ROS_HOSTNAME; '
            'echo $$ > "$2"; exec roslaunch drone_sorting warehouse.launch algorithm:=' + algorithm + ' speed:=2.0 dashboard:=true',
            'bash', str(root / 'ROS1/build/linux-camera-workspace'), str(ros_pid)], stdout=roslog, stderr=subprocess.STDOUT)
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
            'source /opt/ros/noetic/setup.bash; exec /usr/bin/python3 "$1" "$2"', 'bash',
            str(root / 'ROS1/tools/observe_speed_trial.py'),
            str(output / 'observations.jsonl')], stdout=roslog, stderr=subprocess.STDOUT)
        environment = dict(os.environ, WAREHOUSE_VERIFY_OUTPUT=str(output))
        editor = subprocess.Popen([str(Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity'),
            '-projectPath', str(root / 'Unity'), '-executeMethod',
            'WarehouseVerification.Begin', '-logFile', str(output / 'unity.log')], env=environment)
        (output / 'unity.pid').write_text(str(editor.pid))
        print('STARTED ' + str(output), flush=True)
        result['unity_exit'] = editor.wait(timeout=740)
        analysis = subprocess.run([sys.executable, str(root / 'ROS1/tools/verify_warehouse.py'),
            str(output / 'physical.jsonl')], capture_output=True, text=True)
        (output / 'analysis.txt').write_text(analysis.stdout + analysis.stderr)
        result['physical_accepted'] = analysis.returncode == 0
        speed_analysis = subprocess.run([sys.executable, str(root / 'ROS1/tools/analyze_speed_trial.py'),
            str(output)], capture_output=True, text=True)
        (output / 'speed-summary.json').write_text(speed_analysis.stdout)
        if speed_analysis.stderr:
            (output / 'speed-analysis-errors.txt').write_text(speed_analysis.stderr)
        result['accepted'] = speed_analysis.returncode == 0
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
        stop_container_process(observer_pid)
        stop_container_process(ros_pid)
        for process in (observer, ros):
            if process is not None:
                try:
                    process.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    process.terminate()
        (output / 'results.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result), flush=True)

raise SystemExit(0 if result['accepted'] else 1)
