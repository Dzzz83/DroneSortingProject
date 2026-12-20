"""Own one Linux Editor/trainer pair, with bounded shutdown and resource records."""
import argparse
import fcntl
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import psutil


def interrupt(signum, frame):
    """Route termination through the same owned-child cleanup as Ctrl-C."""
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('train', 'eval', 'check', 'probe'))
    parser.add_argument('--unity', type=Path, default=Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity')
    parser.add_argument('--project', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='New directory for this attempt')
    parser.add_argument('--pilot', choices=('cnn', 'mlp'))
    parser.add_argument('--run-id')
    parser.add_argument('--results-dir', type=Path, default=Path('ROS1/build/ppo-pilot-results'))
    parser.add_argument('--config', type=Path, default=Path('Training/ppo_avoidance/ppo_pilot.yaml'))
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--timeout', type=float, default=600)
    args, extra = parser.parse_known_args()
    signal.signal(signal.SIGTERM, interrupt)
    project = args.project.resolve()
    if not (project / 'Assets').is_dir():
        parser.error('--project must name an existing Unity project')
    if (project / 'Temp/UnityLockfile').exists():
        parser.error('Project is locked; use a closed or isolated project')
    if args.timeout <= 0:
        parser.error('--timeout must be positive')
    if args.mode == 'train' and not args.run_id:
        parser.error('train requires --run-id')
    if args.mode == 'train' and args.config.name == 'ppo_pilot.yaml' and not args.pilot:
        parser.error('The pilot config requires --pilot cnn or --pilot mlp')
    if args.run_id and (Path(args.run_id).name != args.run_id or args.run_id in ('.', '..')):
        parser.error('--run-id must be one directory name')
    with socket.socket() as probe:
        if probe.connect_ex(('127.0.0.1', 5004)) == 0:
            parser.error('ML-Agents port 5004 is occupied; refusing a shared session')
    if args.mode == 'train':
        run = args.results_dir / args.run_id
        if run.exists() != args.resume:
            parser.error('Choose a new run ID, or --resume for an existing run')
        command = [str(Path(sys.executable).with_name('mlagents-learn')), str(args.config),
                   '--run-id', args.run_id, '--results-dir', str(args.results_dir),
                   '--timeout-wait', '120', '--seed', '17']
        if args.resume:
            command.append('--resume')
    else:
        script = {'eval': 'evaluate.py', 'check': 'check_memory.py', 'probe': 'probe.py'}[args.mode]
        command = [sys.executable, str(Path(__file__).with_name(script))]
        if args.mode == 'eval' and args.pilot:
            command.append('--pilot')
    command.extend(extra)
    args.output.mkdir(parents=True, exist_ok=False)
    output = args.output.resolve()
    stop_file = output / 'stop.request'
    env = dict(os.environ, PYTHONUNBUFFERED='1', PPO_STOP_FILE=str(stop_file))
    if args.pilot:
        env['PPO_PILOT'] = args.pilot
    else:
        env.pop('PPO_PILOT', None)
    editor_command = [str(args.unity), '-batchmode', '-nographics', '-projectPath', str(project),
                      '-executeMethod', 'DroneSorting.PPO.EditorTools.HeadlessTraining.Run',
                      '-logFile', str(output / 'unity.log')]
    versions = {name: importlib.metadata.version(name)
                for name in ('mlagents', 'mlagents-envs', 'torch', 'numpy', 'onnx', 'onnxruntime')}
    report = dict(command=command, editor_command=editor_command, pilot=args.pilot,
                  python=sys.version, versions=versions, peak_summed_rss_bytes=0,
                  peak_compute_vram_mib=0, timed_out=False, forced_editor_shutdown=False)
    sources = [*Path(__file__).parent.glob('*.py'), *project.glob('Assets/PPO/**/*.cs'),
               Path('ROS1/package/python/drone_sorting/mapping/ppo_pilot_policy.py')]
    report['source_sha256'] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in sources}
    report['source_revision'] = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip()
    if args.mode == 'train':
        report['trainer_config'] = args.config.read_text()
    trainer = editor = None
    started = time.monotonic()
    # Cooperating launchers cannot share a project even before Unity creates its lock.
    with (project / '.ppo-launch.lock').open('a') as lock, (output / 'trainer.log').open('w') as log:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            trainer = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
            editor = subprocess.Popen(editor_command, env=env, stdout=log, stderr=subprocess.STDOUT)
            while trainer.poll() is None:
                if editor.poll() is not None:
                    raise RuntimeError('Unity exited before trainer; inspect unity.log')
                if time.monotonic() - started > args.timeout:
                    report['timed_out'] = True
                    raise TimeoutError('Pilot wall-time limit reached')
                processes = []
                for child in (trainer, editor):
                    try:
                        process = psutil.Process(child.pid)
                        processes.extend([process, *process.children(recursive=True)])
                    except psutil.NoSuchProcess:
                        pass
                rss = 0
                pids = {process.pid for process in processes}
                for process in processes:
                    try:
                        rss += process.memory_info().rss
                    except psutil.NoSuchProcess:
                        pass
                report['peak_summed_rss_bytes'] = max(report['peak_summed_rss_bytes'], rss)
                gpu = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,used_memory',
                                      '--format=csv,noheader,nounits'], capture_output=True, text=True)
                memory = 0
                for line in gpu.stdout.splitlines():
                    pid, used = (part.strip() for part in line.split(','))
                    if pid.isdigit() and used.isdigit() and int(pid) in pids:
                        memory += int(used)
                report['peak_compute_vram_mib'] = max(report['peak_compute_vram_mib'], memory)
                time.sleep(.5)
            report['trainer_exit'] = trainer.returncode
        except BaseException as error:
            report['error'] = repr(error)
            raise
        finally:
            if trainer is not None and trainer.poll() is None:
                trainer.send_signal(signal.SIGINT)
                try:
                    trainer.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    trainer.kill()
                    trainer.wait()
            if trainer is not None:
                report['trainer_exit'] = trainer.returncode
            stop_file.touch()
            if editor is not None:
                try:
                    editor.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    report['forced_editor_shutdown'] = True
                    editor.terminate()
                    try:
                        editor.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        editor.kill()
                        editor.wait(timeout=10)
                report['editor_exit'] = editor.returncode
            report['wall_seconds'] = time.monotonic() - started
            (output / 'run.json').write_text(json.dumps(report, indent=2) + '\n')
    if report.get('trainer_exit') != 0 or report.get('editor_exit') != 0:
        raise SystemExit('Pilot failed; inspect ' + str(output))


if __name__ == '__main__':
    main()
