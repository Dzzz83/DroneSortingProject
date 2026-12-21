"""Independent CPU throughput benchmark; never resumes a curriculum experiment."""
import argparse
import datetime
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import socket
import subprocess
import sys
import time

import psutil
import yaml

ROOT = Path(__file__).resolve().parents[3]
TRAINING = ROOT / 'Training/ppo_avoidance'
sys.path.insert(0, str(TRAINING))
from memory_pressure import MemoryPressureGuard, memory_stall_percent


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def training_timing(log):
    """Exclude startup using trainer step/time pairs after the first summary."""
    samples = re.findall(r'Step: (\d+)\. Time Elapsed: ([\d.]+) s\.', log)
    if len(samples) < 2:
        return None
    first, last = samples[0], samples[-1]
    seconds = float(last[1]) - float(first[1])
    return (int(last[0]) - int(first[0])) / seconds if seconds > 0 else None


def stop_child(child):
    if child is None or child.poll() is not None:
        return
    child.send_signal(signal.SIGINT)
    try:
        child.wait(timeout=60)
    except subprocess.TimeoutExpired:
        child.kill()
        child.wait()


def run_pair(command, editor, directory, environment, timeout):
    directory.mkdir()
    started = time.monotonic()
    trainer = unity = None
    guard = MemoryPressureGuard(psutil.virtual_memory().total)
    result = dict(command=command, editor_command=editor, peak_summed_rss_bytes=0)
    previous_time, previous_swap = started, psutil.swap_memory().sin
    try:
        with (directory / 'trainer.log').open('w') as log, (directory / 'resources.jsonl').open('w') as resources:
            trainer = subprocess.Popen(command, env=environment, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            unity = subprocess.Popen(editor, env=environment, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            while trainer.poll() is None:
                now = time.monotonic()
                if unity.poll() is not None:
                    raise RuntimeError('Unity exited before trainer; inspect unity.log')
                if now - started > timeout:
                    raise TimeoutError('Benchmark phase exceeded wall-time limit')
                rss = 0
                for child in (trainer, unity):
                    try:
                        process = psutil.Process(child.pid)
                        for member in [process, *process.children(recursive=True)]:
                            try:
                                rss += member.memory_info().rss
                            except psutil.NoSuchProcess:
                                pass
                    except psutil.NoSuchProcess:
                        pass
                available = psutil.virtual_memory().available
                swap = psutil.swap_memory().sin
                swap_rate = max(0, swap - previous_swap) / (now - previous_time)
                previous_time, previous_swap = now, swap
                stall = memory_stall_percent()
                resources.write(json.dumps(dict(wall_seconds=now-started, summed_rss_bytes=rss,
                    available_ram_bytes=available, memory_stall_percent=stall, swap_in_bytes_s=swap_rate)) + '\n')
                resources.flush()
                result['peak_summed_rss_bytes'] = max(rss, result['peak_summed_rss_bytes'])
                reason = guard.update(now, available, stall, swap_rate)
                if reason:
                    raise MemoryError(reason)
                time.sleep(1)
            if trainer.returncode != 0:
                raise RuntimeError('Trainer/evaluator failed; inspect trainer.log')
    except BaseException as error:
        result['error'] = repr(error)
        raise
    finally:
        stop_child(trainer)
        Path(environment['PPO_STOP_FILE']).touch()
        if unity is not None:
            try:
                unity.wait(timeout=60)
            except subprocess.TimeoutExpired:
                result['forced_editor_shutdown'] = True
                stop_child(unity)
        result.update(wall_seconds=time.monotonic()-started,
                      trainer_exit=trainer.poll() if trainer else None,
                      editor_exit=unity.poll() if unity else None)
        write_json(directory / 'run.json', result)
    if result['editor_exit'] != 0 or result.get('forced_editor_shutdown'):
        raise RuntimeError('Unity did not close normally; inspect run.json')
    result['steady_steps_per_second'] = training_timing((directory / 'trainer.log').read_text())
    write_json(directory / 'run.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--unity', type=Path, default=Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity')
    parser.add_argument('--output', type=Path, required=True, help='New directory under ROS1/build')
    parser.add_argument('--steps', type=int, default=10000, help='Steps per training chunk, minimum 5000')
    parser.add_argument('--episodes', type=int, default=20)
    parser.add_argument('--timeout', type=int, default=3600, help='Wall seconds per phase')
    args = parser.parse_args()
    output = args.output.resolve()
    if ROOT / 'ROS1/build' not in output.parents or output.exists():
        parser.error('Use a new output directory under ROS1/build')
    if args.steps < 5000 or args.episodes < 1 or args.timeout < 1:
        parser.error('Require steps >= 5000, episodes >= 1 and positive timeout')
    if not args.unity.is_file():
        parser.error('Install Unity 6000.6.0f1 or specify --unity')
    with socket.socket() as probe:
        if probe.connect_ex(('127.0.0.1', 5004)) == 0:
            parser.error('ML-Agents port 5004 is occupied; do not share with active training')
    output.mkdir(parents=True)
    manifest = dict(started=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        platform=platform.platform(), cpu=platform.processor(), logical_cpus=psutil.cpu_count(),
        physical_cpus=psutil.cpu_count(logical=False), ram_bytes=psutil.virtual_memory().total,
        python=sys.version, steps_per_chunk=args.steps, episodes_per_stage=args.episodes,
        versions={name: importlib.metadata.version(name) for name in
                  ('mlagents', 'mlagents-envs', 'torch', 'numpy', 'onnx', 'onnxruntime', 'psutil')},
        source_sha256={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in [*TRAINING.rglob('*.py'), TRAINING / 'ppo_curriculum.yaml',
                                 *ROOT.glob('Unity/Assets/PPO/**/*.cs'),
                                 *ROOT.glob('Unity/Assets/Scripts/Sensors/*.cs'),
                                 ROOT / 'Unity/Assets/PPO/AvoidanceTraining.unity']})
    write_json(output / 'manifest.json', manifest)
    project = output / 'unity'
    for name in ('Assets', 'Packages', 'ProjectSettings'):
        shutil.copytree(ROOT / 'Unity' / name, project / name)
    config = yaml.safe_load((TRAINING / 'ppo_curriculum.yaml').read_text())
    config['torch_settings']['device'] = 'cpu'
    settings = config['behaviors']['DronePolicyPilot']
    settings.update(summary_freq=1000, checkpoint_interval=5000)
    summary = dict(status='running', phases={})
    write_json(output / 'summary.json', summary)
    try:
        for label, stage in [('train', 2), ('resume', 2), ('eval-stage-1', 1), ('eval-stage-2', 2)]:
            directory = output / label
            environment = dict(os.environ, CUDA_VISIBLE_DEVICES='', PYTHONUNBUFFERED='1',
                PPO_PILOT='cnn', PPO_SHARED_GRID='48', PPO_DYNAMIC='1', PPO_ARENAS='1',
                PPO_CURRICULUM_STAGE=str(stage), PPO_TRAINING_SEED='22',
                PPO_STOP_FILE=str(directory / 'stop.request'))
            if label in ('train', 'resume'):
                settings['max_steps'] = args.steps * (2 if label == 'resume' else 1)
                config_path = output / (label + '.yaml')
                config_path.write_text(yaml.safe_dump(config))
                command = [str(Path(sys.executable).with_name('mlagents-learn')), str(config_path),
                    '--run-id', 'cpu-benchmark', '--results-dir', str(output / 'results'),
                    '--seed', '22', '--timeout-wait', '300']
                if label == 'resume':
                    command.append('--resume')
            else:
                command = [sys.executable, str(TRAINING / 'evaluate_curriculum.py'),
                    str(output / 'results/cpu-benchmark/DronePolicyPilot.onnx'),
                    str(output / (label + '-episodes')), '--stage', str(stage), '--seed', '101',
                    '--episodes', str(args.episodes)]
            editor = [str(args.unity.resolve()), '-batchmode', '-nographics', '-projectPath', str(project),
                '-executeMethod', 'DroneSorting.PPO.EditorTools.HeadlessTraining.Run',
                '-logFile', str(directory / 'unity.log')]
            print('Starting', label, flush=True)
            summary['phases'][label] = run_pair(command, editor, directory, environment, args.timeout)
            if label.startswith('eval-'):
                evaluation = json.loads((output / (label + '-episodes/evaluation.json')).read_text())
                summary['phases'][label]['evaluation'] = dict(
                    episodes=len(evaluation['episodes']), by_scenario=evaluation['by_scenario'])
            write_json(output / 'summary.json', summary)
        summary['status'] = 'completed'
    except BaseException as error:
        summary.update(status='failed', error=repr(error))
        raise
    finally:
        write_json(output / 'summary.json', summary)
    print('Benchmark complete:', output / 'summary.json')


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(130))
    main()
