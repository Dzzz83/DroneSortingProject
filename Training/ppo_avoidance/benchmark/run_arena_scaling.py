"""Compare one/two CPU arenas from identical v2 weights; never advance curriculum."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys

import psutil
import torch
import yaml

from run_cpu import ROOT, TRAINING, run_pair, write_json


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def saved_step(checkpoint):
    saved = torch.load(checkpoint, map_location='cpu', weights_only=False)
    return int(saved['global_step']['_GlobalSteps__global_step'].item())


def verify(checkpoint, model, config, fixtures, output):
    command = [sys.executable, str(TRAINING / 'verify_export.py'), str(checkpoint), str(model),
               str(output), '--trainer-config', str(config), '--contract', 'shared_move_wait_v2']
    if fixtures:
        command += ['--fixtures', str(fixtures)]
    with output.with_suffix('.log').open('x') as log:
        subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
    return json.loads((output / 'result.json').read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidate', type=Path,
                        help='Transferred frozen candidate: checkpoint.pt, model.onnx and trainer.yaml')
    parser.add_argument('--fixtures', type=Path, help='Matching recorded action-fixtures.npz')
    parser.add_argument('--output', type=Path, required=True, help='New output under ROS1/build')
    parser.add_argument('--unity', type=Path, default=Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity')
    args = parser.parse_args()
    output = args.output.resolve()
    candidate = args.candidate.resolve() if args.candidate else output / "initial-model"
    if bool(args.candidate) != bool(args.fixtures):
        parser.error("Supply both --candidate and --fixtures, or neither")
    if ROOT / 'ROS1/build' not in output.parents or output.exists():
        parser.error('Use a new output under ROS1/build')
    inputs = [args.unity]
    if args.candidate:
        inputs += [candidate / 'checkpoint.pt', candidate / 'model.onnx', candidate / 'trainer.yaml', args.fixtures]
    for path in inputs:
        if not path.is_file():
            parser.error('Missing input: ' + str(path))
    with socket.socket() as probe:
        if probe.connect_ex(('127.0.0.1', 5004)) == 0:
            parser.error('ML-Agents port occupied; do not share an active experiment')
    memory = psutil.virtual_memory()
    if memory.available < max(512 * 2**20, memory.total * .05):
        parser.error('Insufficient available RAM')
    output.mkdir(parents=True)
    if not args.candidate:
        # Both trials restore this same random network. No active experiment
        # transfer is required for a CPU throughput comparison.
        with (output / 'initial-model.log').open('x') as log:
            subprocess.run([sys.executable, str(TRAINING / 'preflight_model.py'), str(candidate)],
                cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
        args.fixtures = candidate / 'fixtures.npz'
    config = yaml.safe_load((candidate / 'trainer.yaml').read_text())
    config['torch_settings']['device'] = 'cpu'
    start = saved_step(candidate / 'checkpoint.pt')
    config['behaviors']['DronePolicyPilot'].update(max_steps=start + 5000, summary_freq=1000)
    config_path = output / 'trainer.yaml'
    config_path.write_text(yaml.safe_dump(config))
    manifest = dict(start_step=start, target=start + 5000, seed=22, arenas=[1, 2],
        contract='shared_move_wait_v2', reward_schedule='loop_recovery_v2',
        input_sha256={str(p): sha256(p) for p in
                      (candidate / 'checkpoint.pt', candidate / 'model.onnx', candidate / 'trainer.yaml', args.fixtures)},
        config=config, source_sha256={str(p.relative_to(ROOT)): sha256(p)
            for p in [*TRAINING.rglob('*.py'), *ROOT.glob('Unity/Assets/PPO/**/*.cs'),
                      *ROOT.glob('Unity/Assets/Scripts/Sensors/*.cs')]})
    write_json(output / 'manifest.json', manifest)
    summary = dict(status='checking', phases={}, note='Throughput only; not curriculum or policy acceptance')
    write_json(output / 'summary.json', summary)
    try:
        summary['initial_restore'] = verify(candidate / 'checkpoint.pt', candidate / 'model.onnx',
            config_path, args.fixtures, output / 'initial-restore')
        project = output / 'unity'
        for name in ('Assets', 'Packages', 'ProjectSettings'):
            shutil.copytree(ROOT / 'Unity' / name, project / name)
        for arenas in (1, 2):
            label = 'arenas-%d' % arenas
            results = output / label / 'results'
            behavior = results / label / 'DronePolicyPilot'
            behavior.mkdir(parents=True)
            shutil.copy2(candidate / 'checkpoint.pt', behavior / 'checkpoint.pt')
            shutil.copy2(candidate / 'model.onnx', behavior.parent / 'DronePolicyPilot.onnx')
            phase = output / (label + '-launch')
            environment = dict(os.environ, CUDA_VISIBLE_DEVICES='', PYTHONUNBUFFERED='1',
                PPO_PILOT='cnn', PPO_SHARED_GRID='48', PPO_DYNAMIC='1', PPO_ARENAS=str(arenas),
                PPO_CONTRACT='shared_move_wait_v2', PPO_REWARD_SCHEDULE='loop_recovery_v2',
                PPO_CURRICULUM_STAGE='2', PPO_TRAINING_SEED='22', PPO_STOP_FILE=str(phase / 'stop.request'))
            command = [str(Path(sys.executable).with_name('mlagents-learn')), str(config_path),
                '--run-id', label, '--results-dir', str(results), '--seed', '22', '--resume', '--timeout-wait', '300']
            editor = [str(args.unity.resolve()), '-batchmode', '-nographics', '-projectPath', str(project),
                '-executeMethod', 'DroneSorting.PPO.EditorTools.HeadlessTraining.Run', '-logFile', str(phase / 'unity.log')]
            summary['status'] = label
            write_json(output / 'summary.json', summary)
            measured = run_pair(command, editor, phase, environment, 1800)
            final_step = saved_step(behavior / 'checkpoint.pt')
            if not start + 5000 <= final_step < start + 5512:
                raise RuntimeError('Unexpected benchmark checkpoint boundary')
            if measured['steady_steps_per_second'] is None:
                raise RuntimeError('Insufficient trainer summaries to measure throughput')
            measured['final_step'] = final_step
            measured['restore'] = verify(behavior / 'checkpoint.pt', behavior.parent / 'DronePolicyPilot.onnx',
                config_path, None, output / (label + '-restore'))
            summary['phases'][label] = measured
            write_json(output / 'summary.json', summary)
        one = summary['phases']['arenas-1']['steady_steps_per_second']
        two = summary['phases']['arenas-2']['steady_steps_per_second']
        summary.update(status='completed', two_over_one=two / one,
                       interpretation='Exclude cold-import startup; no learning-quality or thermal-endurance conclusion')
    except BaseException as error:
        summary.update(status='failed', error=repr(error))
        raise
    finally:
        write_json(output / 'summary.json', summary)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(130))
    main()
