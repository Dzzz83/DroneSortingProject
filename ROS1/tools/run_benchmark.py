"""Run a frozen, rotating matrix of independent loaded warehouse trials."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import platform
import signal
import subprocess
import sys
import uuid

ALGORITHMS = ('astar', 'dstar_lite', 'heuristic', 'ppo', 'transformer')


def schedule(experiment, algorithms, speeds, repetitions):
    slots = []
    for speed in speeds:
        for index in range(repetitions):
            offset = index % len(algorithms)
            for algorithm in algorithms[offset:] + algorithms[:offset]:
                name = f'{speed}mps-{index+1:03d}-{algorithm}'
                slots.append(dict(name=name, run_id=str(uuid.uuid5(experiment, name)),
                                  algorithm=algorithm, speed=speed, repetition=index+1))
    return slots


def conditions(project):
    assets = project / 'Assets'
    paths = [assets / 'Scenes/TwoWarehouseDelivery.unity',
             project / 'ProjectSettings/TimeManager.asset',
             project / 'ProjectSettings/DynamicsManager.asset',
             project / 'ProjectSettings/ProjectVersion.txt',
             project / 'Packages/manifest.json',
             Path('ROS1/package/models/ppo_traffic.onnx'),
             Path('ROS1/package/models/ppo_history_step.onnx'),
             Path('ROS1/package/models/ppo_history_head.onnx')]
    for folder, pattern in [(assets / 'Scripts', '*.cs'), (assets / 'Editor', '*.cs'),
                            (assets / 'Prefabs', '*.prefab'), (Path('ROS1/package'), '*.py'),
                            (Path('ROS1/package/launch'), '*.launch'),
                            (Path('ROS1/package/config'), '*.yaml')]:
        paths.extend(folder.rglob(pattern))
    for name in ('run_speed_trial', 'observe_speed_trial', 'analyze_speed_trial',
                 'verify_warehouse', 'analyze_run', 'analyze_planning_trial', 'run_benchmark'):
        paths.append(Path(f'ROS1/tools/{name}.py'))
    return dict(project=str(project.resolve()), host=platform.node(), os=platform.platform(),
                cpu=next((s for s in Path('/proc/cpuinfo').read_text().splitlines()
                          if s.startswith('model name')), platform.machine()),
                revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
                sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths})


def launch(command, log):
    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        return child.wait()
    except KeyboardInterrupt:
        child.terminate()
        child.wait()
        raise


def interrupt(signum, frame):
    raise KeyboardInterrupt


def run(args):
    folder = args.output
    manifest = folder / 'manifest.json'
    previous = json.loads(manifest.read_text()) if args.resume else None
    experiment = args.experiment or (uuid.UUID(previous['experiment_id']) if previous else uuid.uuid4())
    slots = schedule(experiment, args.algorithms, args.speeds, args.repetitions)
    plan = dict(version=1, experiment_id=str(experiment), source='coupled_ros_unity',
                conditions=conditions(args.project), timeout=args.timeout, developer=args.developer,
                record=args.record, slots=slots)
    if previous and plan != previous:
        raise ValueError('Matrix or frozen conditions changed. Use a fresh experiment.')
    if args.dry_run:
        print(json.dumps(plan, indent=2))
        return
    if not args.resume:
        folder.mkdir(parents=True, exist_ok=False)
        manifest.write_text(json.dumps(plan, indent=2))
    with (folder / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        for slot in slots:
            trial = folder / slot['name']
            # A directory reserves the attempt even if the process died before
            # writing its configuration. Never replace or silently retry it.
            if trial.exists():
                continue
            if conditions(args.project) != plan['conditions']:
                raise ValueError('Frozen conditions changed before ' + slot['name'])
            command = [sys.executable, 'ROS1/tools/run_speed_trial.py', slot['algorithm'],
                       str(trial), '--project', str(args.project), '--speed', str(slot['speed']),
                       '--experiment', str(experiment), '--run-id', slot['run_id'],
                       '--timeout', str(args.timeout), '--developer', args.developer]
            if args.record:
                command.append('--record')
            with (folder / (slot['name'] + '.log')).open('a') as log:
                code = launch(command, log)
            print(slot['name'], code, flush=True)
            if not trial.exists():
                raise RuntimeError(f'Trial refused before launch. Inspect {slot["name"]}.log')
            (trial / 'exit.json').write_text(json.dumps(code))
            if conditions(args.project) != plan['conditions']:
                (trial / 'conditions-changed').touch()
                raise ValueError('Frozen conditions changed during ' + slot['name'])
            if not (trial / 'results.json').exists():
                raise RuntimeError('Unconfirmed cleanup. Inspect trial before resuming.')
    print('Matrix finished', experiment)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--project', type=Path, default=Path('Unity'))
    parser.add_argument('--algorithms', nargs='+', choices=ALGORITHMS, required=True)
    parser.add_argument('--speeds', nargs='+', type=float, required=True)
    parser.add_argument('--repetitions', type=int, required=True)
    parser.add_argument('--timeout', type=int, default=740)
    parser.add_argument('--experiment', type=uuid.UUID)
    parser.add_argument('--developer', default='local')
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if args.repetitions < 1 or args.timeout < 1 or not args.developer.strip():
        parser.error('Provide positive repetitions and timeout and a nonempty developer label')
    if 'transformer' in args.algorithms and min(args.speeds) < 1.2:
        parser.error('Transformer requires at least 1.2 m/s')
    if 'ppo' in args.algorithms and min(args.speeds) < .6:
        parser.error('traffic_v1 requires at least 0.6 m/s')
    if not all(0 < speed <= 2 for speed in args.speeds):
        parser.error('Speeds must be in (0, 2] m/s')
    if len(set(args.algorithms)) != len(args.algorithms) or len(set(args.speeds)) != len(args.speeds):
        parser.error('Duplicate algorithms or speeds')
    signal.signal(signal.SIGTERM, interrupt)
    run(args)
