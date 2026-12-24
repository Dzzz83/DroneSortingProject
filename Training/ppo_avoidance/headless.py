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
from memory_pressure import GUARD_SETTINGS, MemoryPressureGuard, memory_stall_percent


def interrupt(signum, frame):
    """Route termination through the same owned-child cleanup as Ctrl-C."""
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('train', 'eval', 'check', 'probe', 'scenario-check', 'curriculum-eval'))
    parser.add_argument('--unity', type=Path, default=Path.home() / 'Unity/Hub/Editor/6000.6.0f1/Editor/Unity')
    parser.add_argument('--project', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='New directory for this attempt')
    parser.add_argument('--pilot', choices=('cnn', 'mlp'))
    parser.add_argument('--shared-grid', choices=('48', '64'), help='Opt-in real voxel CNN sensing (Checkpoint 3)')
    parser.add_argument('--dynamic', action='store_true', help='Seeded traffic and timed Move/Wait episodes; requires shared grid 48')
    parser.add_argument('--reward-schedule', choices=('baseline', 'stage2_reward_v1', 'loop_recovery_v2'), default='baseline')
    parser.add_argument('--contract', choices=('shared_move_wait_v1', 'shared_move_wait_v2'), default='shared_move_wait_v1')
    parser.add_argument('--stage', type=int, choices=range(1, 7), help='Curriculum stage; requires --dynamic')
    parser.add_argument('--training-seed', type=int, default=17)
    parser.add_argument('--arenas', type=int, choices=(1, 2), help='Pilot arena count; defaults to 2')
    parser.add_argument('--run-id')
    parser.add_argument('--results-dir', type=Path, default=Path('ROS1/build/ppo-pilot-results'))
    parser.add_argument('--config', type=Path, default=Path('Training/ppo_avoidance/ppo_pilot.yaml'))
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--timeout', type=float, default=600)
    parser.add_argument('--memory-guard', action='store_true',
                        help='Stop for sustained low available RAM with active stalls, or critically low RAM')
    parser.add_argument('--max-task-swap-mib', type=float, help=argparse.SUPPRESS)
    args, extra = parser.parse_known_args()
    signal.signal(signal.SIGTERM, interrupt)
    project = args.project.resolve()
    if not (project / 'Assets').is_dir():
        parser.error('--project must name an existing Unity project')
    if (project / 'Temp/UnityLockfile').exists():
        parser.error('Project is locked; use a closed or isolated project')
    if args.arenas and not args.pilot:
        parser.error('--arenas requires --pilot')
    if args.shared_grid and args.pilot != 'cnn':
        parser.error('--shared-grid requires --pilot cnn')
    if args.dynamic and (args.pilot != 'cnn' or args.shared_grid != '48'):
        parser.error('--dynamic requires --pilot cnn --shared-grid 48')
    if args.contract == 'shared_move_wait_v2' and not args.dynamic:
        parser.error('v2 requires --dynamic')
    if (args.reward_schedule == 'loop_recovery_v2') != (args.contract == 'shared_move_wait_v2'):
        parser.error('loop_recovery_v2 requires the v2 contract and vice versa')
    if args.reward_schedule != 'baseline' and not args.dynamic:
        parser.error('--reward-schedule requires --dynamic')
    if args.mode == 'scenario-check' and not args.dynamic:
        parser.error('scenario-check requires --dynamic')
    if args.stage and not args.dynamic:
        parser.error('--stage requires --dynamic')
    if args.mode == 'curriculum-eval' and not args.stage:
        parser.error('curriculum-eval requires --stage')
    if args.mode == 'eval' and args.dynamic:
        parser.error('Dynamic outcomes require curriculum-eval, not the legacy evaluator')
    if args.timeout <= 0:
        parser.error('--timeout must be positive')
    if args.max_task_swap_mib is not None:
        parser.error('Swap occupancy is not a pressure signal; use --memory-guard')
    if args.mode == 'train' and not args.run_id:
        parser.error('train requires --run-id')
    if args.mode == 'train' and args.config.name == 'ppo_pilot.yaml' and not args.pilot:
        parser.error('The pilot config requires --pilot cnn or --pilot mlp')
    if args.run_id and (Path(args.run_id).name != args.run_id or args.run_id in ('.', '..')):
        parser.error('--run-id must be one directory name')
    with socket.socket() as probe:
        if probe.connect_ex(('127.0.0.1', 5004)) == 0:
            parser.error('ML-Agents port 5004 is occupied; refusing a shared session')
    if args.memory_guard and psutil.virtual_memory().available < max(512 * 2**20, psutil.virtual_memory().total * .05):
        parser.error('Insufficient available RAM before launch; preserve evidence and retry later')
    if args.mode == 'train':
        run = args.results_dir / args.run_id
        if run.exists() != args.resume:
            parser.error('Choose a new run ID, or --resume for an existing run')
        command = [str(Path(sys.executable).with_name('mlagents-learn')), str(args.config),
                   '--run-id', args.run_id, '--results-dir', str(args.results_dir),
                   '--timeout-wait', '120', '--seed', str(args.training_seed)]
        if args.resume:
            command.append('--resume')
    else:
        script = {'eval': 'evaluate.py', 'check': 'check_memory.py', 'probe': 'probe.py',
                  'scenario-check': 'check_scenarios.py', 'curriculum-eval': 'evaluate_curriculum.py'}[args.mode]
        command = [sys.executable, str(Path(__file__).with_name(script))]
        if args.mode == 'scenario-check':
            command.extend(['--reward-schedule', args.reward_schedule, '--contract', args.contract])
        if args.mode == 'curriculum-eval':
            command.extend(['--stage', str(args.stage), '--contract', args.contract])
        if args.mode == 'eval' and args.pilot:
            command.append('--pilot')
    command.extend(extra)
    args.output.mkdir(parents=True, exist_ok=False)
    output = args.output.resolve()
    stop_file = output / 'stop.request'
    env = dict(os.environ, PYTHONUNBUFFERED='1', PPO_STOP_FILE=str(stop_file))
    env['PPO_CONTRACT'] = args.contract
    env['PPO_REWARD_SCHEDULE'] = args.reward_schedule
    env.pop('PPO_CURRICULUM_STAGE', None)
    env['PPO_TRAINING_SEED'] = str(args.training_seed)
    if args.stage:
        env['PPO_CURRICULUM_STAGE'] = str(args.stage)
    env.pop('PPO_DYNAMIC', None)
    if args.dynamic:
        env['PPO_DYNAMIC'] = '1'
    env.pop('PPO_ARENAS', None)
    if args.arenas:
        env['PPO_ARENAS'] = str(args.arenas)
    env.pop('PPO_SHARED_GRID', None)
    if args.shared_grid:
        env['PPO_SHARED_GRID'] = args.shared_grid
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
                  shared_grid=args.shared_grid, dynamic=args.dynamic, stage=args.stage,
                  reward_schedule=args.reward_schedule, contract=args.contract,
                  training_seed=args.training_seed, arenas=args.arenas or (2 if args.pilot else None),
                  python=sys.version, versions=versions, peak_summed_rss_bytes=0,
                  peak_compute_vram_mib=0, peak_task_swap_bytes=0,
                  memory_guard=GUARD_SETTINGS if args.memory_guard else None,
                  timed_out=False, forced_editor_shutdown=False)
    swap_start = psutil.swap_memory()
    sources = [*Path(__file__).parent.glob('*.py'), *project.glob('Assets/PPO/**/*.cs'),
               *project.glob('Assets/Scripts/Sensors/*.cs'),
               Path('ROS1/package/python/drone_sorting/mapping/ppo_pilot_policy.py')]
    report['source_sha256'] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in sources}
    report['source_revision'] = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip()
    if args.mode == 'train':
        report['trainer_config'] = args.config.read_text()
    trainer = editor = None
    started = time.monotonic()
    guard = MemoryPressureGuard(psutil.virtual_memory().total) if args.memory_guard else None
    previous_sample_time, previous_swap_in = started, swap_start.sin
    # Cooperating launchers cannot share a project even before Unity creates its lock.
    with (project / '.ppo-launch.lock').open('a') as lock, (output / 'trainer.log').open('w') as log:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            trainer = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
            editor = subprocess.Popen(editor_command, env=env, stdout=log, stderr=subprocess.STDOUT)
            report['owned_processes'] = [dict(pid=child.pid, create_time=psutil.Process(child.pid).create_time())
                                         for child in (trainer, editor)]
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
                rss, task_swap = 0, 0
                process_memory = []
                pids = {process.pid for process in processes}
                for process in processes:
                    try:
                        memory = process.memory_full_info()
                        rss += memory.rss
                        task_swap += memory.swap
                        process_memory.append(dict(pid=process.pid, create_time=process.create_time(), name=process.name(),
                            rss_bytes=memory.rss, swap_bytes=memory.swap,
                            private_bytes=getattr(memory, 'uss', None),
                            proportional_bytes=getattr(memory, 'pss', None)))
                    except psutil.NoSuchProcess:
                        pass
                swap = psutil.swap_memory()
                now = time.monotonic()
                available = psutil.virtual_memory().available
                stall_percent = memory_stall_percent()
                interval = now - previous_sample_time
                swap_in_rate = max(0, swap.sin - previous_swap_in) / interval if interval > 0 else 0.
                previous_sample_time, previous_swap_in = now, swap.sin
                report['peak_task_swap_bytes'] = max(report['peak_task_swap_bytes'], task_swap)
                with (output / 'resources.jsonl').open('a') as resources:
                    resources.write(json.dumps(dict(wall_seconds=now - started,
                        summed_rss_bytes=rss, task_swap_bytes=task_swap,
                        available_ram_bytes=available, memory_stall_percent=stall_percent,
                        swap_in_bytes_s=swap_in_rate, processes=process_memory,
                        host_swap_in_bytes=swap.sin - swap_start.sin,
                        host_swap_out_bytes=swap.sout - swap_start.sout)) + '\n')
                report['peak_summed_rss_bytes'] = max(report['peak_summed_rss_bytes'], rss)
                reason = guard.update(now, available, stall_percent, swap_in_rate) if guard else None
                if reason:
                    raise MemoryError(reason)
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
            swap_end = psutil.swap_memory()
            report['host_swap_in_bytes'] = swap_end.sin - swap_start.sin
            report['host_swap_out_bytes'] = swap_end.sout - swap_start.sout
            report['wall_seconds'] = time.monotonic() - started
            (output / 'run.json').write_text(json.dumps(report, indent=2) + '\n')
    if report.get('trainer_exit') != 0 or report.get('editor_exit') != 0:
        raise SystemExit('Pilot failed; inspect ' + str(output))


if __name__ == '__main__':
    main()
