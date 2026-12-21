"""Own a scratch curriculum experiment; stop at any failed cap or tool failure.

Run with the pinned pilot Python from the repository root. Each subprocess uses
headless.py's bounded Editor/trainer ownership. Resume checks source hashes and
uses the saved optimizer/checkpoint, never deployed Round 6 weights.
--start-from-checkpoint only prepares and verifies the revised Stage 2 run.
"""
import argparse
import copy
import fcntl
import hashlib
import json
from pathlib import Path
import signal
import shutil
import subprocess
import sys

import torch
import yaml

from curriculum import CONTRACT, STAGES, evaluation_passes, paired_evaluations_pass
from memory_pressure import GUARD_SETTINGS

DIRECTORY = Path(__file__).resolve().parent
MONITORING_SOURCES = {'headless.py', 'run_curriculum.py', 'memory_pressure.py',
                      'test_curriculum_runner.py', 'test_memory_pressure.py'}


def write_json(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    temporary.replace(path)


def source_hashes(project):
    sources = [*DIRECTORY.glob('*.py'), DIRECTORY / 'ppo_curriculum.yaml',
               *project.glob('Assets/PPO/**/*.cs'), *project.glob('Assets/Scripts/Sensors/*.cs'),
               project / 'Assets/PPO/AvoidanceTraining.unity',
               Path('ROS1/package/python/drone_sorting/mapping/ppo_pilot_policy.py')]
    return {str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest() for path in sources}


def checkpoint_step(path):
    if not path.exists():
        return 0
    saved = torch.load(path, map_location='cpu', weights_only=False)
    return int(saved['global_step']['_GlobalSteps__global_step'].item())


def snapshot_sources(root, hashes):
    snapshot = root / 'sources'
    snapshot.mkdir(exist_ok=True)
    for source, digest in hashes.items():
        shutil.copy2(source, snapshot / (digest + Path(source).suffix))


def revise_monitoring(root, manifest, current_hashes, reason):
    """Archive the old manifest; permit only an explicit launcher/monitor change.

    Policy, Unity, contract and trainer-config edits still require a separate
    experiment. Existing attempts and their source snapshots are never changed.
    """
    previous = manifest['source_sha256']
    changed = {path for path in previous.keys() | current_hashes.keys()
               if previous.get(path) != current_hashes.get(path)}
    if not changed or any(Path(path).parent != DIRECTORY or Path(path).name not in MONITORING_SOURCES
                          for path in changed):
        raise RuntimeError('Monitoring revision permits only launcher, monitor and their test changes')
    revisions = root / 'monitoring-revisions'
    revisions.mkdir(exist_ok=True)
    revision = revisions / ('%03d' % (len(list(revisions.iterdir())) + 1))
    revision.mkdir()
    shutil.copy2(root / 'manifest.json', revision / 'previous-manifest.json')
    shutil.copy2(root / 'state.json', revision / 'previous-state.json')
    checkpoint = root / 'results' / root.name / 'DronePolicyPilot/checkpoint.pt'
    record = dict(reason=reason, changed_sources=sorted(changed),
                  checkpoint_step=checkpoint_step(checkpoint),
                  checkpoint_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest())
    write_json(revision / 'revision.json', record)
    manifest = copy.deepcopy(manifest)
    manifest.pop('max_task_swap_mib', None)
    manifest.pop('swap_grace_seconds', None)
    manifest.update(source_sha256=current_hashes, memory_guard=GUARD_SETTINGS,
                    monitoring_revision=str(revision))
    snapshot_sources(root, current_hashes)
    write_json(root / 'manifest.json', manifest)
    return manifest


def chunk_target(stage_start, step, chunk_steps, cap):
    # Resume the remainder of an interrupted chunk rather than adding a fresh
    # full chunk and delaying its already scheduled evaluation.
    completed_chunks = max(0, step - stage_start) // chunk_steps
    return min(cap, stage_start + (completed_chunks + 1) * chunk_steps)


def run_owned(command, log):
    """SIGINT reaches the launcher first so it saves and closes its own children."""
    with log.open('w') as stream:
        child = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT)
        try:
            result = child.wait()
        except BaseException:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=90)
            except subprocess.TimeoutExpired:
                child.terminate()
                child.wait(timeout=30)
            raise
    if result:
        raise RuntimeError('Command failed (%s); inspect %s' % (result, log))


def interrupt(signum, frame):
    raise KeyboardInterrupt


# Identity frozen in the 2026-12-21 pause snapshot. This import mode is specific
# to the approved two-chunk comparison, not a general curriculum migration.
PARENT_STEP = 300_056
PARENT_SHA256 = 'b2b6c6f1c36d40ea0055f452fd58201eee6665ccee6519fe4bb3f8beac26e55a'
PARENT_MODEL_SHA256 = '2b65212d35ede7151b05e040f4c8d0ddbd3e3fb894e7648a8c41b79d995db342'
REWARD_SCHEDULES = {
    'baseline': dict(time_per_second=-.01, progress_per_metre=.02,
                     rejection_per_physics_step=-.02, goal=1, timeout=-1, contact=-1),
    'stage2_reward_v1': dict(time_per_second=-.01, progress_per_metre=.05,
                            rejection_per_second=-.05, goal=2, timeout=-2, contact=-3),
}


def file_sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def experiment_paths(root):
    run = root / 'results' / root.name
    return run / 'DronePolicyPilot/checkpoint.pt', run / 'DronePolicyPilot.onnx'


def verify_candidate(checkpoint, model, fixtures, config, output):
    run_owned([sys.executable, str(DIRECTORY / 'verify_export.py'), str(checkpoint),
               str(model), str(output), '--fixtures', str(fixtures),
               '--trainer-config', str(config)], output.with_suffix('.log'))


def prepare_reward_experiment(root, manifest, parent):
    """Import the entire accepted checkpoint and verify it; never launch training."""
    parent = parent.resolve()
    if parent.parent.name != 'attempt-003-stage-1' or file_sha256(parent) != PARENT_SHA256:
        raise RuntimeError('Wrong parent: expected the accepted 300,056-step Stage 1 checkpoint')
    if checkpoint_step(parent) != PARENT_STEP:
        raise RuntimeError('Parent step differs from the pause record')
    source = parent.parent
    parent_manifest = json.loads((source.parent / 'manifest.json').read_text())
    if parent_manifest['contract'] != CONTRACT or parent_manifest['trainer_config'] != manifest['trainer_config']:
        raise RuntimeError('Parent contract or trainer settings differ')
    if file_sha256(source / 'model.onnx') != PARENT_MODEL_SHA256:
        raise RuntimeError('Parent export differs from the pause record')
    reports = [json.loads((source / ('eval-stage-1-seed-%d' % seed) / 'evaluation.json').read_text())
               for seed in (101, 102)]
    if not paired_evaluations_pass(reports, 1, [101, 102]) or reports[0]['model_sha256'] != PARENT_MODEL_SHA256:
        raise RuntimeError('Parent Stage 1 evidence is missing or fails acceptance')
    imported = root / 'parent'
    imported.mkdir()
    evidence_hashes = {}
    for seed in (101, 102):
        for name in ('evaluation.json', 'action-fixtures.npz'):
            evidence = source / ('eval-stage-1-seed-%d' % seed) / name
            destination = imported / ('stage-1-seed-%d-%s' % (seed, name))
            shutil.copy2(evidence, destination)
            evidence_hashes[destination.name] = file_sha256(destination)
    checkpoint, model = experiment_paths(root)
    checkpoint.parent.mkdir(parents=True)
    shutil.copy2(parent, checkpoint)
    shutil.copy2(source / 'model.onnx', model)
    if file_sha256(checkpoint) != PARENT_SHA256:
        raise RuntimeError('Imported checkpoint checksum differs')
    config = imported / 'trainer.yaml'
    config.write_text(yaml.safe_dump(manifest['trainer_config'], sort_keys=False))
    for seed in (101, 102):
        verify_candidate(checkpoint, model, imported / ('stage-1-seed-%d-action-fixtures.npz' % seed),
                         config, imported / ('export-check-seed-%d' % seed))
    manifest.update(experiment='stage2_reward_v1', reward_schedule='stage2_reward_v1',
                    rewards=REWARD_SCHEDULES['stage2_reward_v1'],
                    parent=dict(checkpoint=str(parent), checkpoint_sha256=PARENT_SHA256,
                                model_sha256=PARENT_MODEL_SHA256, step=PARENT_STEP,
                                manifest_sha256=file_sha256(source.parent / 'manifest.json'),
                                evidence_sha256=evidence_hashes),
                    stage2_start_step=PARENT_STEP, targets=[400_056, 500_056], training_seeds=[21, 22])
    write_json(root / 'manifest.json', manifest)
    state = dict(stage=2, stage_start_step=PARENT_STEP, step=PARENT_STEP, status='prepared',
                 completed_chunks=[], pending=None)
    write_json(root / 'state.json', state)
    return state


def unused_attempt_path(directory, label):
    """Preserve interrupted launches and traces when explicitly resuming."""
    candidate = directory / label
    retry = 0
    while (candidate.exists() or candidate.with_suffix('.log').exists()
           or candidate.with_name(candidate.name + '-launch').exists()):
        retry += 1
        candidate = directory / ('%s-retry-%d' % (label, retry))
    return candidate


def validate_complete_evaluation(report, stage, seed, model_hash):
    # Gate failures (including contacts) are data, while incomplete or malformed
    # evidence must stop execution before another chunk can begin.
    normalized = copy.deepcopy(report)
    for episode in normalized.get('episodes', []):
        if episode.get('outcome') not in ('goal', 'timeout', 'contact'):
            raise RuntimeError('Unknown evaluation outcome')
        episode['outcome'] = 'goal'
    if report.get('model_sha256') != model_hash or not evaluation_passes(normalized, stage, seed):
        raise RuntimeError('Incomplete, malformed or mismatched evaluation evidence')


def run_reward_experiment(project, root, manifest, state):
    """Two fixed Stage 2 chunks, with durable evaluation progress on resume."""
    checkpoint, model = experiment_paths(root)
    common = ['--project', str(project), '--pilot', 'cnn', '--shared-grid', '48',
              '--arenas', '1', '--dynamic', '--memory-guard', '--reward-schedule', 'stage2_reward_v1']
    if state['status'] == 'review_required':
        return
    try:
        while len(state['completed_chunks']) < 2:
            if source_hashes(project) != manifest['source_sha256']:
                raise RuntimeError('Experiment sources changed during execution')
            index = len(state['completed_chunks'])
            target, seed = manifest['targets'][index], manifest['training_seeds'][index]
            if state['pending'] is None:
                expected = (state['completed_chunks'][-1]['checkpoint_sha256']
                            if state['completed_chunks'] else manifest['parent']['checkpoint_sha256'])
                if not checkpoint.is_file() or file_sha256(checkpoint) != expected:
                    raise RuntimeError('Working checkpoint differs from the verified candidate')
                directory = root / ('attempt-%03d-stage-2' % index)
                directory.mkdir()
                state['pending'] = dict(directory=str(directory), target=target, training_seed=seed,
                                        evaluations={}, frozen=False)
                write_json(root / 'state.json', state)
            pending = state['pending']
            directory = Path(pending['directory'])
            config = copy.deepcopy(manifest['trainer_config'])
            config['behaviors']['DronePolicyPilot']['max_steps'] = target
            config_path = directory / 'trainer.yaml'
            config_path.write_text(yaml.safe_dump(config, sort_keys=False))
            if not pending['frozen']:
                if not checkpoint.is_file() or not model.is_file():
                    raise RuntimeError('Missing resumable checkpoint or export')
                step = checkpoint_step(checkpoint)
                minimum_step = manifest['stage2_start_step'] if index == 0 else state['completed_chunks'][-1]['step']
                if step < minimum_step:
                    raise RuntimeError('Checkpoint step moved backwards')
                if step < target:
                    state.update(status='training', step=step)
                    write_json(root / 'state.json', state)
                    launch = unused_attempt_path(directory, 'train')
                    run_owned([sys.executable, str(DIRECTORY / 'headless.py'), 'train', *common,
                               '--stage', '2', '--training-seed', str(seed), '--config', str(config_path),
                               '--run-id', root.name, '--results-dir', str(root / 'results'), '--resume',
                               '--output', str(launch), '--timeout', '14400'], launch.with_suffix('.log'))
                step = checkpoint_step(checkpoint)
                # ML-Agents may overshoot by one buffer; a whole extra chunk is never acceptable.
                if not target <= step < target + 512:
                    raise RuntimeError('Checkpoint outside the scheduled chunk boundary')
                shutil.copy2(checkpoint, directory / 'checkpoint.pt')
                shutil.copy2(model, directory / 'model.onnx')
                state['step'] = step
                pending.update(frozen=True, step=step, checkpoint_sha256=file_sha256(directory / 'checkpoint.pt'),
                               model_sha256=file_sha256(directory / 'model.onnx'))
                write_json(root / 'state.json', state)
            for name, key in [('checkpoint.pt', 'checkpoint_sha256'), ('model.onnx', 'model_sha256')]:
                if file_sha256(directory / name) != pending[key]:
                    raise RuntimeError('Frozen candidate changed during evaluation')
            stage_passes = []
            for stage in (1, 2):
                reports = []
                for eval_seed in (101, 102):
                    label = 'eval-stage-%d-seed-%d' % (stage, eval_seed)
                    if label not in pending['evaluations']:
                        evaluation = unused_attempt_path(directory, label)
                        state.update(status='evaluating', evaluated_stage=stage, seed=eval_seed)
                        write_json(root / 'state.json', state)
                        run_owned([sys.executable, str(DIRECTORY / 'headless.py'), 'curriculum-eval', *common,
                                   '--stage', str(stage), '--output', str(evaluation) + '-launch',
                                   '--timeout', '14400', str(directory / 'model.onnx'), str(evaluation),
                                   '--seed', str(eval_seed)], evaluation.with_suffix('.log'))
                        report = json.loads((evaluation / 'evaluation.json').read_text())
                        validate_complete_evaluation(report, stage, eval_seed, pending['model_sha256'])
                        pending['evaluations'][label] = str(evaluation)
                        write_json(root / 'state.json', state)
                    report = json.loads((Path(pending['evaluations'][label]) / 'evaluation.json').read_text())
                    validate_complete_evaluation(report, stage, eval_seed, pending['model_sha256'])
                    reports.append(report)
                stage_passes.append(paired_evaluations_pass(reports, stage, [101, 102]))
            fixtures = Path(pending['evaluations']['eval-stage-1-seed-101']) / 'action-fixtures.npz'
            parity = unused_attempt_path(directory, 'export-check')
            verify_candidate(directory / 'checkpoint.pt', directory / 'model.onnx', fixtures, config_path, parity)
            state['completed_chunks'].append(dict(pending, stages_passed=stage_passes,
                                                   accepted=all(stage_passes), parity=str(parity)))
            state.update(pending=None, step=pending['step'], status='chunk_evaluated')
            write_json(root / 'state.json', state)
        state['status'] = 'review_required'
    except BaseException as error:
        state.update(status='interrupted' if isinstance(error, KeyboardInterrupt) else 'error', error=repr(error))
        raise
    finally:
        write_json(root / 'state.json', state)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='New experiment root, or explicit --resume')
    parser.add_argument('--start-from-checkpoint', type=Path,
                        help='Prepare the revised Stage 2 experiment only; does not train')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--revise-monitoring', help='Explicit reason to archive and revise monitoring sources on resume')
    parser.add_argument('--chunk-steps', type=int, default=100_000)
    parser.add_argument('--training-seed', type=int, default=17)
    args = parser.parse_args()
    if args.chunk_steps < 512 or args.training_seed <= 0:
        parser.error('Chunk must be at least 512 steps and training seed positive')
    if args.revise_monitoring is not None and (not args.resume or not args.revise_monitoring.strip()):
        parser.error('--revise-monitoring requires --resume and a nonempty reason')
    if args.start_from_checkpoint and (args.resume or args.chunk_steps != 100_000 or args.training_seed != 17):
        parser.error('Checkpoint import requires a new run with the planned chunk size and seeds')
    project, root = args.project.resolve(), args.output.resolve()
    if not (project / 'Assets').is_dir():
        parser.error('--project must be an existing closed Unity copy')
    if root.exists() != args.resume:
        parser.error('Use a new output directory, or --resume for an existing experiment')
    if not args.resume:
        root.mkdir(parents=True)
    signal.signal(signal.SIGTERM, interrupt)
    with (root / 'experiment.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        manifest_path = root / 'manifest.json'
        if args.resume:
            manifest = json.loads(manifest_path.read_text())
            if manifest['training_seed'] != args.training_seed or manifest['chunk_steps'] != args.chunk_steps:
                raise RuntimeError('Sources, project, seed or chunk size changed; start a new experiment')
            state = json.loads((root / 'state.json').read_text())
            current_hashes = source_hashes(project)
            if args.revise_monitoring:
                if state['status'] not in ('error', 'interrupted'):
                    raise RuntimeError('Monitoring revisions require a stopped error/interrupted experiment')
                manifest = revise_monitoring(root, manifest, current_hashes, args.revise_monitoring)
            elif manifest['source_sha256'] != current_hashes:
                raise RuntimeError('Sources, project, seed or chunk size changed; start a new experiment')
        else:
            manifest = dict(reward_schedule='baseline', rewards=REWARD_SCHEDULES['baseline'],
                            contract=CONTRACT, stages=STAGES, training_seed=args.training_seed,
                            evaluation_seeds=[101, 102], chunk_steps=args.chunk_steps,
                            memory_guard=GUARD_SETTINGS,
                            source_sha256=source_hashes(project),
                            source_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
                            trainer_config=yaml.safe_load((DIRECTORY / 'ppo_curriculum.yaml').read_text()))
            write_json(manifest_path, manifest)
            snapshot_sources(root, manifest['source_sha256'])
            state = dict(stage=1, stage_start_step=0, attempts=0, passed_stages=[], status='created')
        if args.start_from_checkpoint:
            prepare_reward_experiment(root, manifest, args.start_from_checkpoint)
            print('Prepared and verified; training has not started:', root)
            return
        if manifest.get('experiment') == 'stage2_reward_v1':
            run_reward_experiment(project, root, manifest, state)
            return
        results = root / 'results'
        run_id = root.name
        checkpoint = results / run_id / 'DronePolicyPilot/checkpoint.pt'
        model = results / run_id / 'DronePolicyPilot.onnx'
        common = ['--project', str(project), '--pilot', 'cnn', '--shared-grid', '48',
                  '--arenas', '1', '--dynamic', '--memory-guard']
        try:
            while state['stage'] <= len(STAGES):
                if manifest['source_sha256'] != source_hashes(project):
                    raise RuntimeError('Experiment sources changed during execution')
                if (results / run_id).exists() and not checkpoint.exists():
                    raise RuntimeError('Run directory has no resumable checkpoint; preserve it and start a new experiment')
                stage = state['stage']
                cap = state['stage_start_step'] + STAGES[stage - 1][2]
                step = checkpoint_step(checkpoint)
                attempt = state['attempts']
                state['attempts'] += 1
                attempt_dir = root / ('attempt-%03d-stage-%d' % (attempt, stage))
                attempt_dir.mkdir()
                if step < cap:
                    config = copy.deepcopy(manifest['trainer_config'])
                    config['behaviors']['DronePolicyPilot']['max_steps'] = chunk_target(
                        state['stage_start_step'], step, args.chunk_steps, cap)
                    config_path = attempt_dir / 'trainer.yaml'
                    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
                    state.pop('error', None)
                    state.update(status='training', attempt=str(attempt_dir), step=step)
                    write_json(root / 'state.json', state)
                    command = [sys.executable, str(DIRECTORY / 'headless.py'), 'train', *common,
                        '--stage', str(stage), '--training-seed', str(args.training_seed + attempt),
                        '--config', str(config_path), '--run-id', run_id, '--results-dir', str(results),
                        '--output', str(attempt_dir / 'train'), '--timeout', '14400']
                    if checkpoint.exists():
                        command.append('--resume')
                    run_owned(command, attempt_dir / 'train-launcher.log')
                    new_step = checkpoint_step(checkpoint)
                    if new_step <= step:
                        raise RuntimeError('Training did not advance the saved checkpoint')
                    step = new_step
                # Copy each evaluated checkpoint/export before later training changes them.
                shutil.copy2(checkpoint, attempt_dir / 'checkpoint.pt')
                shutil.copy2(model, attempt_dir / 'model.onnx')
                reports = []
                # Re-evaluate earlier stages as well: rehearsing alone does not establish retention.
                for evaluated_stage in range(1, stage + 1):
                    pair = []
                    for seed in manifest['evaluation_seeds']:
                        state.update(status='evaluating', evaluated_stage=evaluated_stage, seed=seed, step=step)
                        write_json(root / 'state.json', state)
                        label = 'eval-stage-%d-seed-%d' % (evaluated_stage, seed)
                        evaluation = attempt_dir / label
                        run_owned([sys.executable, str(DIRECTORY / 'headless.py'), 'curriculum-eval', *common,
                            '--stage', str(evaluated_stage), '--output', str(attempt_dir / (label + '-launch')),
                            '--timeout', '14400', str(attempt_dir / 'model.onnx'), str(evaluation),
                            '--seed', str(seed)], attempt_dir / (label + '-launcher.log'))
                        pair.append(json.loads((evaluation / 'evaluation.json').read_text()))
                    reports.append(paired_evaluations_pass(pair, evaluated_stage, manifest['evaluation_seeds']))
                if all(reports):
                    fixtures = attempt_dir / ('eval-stage-%d-seed-101' % stage) / 'action-fixtures.npz'
                    run_owned([sys.executable, str(DIRECTORY / 'verify_export.py'), str(attempt_dir / 'checkpoint.pt'),
                        str(attempt_dir / 'model.onnx'), str(attempt_dir / 'export-check'),
                        '--fixtures', str(fixtures)], attempt_dir / 'export-check.log')
                    state['passed_stages'].append(dict(stage=stage, step=step, evidence=str(attempt_dir)))
                    state.update(stage=stage + 1, stage_start_step=step, status='stage_passed')
                elif step >= cap:
                    state.update(status='cap_failed', step=step,
                                 reason='Inspect recorded failures before changing curriculum or budgets')
                    write_json(root / 'state.json', state)
                    print(json.dumps(state), flush=True)
                    return
                else:
                    state.update(status='needs_training', step=step)
                write_json(root / 'state.json', state)
            state['status'] = 'complete'
        except BaseException as error:
            state.update(status='interrupted' if isinstance(error, KeyboardInterrupt) else 'error', error=repr(error))
            state['step'] = checkpoint_step(checkpoint)
            raise
        finally:
            write_json(root / 'state.json', state)


if __name__ == '__main__':
    main()
