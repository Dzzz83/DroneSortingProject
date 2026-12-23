"""Prepare/resume only the traced CPU Stage 2 control in a fresh staged bundle."""
import argparse
import fcntl
import json
import importlib
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import time

import psutil
import yaml

# Copied beside the staged runner by stage.py; the installed trainer is unchanged.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import run_curriculum as runner
from transfer import verify as verify_transfer, digest


def trainer_hashes():
    modules = ('mlagents.trainers.buffer', 'mlagents.trainers.ppo.trainer',
               'mlagents.trainers.ppo.optimizer_torch', 'mlagents.trainers.torch_entities.utils')
    return {name: digest(Path(importlib.import_module(name).__file__)) for name in modules}


def remaining(root):
    own = json.loads((root / 'budget.json').read_text())['used_seconds']
    manifest = json.loads((root / 'manifest.json').read_text())
    campaign = json.loads(Path(manifest['campaign_budget']).read_text())['used_seconds']
    return min(3 * 3600 - own, 24 * 3600 - campaign)


def prepare(root, project, bundle, readiness, treatment="unchanged_traced_control"):
    """Import a verified parent into a new experiment; never launch a learner."""
    if treatment not in ('unchanged_traced_control', 'critic_old_value_key'):
        raise ValueError('Unknown treatment')
    if root.is_relative_to(bundle) or root.is_relative_to(project):
        raise ValueError('Experiment output must be separate from evidence and project')
    preparation_started = time.monotonic()
    evidence = verify_transfer(bundle)
    ready = json.loads(readiness.read_text())
    checks = ('critic_loss', 'parent_import', 'seed_controls', 'trace_controls', 'evaluator_records', 'source_contract', 'holdout_audit')
    if ready.get('ready') is not True or any(ready.get(key) is not True for key in checks):
        raise ValueError('Complete the i9 preflight before preparation')
    if root.exists():
        raise ValueError('Choose a new experiment ID')
    runner.validate_recovery_project(project)
    parent = bundle / 'experiment/attempt-001-stage-1'
    state = json.loads((bundle / 'experiment/state.json').read_text())
    accepted = next(c for c in state['completed_chunks'] if c['step'] == 200019)
    if not accepted['accepted']:
        raise ValueError('Stage 1 parent did not pass')
    old_root = Path(evidence['original_run'])
    for seed in (101, 102):
        path = bundle / 'experiment' / Path(accepted['evaluations'][f'eval-stage-1-seed-{seed}']).relative_to(old_root)
        report = json.loads((path / 'evaluation.json').read_text())
        if not runner.evaluation_passes(report, 1, seed) or report['model_sha256'] != evidence['parent_model_sha256']:
            raise ValueError('Missing passing Stage 1 evidence')
    root.mkdir(parents=True)
    imported = root / 'parent'
    shutil.copytree(parent, imported)
    config = yaml.safe_load((parent / 'trainer.yaml').read_text())
    config['torch_settings']['device'] = 'cpu'
    config_path = root / 'trainer.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    for seed in (101, 102):
        evaluation = bundle / 'experiment' / Path(accepted['evaluations'][f'eval-stage-1-seed-{seed}']).relative_to(old_root)
        runner.verify_candidate(imported / 'checkpoint.pt', imported / 'model.onnx',
            evaluation / 'action-fixtures.npz', config_path, root / f'parent-parity-{seed}', 'shared_move_wait_v2')
    checkpoint, model = runner.experiment_paths(root)
    checkpoint.parent.mkdir(parents=True)
    shutil.copy2(imported / 'checkpoint.pt', checkpoint)
    shutil.copy2(imported / 'model.onnx', model)
    manifest = dict(experiment='loop_recovery_v2', treatment=treatment,
        contract=runner.RECOVERY_CONTRACT, loop=runner.LOOP_SETTINGS,
        reward_schedule='loop_recovery_v2', rewards=runner.REWARD_SCHEDULES['loop_recovery_v2'],
        trainer_config=config, project=str(project), python=str(Path(sys.executable).resolve()),
        environment=runner.pilot_environment(), trainer_source_sha256=trainer_hashes(), source_sha256=runner.source_hashes(project),
        parent=dict(checkpoint_sha256=evidence['parent_checkpoint_sha256']),
        stage1_seeds=[18, 19, 20], stage1_targets=[100000, 200000, 300000],
        stage2_seeds=[21, 22], stage2_additional_targets=[100000, 200000],
        layout_seeds=[21, 22], weight_provenance='verified Stage 1 parent; no reinitialization',
        evaluation_seeds=[101, 102], static_holdout=[6101, 6102], final_holdout=[7101, 7102],
        arenas=1, time_budget_seconds=86400, control_budget_seconds=10800,
        campaign_budget=str(root.parent / 'recovery-campaign-budget.json'), transfer_sha256=digest(bundle / 'transfer.json'),
        readiness_sha256=digest(readiness), hardware=dict(platform=platform.platform(),
            cpu=platform.processor(), logical_cpus=psutil.cpu_count(), ram=psutil.virtual_memory().total),
        migration=dict(original_device='cuda', device='cpu', original_arenas=1, arenas=1,
            original_manifest_sha256=digest(bundle / 'experiment/manifest.json')))
    # The imported readiness attestation is evidence, not a modification of the old run.
    shutil.copy2(readiness, root / 'readiness.json')
    runner.write_json(root / 'manifest.json', manifest)
    runner.write_json(root / 'manifest.sha256.json', dict(sha256=digest(root / 'manifest.json')))
    decision = dict(stage=1, selected=str(imported / 'checkpoint.pt'), step=200019,
        checkpoint_sha256=evidence['parent_checkpoint_sha256'], model_sha256=evidence['parent_model_sha256'],
        manifest_sha256=digest(root / 'manifest.json'))
    runner.write_json(root / 'stage-1-review.json', decision)
    runner.write_json(root / 'state.json', dict(stage=2, stage_start_step=200019, step=200019,
        status='prepared', completed_chunks=[], pending=None, stage_decision=decision))
    elapsed = time.monotonic() - preparation_started
    runner.write_json(root / 'budget.json', dict(used_seconds=elapsed, includes='preparation, child phases, exports and retries'))
    campaign_path = Path(manifest['campaign_budget'])
    with campaign_path.with_suffix('.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        campaign = json.loads(campaign_path.read_text()) if campaign_path.exists() else dict(used_seconds=0, limit_seconds=86400)
        campaign['used_seconds'] += elapsed
        runner.write_json(campaign_path, campaign)


def _resume(root, project):
    manifest = json.loads((root / 'manifest.json').read_text())
    if digest(root / 'manifest.json') != json.loads((root / 'manifest.sha256.json').read_text())['sha256']:
        raise ValueError('Manifest changed')
    if (manifest['project'] != str(project) or manifest['python'] != str(Path(sys.executable).resolve())
            or manifest['environment'] != runner.pilot_environment()
            or manifest['source_sha256'] != runner.source_hashes(project) or manifest['trainer_source_sha256'] != trainer_hashes()
            or manifest['readiness_sha256'] != digest(root / 'readiness.json')):
        raise ValueError('Frozen environment, source or readiness changed')
    campaign_path = Path(manifest['campaign_budget'])
    campaign = json.loads(campaign_path.read_text())
    if 'active_since' in campaign:
        campaign['used_seconds'] += max(0, time.time() - campaign.pop('active_since'))
        runner.write_json(campaign_path, campaign)
    budget = json.loads((root / 'budget.json').read_text())
    if 'active_since' in budget:
        budget['used_seconds'] += max(0, time.time() - budget.pop('active_since'))
        runner.write_json(root / 'budget.json', budget)
    state = json.loads((root / 'state.json').read_text())
    runner.validate_recovery_state(root, state)
    def run_budgeted(command, log):
        seconds = remaining(root)
        if seconds < 120:
            raise TimeoutError('Recovery budget exhausted; preserve review time')
        if '--timeout' in command:
            command[command.index('--timeout') + 1] = str(min(14400, int(seconds - 60)))
        budget = json.loads((root / 'budget.json').read_text())
        budget['active_since'] = time.time()
        runner.write_json(root / 'budget.json', budget)
        campaign = json.loads(campaign_path.read_text())
        campaign['active_since'] = budget['active_since']
        runner.write_json(campaign_path, campaign)
        started = time.monotonic()
        with log.open('x') as stream:
            process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT)
            try:
                code = process.wait(timeout=seconds - 60)
                if code:
                    raise RuntimeError(f'Child failed ({code}); inspect {log}')
            except BaseException:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=45)
                    except subprocess.TimeoutExpired:
                        process.terminate()
                        process.wait(timeout=15)
                raise
            finally:
                budget = json.loads((root / 'budget.json').read_text())
                budget.pop('active_since', None)
                elapsed = time.monotonic() - started
                budget['used_seconds'] += elapsed
                runner.write_json(root / 'budget.json', budget)
                campaign = json.loads(campaign_path.read_text())
                campaign.pop('active_since', None)
                campaign['used_seconds'] += elapsed
                runner.write_json(campaign_path, campaign)
    previous = runner.run_owned
    runner.run_owned = run_budgeted
    try:
        runner.run_reward_experiment(project, root, manifest, state)
    finally:
        runner.run_owned = previous


def resume(root, project):
    manifest = json.loads((root / 'manifest.json').read_text())
    if digest(root / 'manifest.json') != json.loads((root / 'manifest.sha256.json').read_text())['sha256']:
        raise ValueError('Manifest changed')
    with Path(manifest['campaign_budget']).with_suffix('.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        _resume(root, project)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('prepare', 'resume'))
    parser.add_argument('--project', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--bundle', type=Path)
    parser.add_argument('--readiness', type=Path)
    parser.add_argument('--treatment', choices=('unchanged_traced_control', 'critic_old_value_key'), default='unchanged_traced_control')
    args = parser.parse_args()
    root, project = args.output.resolve(), args.project.resolve()
    if args.mode == 'prepare':
        if not args.bundle or not args.readiness:
            parser.error('prepare requires --bundle and --readiness')
        prepare(root, project, args.bundle.resolve(), args.readiness.resolve(), args.treatment)
        print('Prepared', args.treatment, '; no training started')
    else:
        signal.signal(signal.SIGTERM, runner.interrupt)
        with (root / 'control.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            resume(root, project)


if __name__ == '__main__':
    main()
