"""Isolated staging/transfer/critic controls, without learning or an Editor."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import check_critic
import control
import stage
import transfer


class ControlTests(unittest.TestCase):
    def test_value_clipping_difference_without_updates(self):
        result = check_critic.check()
        self.assertTrue(result['material_value_loss_difference'])
        self.assertEqual(result['optimizer_updates'], 0)

    def test_staging_patches_single_arena_cpu_and_keeps_reference_sources(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            training = root / 'training'
            training.mkdir()
            import shutil
            for name in ('headless.py', 'run_curriculum.py'):
                shutil.copy2(stage.HERE.parent / name, training / name)
            project = root / 'project/Assets/PPO/Scripts'
            project.mkdir(parents=True)
            shutil.copy2(stage.ROOT / 'Unity/Assets/PPO/Scripts/DronePolicyPilotAgent.cs', project)
            before = (stage.ROOT / 'Unity/Assets/PPO/Scripts/DronePolicyPilotAgent.cs').read_bytes()
            stage.instrument(root / 'project', training)
            agent = (project / 'DronePolicyPilotAgent.cs').read_text()
            self.assertIn('trace?.Begin(start, goal, speed)', agent)
            self.assertIn("('train', 'curriculum-eval')", (training / 'headless.py').read_text())
            self.assertEqual(before, (stage.ROOT / 'Unity/Assets/PPO/Scripts/DronePolicyPilotAgent.cs').read_bytes())

    def test_incomplete_readiness_cannot_import_or_launch(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            readiness = root / 'readiness.json'
            readiness.write_text(json.dumps(dict(ready=True)))
            with patch.object(control, 'verify_transfer', return_value={}), \
                    patch.object(control.runner, 'verify_candidate') as restore:
                with self.assertRaisesRegex(ValueError, 'preflight'):
                    control.prepare(root / 'experiment', root / 'project', root / 'bundle', readiness)
                restore.assert_not_called()
            self.assertFalse((root / 'experiment').exists())

    def test_transfer_rejects_changed_missing_and_extra_files(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'record').write_text('expected')
            (root / 'transfer.json').write_text(json.dumps(dict(files={'record': transfer.digest(root / 'record')})))
            (root / 'record').write_text('changed')
            with self.assertRaisesRegex(ValueError, 'Transfer files'):
                transfer.verify(root)
            (root / 'record').unlink()
            with self.assertRaisesRegex(ValueError, 'Transfer files'):
                transfer.verify(root)

class ParentImportTests(unittest.TestCase):
    def test_prepare_restores_both_parent_fixtures_without_training(self):
        import yaml
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            bundle = root / 'bundle'
            parent = bundle / 'experiment/attempt-001-stage-1'
            parent.mkdir(parents=True)
            (parent / 'checkpoint.pt').write_text('200019')
            (parent / 'model.onnx').write_bytes(b'model')
            config = yaml.safe_load((stage.HERE.parent / 'ppo_curriculum.yaml').read_text())
            config['behaviors']['DronePolicyPilot']['max_steps'] = 200000
            (parent / 'trainer.yaml').write_text(yaml.safe_dump(config))
            model_hash = transfer.digest(parent / 'model.onnx')
            evaluations = {}
            for seed in (101, 102):
                directory = parent / f'eval-stage-1-seed-{seed}'
                directory.mkdir()
                report = dict(stage=1, seed=seed, model_sha256=model_hash, episodes=[dict(
                    episode=i, stage=1, outcome='goal', seconds=30., waiting_seconds=.08, rejections=0)
                    for i in range(100)])
                (directory / 'evaluation.json').write_text(json.dumps(report))
                (directory / 'action-fixtures.npz').write_bytes(b'fixture')
                evaluations[f'eval-stage-1-seed-{seed}'] = str(Path('/old/run/attempt-001-stage-1') / directory.name)
            (bundle / 'experiment/state.json').write_text(json.dumps(dict(completed_chunks=[
                dict(step=200019, accepted=True, evaluations=evaluations)])))
            (bundle / 'experiment/manifest.json').write_text('{}')
            (bundle / 'transfer.json').write_text('{}')
            readiness = root / 'readiness.json'
            readiness.write_text(json.dumps({key: True for key in ('ready', 'critic_loss', 'parent_import',
                'seed_controls', 'trace_controls', 'evaluator_records', 'source_contract', 'holdout_audit')}))
            proof = dict(original_run='/old/run', parent_checkpoint_sha256=transfer.digest(parent / 'checkpoint.pt'),
                         parent_model_sha256=model_hash)
            output = root / 'new-control'
            project = root / 'project'
            with patch.object(control, 'verify_transfer', return_value=proof), \
                    patch.object(control.runner, 'validate_recovery_project'), \
                    patch.object(control.runner, 'source_hashes', return_value={}), \
                    patch.object(control.runner, 'verify_candidate') as restore:
                control.prepare(output, project, bundle, readiness)
                self.assertEqual(restore.call_count, 2)
                manifest = json.loads((output / 'manifest.json').read_text())
                state = json.loads((output / 'state.json').read_text())
                self.assertEqual(state['stage'], 2)
                self.assertEqual(state['step'], 200019)
                self.assertEqual(manifest['trainer_config']['torch_settings']['device'], 'cpu')
                self.assertEqual(manifest['arenas'], 1)
                self.assertEqual(control.runner.experiment_schedule(manifest, state)[1], [300019, 400019])
                self.assertEqual(manifest['stage2_seeds'], [21, 22])
                self.assertEqual(manifest['layout_seeds'], [21, 22])
                with self.assertRaisesRegex(ValueError, 'new experiment'):
                    control.prepare(output, project, bundle, readiness)
                # Exercise budget accounting using a harmless child, never a learner.
                control.runner.validate_recovery_state(output, state)
                import sys
                def harmless_phase(*args):
                    control.runner.run_owned([sys.executable, '-c', 'pass'], output / 'fixture.log')
                before = json.loads((output / 'budget.json').read_text())['used_seconds']
                with patch.object(control.runner, 'run_reward_experiment', side_effect=harmless_phase):
                    control.resume(output, project)
                after = json.loads((output / 'budget.json').read_text())['used_seconds']
                self.assertGreater(after, before)
                self.assertNotIn('active_since', json.loads((output / 'budget.json').read_text()))
                (output / 'manifest.json').write_text('{}')
                with self.assertRaisesRegex(ValueError, 'Manifest changed'):
                    control.resume(output, project)

class SeedControls(unittest.TestCase):
    def test_layout_seed_and_sampler_seed_are_independent_in_staged_launcher(self):
        import importlib.util
        import shutil
        from unittest.mock import Mock
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            training = root / 'training'
            training.mkdir()
            for name in ('headless.py', 'run_curriculum.py'):
                shutil.copy2(stage.HERE.parent / name, training / name)
            scripts = root / 'project/Assets/PPO/Scripts'
            scripts.mkdir(parents=True)
            shutil.copy2(stage.ROOT / 'Unity/Assets/PPO/Scripts/DronePolicyPilotAgent.cs', scripts)
            stage.instrument(root / 'project', training)
            # Apply the same explicit seed patch used by stage(), without a 2GB asset copy.
            path = training / 'headless.py'
            stage.replace_once(path, "    parser.add_argument('--training-seed', type=int, default=17)",
                "    parser.add_argument('--layout-seed', type=int)\n    parser.add_argument('--training-seed', type=int, default=17)")
            stage.replace_once(path, "env['PPO_TRAINING_SEED'] = str(args.training_seed)",
                "env['PPO_TRAINING_SEED'] = str(args.layout_seed if args.layout_seed is not None else args.training_seed)")
            spec = importlib.util.spec_from_file_location('seed_launcher', path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            output = root / 'launch'
            command = ['launcher', 'train', '--project', str(root / 'project'), '--output', str(output),
                '--pilot', 'cnn', '--shared-grid', '48', '--dynamic', '--contract', 'shared_move_wait_v2',
                '--reward-schedule', 'loop_recovery_v2', '--arenas', '1', '--training-seed', '31',
                '--layout-seed', '51', '--run-id', 'fixture', '--results-dir', str(root / 'results'),
                '--config', str(stage.HERE.parent / 'ppo_curriculum.yaml')]
            trainer = Mock(pid=100001, returncode=0)
            trainer.poll.return_value = 0
            editor = Mock(pid=100002, returncode=0)
            editor.wait.return_value = 0
            with patch('sys.argv', command), patch.object(module.socket, 'socket') as socket, \
                    patch.object(module.subprocess, 'Popen', side_effect=[trainer, editor]) as launch, \
                    patch.object(module.subprocess, 'check_output', return_value='fixture'), \
                    patch.object(module.psutil, 'Process') as process:
                socket.return_value.__enter__.return_value.connect_ex.return_value = 1
                process.return_value.create_time.return_value = 1.
                module.main()
            args, options = launch.call_args_list[0]
            self.assertEqual(args[0][args[0].index('--seed') + 1], '31')
            self.assertEqual(options['env']['PPO_TRAINING_SEED'], '51')
            self.assertEqual(options['env']['PPO_ARENAS'], '1')
            self.assertEqual(options['env']['CUDA_VISIBLE_DEVICES'], '')
            self.assertNotIn("gpu = subprocess.run(['nvidia-smi'", path.read_text())


class BudgetTests(unittest.TestCase):
    def test_per_run_and_shared_campaign_caps_both_apply(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            campaign = root / 'campaign.json'
            (root / 'manifest.json').write_text(json.dumps(dict(campaign_budget=str(campaign))))
            (root / 'budget.json').write_text(json.dumps(dict(used_seconds=100)))
            campaign.write_text(json.dumps(dict(used_seconds=86000)))
            self.assertEqual(control.remaining(root), 400)
            campaign.write_text(json.dumps(dict(used_seconds=0)))
            self.assertEqual(control.remaining(root), 10700)
            (root / 'budget.json').write_text(json.dumps(dict(used_seconds=10800)))
            self.assertEqual(control.remaining(root), 0)


class CompleteStageTests(unittest.TestCase):
    def test_generated_cpu_profile_has_import_and_critic_wiring(self):
        import ast
        import shutil
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            scripts = root / 'Unity/Assets/PPO/Scripts'
            scripts.mkdir(parents=True)
            shutil.copy2(stage.ROOT / 'Unity/Assets/PPO/Scripts/DronePolicyPilotAgent.cs', scripts)
            editor = root / 'Unity/Assets/PPO/Editor'
            editor.mkdir()
            shutil.copy2(stage.ROOT / 'Unity/Assets/PPO/Editor/HeadlessTraining.cs', editor)
            for name in ('Packages', 'ProjectSettings'):
                (root / 'Unity' / name).mkdir()
            output = root / 'ROS1/build/staged'
            with patch.object(stage, 'ROOT', root):
                stage.stage(output)
            training = output / 'Training/ppo_avoidance'
            launcher = (training / 'headless.py').read_text()
            runner = (training / 'run_curriculum.py').read_text()
            ast.parse(launcher)
            ast.parse(runner)
            self.assertIn("device: cpu", (training / 'ppo_curriculum.yaml').read_text())
            self.assertIn("--critic-fix", runner)
            self.assertIn("manifest.get('layout_seeds', seeds)", runner)
            self.assertIn("state['stage'] == 1", runner)
            self.assertIn("PPO_CRITIC_FIX", launcher)
            self.assertNotIn("gpu = subprocess.run(['nvidia-smi'", launcher)
            self.assertTrue((training / 'control.py').is_file())
            editor = Path('Assets/PPO/Editor/HeadlessTraining.cs')
            self.assertEqual((output / 'project' / editor).read_bytes(), (output / 'Unity' / editor).read_bytes())
            self.assertIn('Training scene manager reference missing', (output / 'project' / editor).read_text())
            self.assertTrue((output / 'ROS1/package/python').is_symlink())


if __name__ == '__main__':
    unittest.main()
