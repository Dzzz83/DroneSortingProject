"""Exercise stage/cap/resume ownership without a trainer or Unity process."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import run_curriculum as runner
import headless


class CurriculumRunnerTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.project = self.root / 'unity'
        (self.project / 'Assets').mkdir(parents=True)
        self.output = self.root / 'experiment'
        self.step = 0
        self.calls = []
        self.contact = False
        self.interrupt = False

    def run_command(self, command, log):
        self.calls.append(command)
        if command[2] == 'train':
            import yaml
            config = yaml.safe_load(Path(command[command.index('--config') + 1]).read_text())
            self.step = config['behaviors']['DronePolicyPilot']['max_steps']
            run = self.output / 'results/experiment'
            (run / 'DronePolicyPilot').mkdir(parents=True, exist_ok=True)
            (run / 'DronePolicyPilot/checkpoint.pt').write_bytes(b'checkpoint')
            (run / 'DronePolicyPilot.onnx').write_bytes(b'model')
            if self.interrupt:
                self.interrupt = False
                raise KeyboardInterrupt
        elif command[2] == 'curriculum-eval':
            directory = Path(command[-3])
            directory.mkdir()
            stage = int(command[command.index('--stage') + 1])
            report = dict(stage=stage, seed=int(command[-1]), model_sha256='fixed', episodes=[
                dict(episode=i, stage=stage, outcome='goal', seconds=40., waiting_seconds=0., rejections=0)
                for i in range(100)])
            if self.contact:
                report['episodes'][-1]['outcome'] = 'contact'
            (directory / 'evaluation.json').write_text(json.dumps(report))

    def execute(self, resume=False, revision=None, hashes=None):
        arguments = ['run_curriculum', '--project', str(self.project), '--output', str(self.output),
                     '--chunk-steps', '1024'] + (['--resume'] if resume else [])
        if revision:
            arguments.extend(['--revise-monitoring', revision])
        with patch('sys.argv', arguments), patch.object(runner, 'source_hashes', return_value=hashes or {}), \
                patch.object(runner, 'checkpoint_step', side_effect=lambda path: self.step), \
                patch.object(runner, 'run_owned', side_effect=self.run_command), \
                patch.object(runner, 'STAGES', [('open', .98, 1024), ('static', .95, 1024)]):
            runner.main()
        return json.loads((self.output / 'state.json').read_text())

    def test_passes_resume_weights_and_recheck_earlier_stages(self):
        state = self.execute()
        self.assertEqual(state['status'], 'complete')
        self.assertEqual([stage['stage'] for stage in state['passed_stages']], [1, 2])
        training = [command for command in self.calls if command[2] == 'train']
        self.assertNotIn('--resume', training[0])
        self.assertIn('--resume', training[1])
        evaluation_stages = [int(command[command.index('--stage') + 1]) for command in self.calls
                             if command[2] == 'curriculum-eval']
        self.assertEqual(evaluation_stages, [1, 1, 1, 1, 2, 2])

    def test_failed_cap_never_advances(self):
        self.contact = True
        state = self.execute()
        self.assertEqual(state['status'], 'cap_failed')
        self.assertEqual(state['stage'], 1)
        self.assertEqual(state['passed_stages'], [])
        self.assertEqual(sum(command[2] == 'train' for command in self.calls), 1)

    def test_interrupted_training_keeps_checkpoint_and_resumes_evaluation(self):
        self.interrupt = True
        with self.assertRaises(KeyboardInterrupt):
            self.execute()
        interrupted = json.loads((self.output / 'state.json').read_text())
        self.assertEqual(interrupted['status'], 'interrupted')
        self.assertEqual(interrupted['step'], 1024)
        state = self.execute(resume=True)
        self.assertEqual(state['status'], 'complete')
        # The saved first-stage cap is evaluated before training the second stage.
        self.assertEqual(sum(command[2] == 'train' for command in self.calls), 2)

    def test_changed_sources_prevent_resume(self):
        self.execute()
        manifest_path = self.output / 'manifest.json'
        manifest = json.loads(manifest_path.read_text())
        manifest['source_sha256'] = {'changed.py': 'different'}
        manifest_path.write_text(json.dumps(manifest))
        calls_before = len(self.calls)
        with self.assertRaisesRegex(RuntimeError, 'Sources, project, seed or chunk size changed'):
            self.execute(resume=True)
        self.assertEqual(len(self.calls), calls_before)

    def test_launcher_rejects_legacy_dynamic_evaluation_before_starting_children(self):
        arguments = ['headless', 'eval', '--project', str(self.project), '--output', str(self.output),
                     '--pilot', 'cnn', '--shared-grid', '48', '--dynamic']
        with patch('sys.argv', arguments), patch.object(headless.subprocess, 'Popen') as child:
            with self.assertRaises(SystemExit) as error:
                headless.main()
        self.assertEqual(error.exception.code, 2)
        child.assert_not_called()

    def test_monitor_revision_archives_old_manifest_and_resumes_saved_weights(self):
        self.interrupt = True
        with self.assertRaises(KeyboardInterrupt):
            self.execute()
        previous = (self.output / 'manifest.json').read_bytes()
        source = runner.DIRECTORY / 'headless.py'
        state = self.execute(resume=True, revision='Replace swap occupancy with pressure measurement',
                             hashes={str(source): 'updated'})
        self.assertEqual(state['status'], 'complete')
        archive = self.output / 'monitoring-revisions/001'
        self.assertEqual((archive / 'previous-manifest.json').read_bytes(), previous)
        record = json.loads((archive / 'revision.json').read_text())
        self.assertEqual(record['checkpoint_step'], 1024)
        self.assertEqual(record['changed_sources'], [str(source)])
        self.assertEqual(json.loads((self.output / 'manifest.json').read_text())['contract'],
                         json.loads(previous)['contract'])

    def test_monitor_revision_cannot_hide_policy_or_unity_changes(self):
        self.interrupt = True
        with self.assertRaises(KeyboardInterrupt):
            self.execute()
        previous = (self.output / 'manifest.json').read_bytes()
        with self.assertRaisesRegex(RuntimeError, 'only launcher, monitor'):
            self.execute(resume=True, revision='Monitor update', hashes={'Unity/Agent.cs': 'changed'})
        self.assertEqual((self.output / 'manifest.json').read_bytes(), previous)

    def test_partial_chunk_keeps_original_evaluation_boundary(self):
        self.assertEqual(runner.chunk_target(0, 51593, 100000, 500000), 100000)
        self.assertEqual(runner.chunk_target(0, 100064, 100000, 500000), 200000)
        self.assertEqual(runner.chunk_target(100064, 151657, 100000, 600064), 200064)
        self.assertEqual(runner.chunk_target(0, 499000, 100000, 500000), 500000)



class RewardExperimentFixture:
    def setUp(self):
        CurriculumRunnerTests.setUp(self)
        import yaml
        self.parent = self.root / 'original/attempt-003-stage-1/checkpoint.pt'
        self.parent.parent.mkdir(parents=True)
        self.parent.write_text(str(runner.PARENT_STEP))
        (self.parent.parent / 'model.onnx').write_bytes(b'model')
        self.config = yaml.safe_load((runner.DIRECTORY / 'ppo_curriculum.yaml').read_text())
        (self.parent.parent.parent / 'manifest.json').write_text(json.dumps(
            dict(contract=runner.CONTRACT, trainer_config=self.config)))
        for seed in (101, 102):
            directory = self.parent.parent / ('eval-stage-1-seed-%d' % seed)
            directory.mkdir()
            (directory / 'evaluation.json').write_text(json.dumps(self.report(1, seed)))
            (directory / 'action-fixtures.npz').write_bytes(b'fixture')
        self.fail_evaluation = False
        self.failed_gates = False

    def report(self, stage, seed):
        return dict(stage=stage, seed=seed, model_sha256=runner.file_sha256(self.parent.parent / 'model.onnx'),
                    episodes=[dict(episode=i, stage=stage, outcome='goal', seconds=40.,
                                   waiting_seconds=0., rejections=0) for i in range(100)])

    def command(self, command, log):
        self.calls.append(command)
        if command[2] == 'train':
            import yaml
            config = yaml.safe_load(Path(command[command.index('--config') + 1]).read_text())
            checkpoint, model = runner.experiment_paths(self.output)
            checkpoint.write_text(str(config['behaviors']['DronePolicyPilot']['max_steps'] + 56))
            model.write_bytes(b'model')
        elif command[2] == 'curriculum-eval':
            directory = Path(command[-3])
            directory.mkdir()
            report = self.report(int(command[command.index('--stage') + 1]), int(command[-1]))
            if self.failed_gates:
                report['episodes'][-1]['outcome'] = 'contact'
            if self.fail_evaluation:
                self.fail_evaluation = False
                report['episodes'] = report['episodes'][:33]
                (directory / 'evaluation.json').write_text(json.dumps(report))
                raise KeyboardInterrupt
            (directory / 'evaluation.json').write_text(json.dumps(report))
            (directory / 'action-fixtures.npz').write_bytes(b'fixture')

    def execute(self, resume=False, parent=None):
        arguments = ['run_curriculum', '--project', str(self.project), '--output', str(self.output)]
        arguments += ['--resume'] if resume else ['--start-from-checkpoint', str(parent or self.parent)]
        with patch('sys.argv', arguments), patch.object(runner, 'source_hashes', return_value={}), \
                patch.object(runner, 'PARENT_SHA256', runner.file_sha256(self.parent)), \
                patch.object(runner, 'PARENT_MODEL_SHA256', runner.file_sha256(self.parent.parent / 'model.onnx')), \
                patch.object(runner, 'checkpoint_step', side_effect=lambda path: int(path.read_text())), \
                patch.object(runner, 'run_owned', side_effect=self.command):
            runner.main()
        return json.loads((self.output / 'state.json').read_text())

class RewardExperimentTests(RewardExperimentFixture, unittest.TestCase):
    def test_import_verifies_parent_and_prepares_without_training(self):
        state = self.execute()
        self.assertEqual(state['status'], 'prepared')
        self.assertEqual(state['stage'], 2)
        self.assertEqual(state['step'], 300056)
        checkpoint, model = runner.experiment_paths(self.output)
        self.assertEqual(checkpoint.read_bytes(), self.parent.read_bytes())
        self.assertEqual(len(self.calls), 2)  # Both saved fixture sets checked.
        self.assertTrue(all(Path(command[1]).name == 'verify_export.py' for command in self.calls))
        self.assertTrue(all('--trainer-config' in command for command in self.calls))
        manifest = json.loads((self.output / 'manifest.json').read_text())
        self.assertEqual(manifest['targets'], [400056, 500056])
        self.assertEqual(manifest['training_seeds'], [21, 22])
        self.assertEqual(manifest['rewards']['rejection_per_second'], -.05)

    def test_wrong_parent_and_existing_output_are_rejected(self):
        wrong = self.root / 'regressed.pt'
        wrong.write_bytes(b'wrong checkpoint')
        with self.assertRaisesRegex(RuntimeError, 'Wrong parent'):
            self.execute(parent=wrong)
        self.assertEqual(self.calls, [])
        with self.assertRaises(SystemExit):
            self.execute()
        self.assertEqual(self.calls, [])

    def test_fixed_stage_seeds_targets_and_review_stop_even_on_early_pass(self):
        self.execute()
        state = self.execute(resume=True)
        self.assertEqual(state['status'], 'review_required')
        self.assertEqual(state['stage'], 2)
        self.assertEqual(len(state['completed_chunks']), 2)
        training = [command for command in self.calls if command[2] == 'train']
        self.assertEqual([command[command.index('--training-seed') + 1] for command in training], ['21', '22'])
        self.assertTrue(all(command[command.index('--stage') + 1] == '2' and '--resume' in command
                            for command in training))
        self.assertTrue(all(command[command.index('--reward-schedule') + 1] == 'stage2_reward_v1'
                            for command in training))
        self.assertEqual([chunk['target'] for chunk in state['completed_chunks']], [400056, 500056])
        self.assertEqual([chunk['step'] for chunk in state['completed_chunks']], [400112, 500112])
        self.assertEqual(sum(command[2] == 'curriculum-eval' for command in self.calls), 8)
        before = len(self.calls)
        self.execute(resume=True)
        self.assertEqual(len(self.calls), before)

    def test_interrupted_evaluation_finishes_before_any_more_training(self):
        self.execute()
        self.fail_evaluation = True
        with self.assertRaises(KeyboardInterrupt):
            self.execute(resume=True)
        self.assertEqual(sum(command[2] == 'train' for command in self.calls), 1)
        calls_before = len(self.calls)
        state = self.execute(resume=True)
        self.assertEqual(self.calls[calls_before][2], 'curriculum-eval')
        self.assertIn('retry-1', self.calls[calls_before][-3])
        self.assertEqual(sum(command[2] == 'train' for command in self.calls), 2)
        self.assertEqual(state['status'], 'review_required')
        partial = self.output / 'attempt-000-stage-2/eval-stage-1-seed-101/evaluation.json'
        self.assertEqual(len(json.loads(partial.read_text())['episodes']), 33)

    def test_failed_gates_preserve_both_candidates_and_parity(self):
        self.execute()
        self.failed_gates = True
        state = self.execute(resume=True)
        self.assertEqual(state['status'], 'review_required')
        self.assertTrue(all(not chunk['accepted'] for chunk in state['completed_chunks']))
        self.assertEqual(sum(Path(command[1]).name == 'verify_export.py' for command in self.calls), 4)

    def test_changed_imported_checkpoint_blocks_training(self):
        self.execute()
        checkpoint, _ = runner.experiment_paths(self.output)
        checkpoint.write_bytes(b'changed')
        before = len(self.calls)
        with self.assertRaisesRegex(RuntimeError, 'Working checkpoint differs'):
            self.execute(resume=True)
        self.assertEqual(len(self.calls), before)

    def test_export_failure_prevents_prepared_state_and_training(self):
        with patch.object(runner, 'verify_candidate', side_effect=RuntimeError('Export mismatch')):
            with self.assertRaisesRegex(RuntimeError, 'Export mismatch'):
                self.execute()
        self.assertEqual(self.calls, [])
        self.assertFalse((self.output / 'state.json').exists())

    def test_retry_preserves_log_even_if_child_failed_before_creating_directory(self):
        (self.root / 'train.log').write_text('failed launch evidence')
        self.assertEqual(runner.unused_attempt_path(self.root, 'train').name, 'train-retry-1')
        self.assertEqual((self.root / 'train.log').read_text(), 'failed launch evidence')

    def test_incomplete_or_mismatched_evidence_cannot_start_next_chunk(self):
        report = self.report(1, 101)
        report['episodes'] = report['episodes'][:33]
        with self.assertRaisesRegex(RuntimeError, 'Incomplete'):
            runner.validate_complete_evaluation(report, 1, 101, report['model_sha256'])
        with self.assertRaisesRegex(RuntimeError, 'Incomplete'):
            runner.validate_complete_evaluation(self.report(1, 101), 1, 101, 'another-model')


class RecoveryExperimentTests(RewardExperimentFixture, unittest.TestCase):
    # Exercise the new state machine with fake processes, never a learner.
    def execute(self, resume=False, parent=None, approve=None):
        arguments = ['run_curriculum', '--project', str(self.project), '--output', str(self.output)]
        evidence = self.root / 'preflight.json'
        evidence.write_text(json.dumps(dict(ready=getattr(self, 'preflight_ready', True), contract=runner.RECOVERY_CONTRACT, loop=runner.LOOP_SETTINGS)))
        arguments += ['--resume'] if resume else ['--prepare-recovery', '--preflight-evidence', str(evidence)]
        if approve:
            arguments += ['--approve-stage2', str(approve)]
        with patch('sys.argv', arguments), patch.object(runner, 'validate_recovery_project'), \
                patch.object(runner, 'source_hashes', return_value={}), \
                patch.object(runner, 'checkpoint_step', side_effect=lambda path: int(path.read_text()) if path.exists() else 0), \
                patch.object(runner, 'run_owned', side_effect=self.command):
            runner.main()
        return json.loads((self.output / 'state.json').read_text())

    def report(self, stage, seed):
        return dict(super().report(stage, seed), contract='shared_move_wait_v2')

    def command(self, command, log):
        checkpoint, _ = runner.experiment_paths(self.output)
        if command[2] == 'train':
            checkpoint.parent.mkdir(parents=True, exist_ok=True)
        if command[2] == 'curriculum-eval' and int(command[-1]) == getattr(self, 'interrupt_seed', None):
            self.interrupt_seed = None
            self.fail_evaluation = True
        super().command(command, log)
        if command[2] == 'train' and getattr(self, 'interrupt_training', False):
            self.interrupt_training = False
            checkpoint.write_text('50000')
            raise KeyboardInterrupt
        if command[2] == 'curriculum-eval':
            (Path(command[-3]) / 'actions.jsonl').write_text('fixture trace')
        if Path(command[1]).name == 'verify_export.py':
            path = Path(command[4])
            path.mkdir()
            (path / 'result.json').write_text(json.dumps(dict(optimizer_restored=True,
                deterministic_actions_match=True, exports_byte_identical=True,
                restored_step=int(Path(command[2]).read_text()))))

    def test_old_unity_copy_cannot_silently_train_v1(self):
        with self.assertRaisesRegex(RuntimeError, 'verified Unity sources'):
            runner.validate_recovery_project(self.project)

    def test_prepare_is_random_and_does_not_launch(self):
        state = self.execute()
        self.assertEqual((state['stage'], state['step'], state['status']), (1, 0, 'prepared'))
        self.assertEqual(self.calls, [])
        self.assertFalse(runner.experiment_paths(self.output)[0].exists())
        manifest = json.loads((self.output / 'manifest.json').read_text())
        self.assertEqual(manifest['contract']['vector'], 32)
        self.assertNotIn('parent', manifest)
        self.assertEqual(manifest['stage1_seeds'], [18, 19, 20])
        with self.assertRaises(SystemExit):
            self.execute()

    def test_incomplete_preflight_blocks_training(self):
        self.preflight_ready = False
        state = self.execute()
        self.assertEqual(state['status'], 'preflight_blocked')
        with self.assertRaisesRegex(RuntimeError, 'verification is incomplete'):
            self.execute(resume=True)
        self.assertEqual(self.calls, [])

    def test_both_review_stops_and_explicit_checkpoint_decision(self):
        self.execute()
        state = self.execute(resume=True)
        self.assertEqual(state['status'], 'review_required')
        self.assertEqual(len(state['completed_chunks']), 1)
        self.assertEqual(state['stage'], 1)
        before = len(self.calls)
        self.execute(resume=True)
        self.assertEqual(len(self.calls), before)
        selected = Path(state['completed_chunks'][0]['directory']) / 'checkpoint.pt'
        state = self.execute(resume=True, approve=selected)
        self.assertEqual(state['stage'], 2)
        self.assertEqual(state['status'], 'prepared')
        self.assertEqual(sum(c[2] == 'train' for c in self.calls), 1)
        state = self.execute(resume=True)
        self.assertEqual((state['stage'], state['status']), (2, 'review_required'))
        self.assertEqual(len(state['completed_chunks']), 3)
        training = [c for c in self.calls if c[2] == 'train']
        self.assertEqual([c[c.index('--training-seed') + 1] for c in training], ['18', '21', '22'])
        self.assertNotIn('--resume', training[0])
        self.assertTrue(all('--resume' in c for c in training[1:]))
        before = len(self.calls)
        self.execute(resume=True)
        self.assertEqual(len(self.calls), before)
        with self.assertRaisesRegex(RuntimeError, 'Stage 1 review'):
            self.execute(resume=True, approve=selected)

    def test_failed_stage1_uses_three_seeds_then_stops_without_transition(self):
        self.execute()
        self.failed_gates = True
        state = self.execute(resume=True)
        self.assertEqual((state['stage'], state['status']), (1, 'review_required'))
        training = [c for c in self.calls if c[2] == 'train']
        self.assertEqual([c[c.index('--training-seed') + 1] for c in training], ['18', '19', '20'])
        self.assertEqual([c['target'] for c in state['completed_chunks']], [100000, 200000, 300000])
        selected = Path(state['completed_chunks'][0]['directory']) / 'checkpoint.pt'
        with self.assertRaisesRegex(RuntimeError, 'passing Stage 1'):
            self.execute(resume=True, approve=selected)

    def test_interrupted_set_retries_before_more_learning(self):
        self.execute()
        self.fail_evaluation = True
        with self.assertRaises(KeyboardInterrupt):
            self.execute(resume=True)
        before = len(self.calls)
        state = self.execute(resume=True)
        self.assertEqual(self.calls[before][2], 'curriculum-eval')
        self.assertIn('retry-1', self.calls[before][-3])
        self.assertEqual(sum(c[2] == 'train' for c in self.calls), 1)
        self.assertEqual(state['status'], 'review_required')

    def test_completed_seed_is_reused_and_only_partial_seed_retries(self):
        self.execute()
        self.interrupt_seed = 102
        with self.assertRaises(KeyboardInterrupt):
            self.execute(resume=True)
        before = len(self.calls)
        self.execute(resume=True)
        self.assertEqual(self.calls[before][2], 'curriculum-eval')
        self.assertEqual(self.calls[before][-1], '102')
        self.assertEqual(sum(c[2] == 'curriculum-eval' and c[-1] == '101' for c in self.calls), 1)
        partial = self.output / 'attempt-000-stage-1/eval-stage-1-seed-102/evaluation.json'
        self.assertEqual(len(json.loads(partial.read_text())['episodes']), 33)

    def test_partial_training_restores_before_retrying_same_chunk_seed(self):
        self.execute()
        self.interrupt_training = True
        with self.assertRaises(KeyboardInterrupt):
            self.execute(resume=True)
        before = len(self.calls)
        state = self.execute(resume=True)
        self.assertEqual(Path(self.calls[before][1]).name, 'verify_export.py')
        training = [c for c in self.calls if c[2] == 'train']
        self.assertEqual([c[c.index('--training-seed') + 1] for c in training], ['18', '18'])
        self.assertIn('--resume', training[-1])
        self.assertEqual(len(state['completed_chunks']), 1)

    def test_missing_completed_fixtures_block_all_children(self):
        self.execute()
        state = self.execute(resume=True)
        evaluation = Path(state['completed_chunks'][0]['evaluations']['eval-stage-1-seed-101'])
        (evaluation / 'action-fixtures.npz').unlink()
        before = len(self.calls)
        with self.assertRaises((RuntimeError, FileNotFoundError)):
            self.execute(resume=True)
        self.assertEqual(len(self.calls), before)

    def test_stage2_failure_still_stops_after_two_chunks(self):
        self.execute()
        state = self.execute(resume=True)
        selected = Path(state['completed_chunks'][0]['directory']) / 'checkpoint.pt'
        self.execute(resume=True, approve=selected)
        self.failed_gates = True
        state = self.execute(resume=True)
        self.assertEqual((state['stage'], state['status']), (2, 'review_required'))
        self.assertTrue(state['completed_chunks'][0]['accepted'])
        self.assertTrue(all(not c['accepted'] for c in state['completed_chunks'][1:]))
        self.assertTrue(selected.is_file())

    def test_manifest_tampering_blocks_resume(self):
        self.execute()
        path = self.output / 'manifest.json'
        manifest = json.loads(path.read_text())
        manifest['stage1_targets'] = [999999]
        path.write_text(json.dumps(manifest))
        with self.assertRaisesRegex(RuntimeError, 'manifest changed'):
            self.execute(resume=True)
        self.assertEqual(self.calls, [])

if __name__ == '__main__':
    unittest.main()
