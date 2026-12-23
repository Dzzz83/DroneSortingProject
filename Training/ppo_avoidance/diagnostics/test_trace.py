"""No learner or optimizer steps. Exercise the pinned trainer on CPU fixtures."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from mlagents.plugins.trainer_type import register_trainer_plugins
from mlagents.torch_utils import torch, set_torch_config
from mlagents.trainers.behavior_id_utils import BehaviorIdentifiers
from mlagents.trainers.settings import TorchSettings, TrainerSettings
from mlagents.trainers.trajectory import AgentExperience, Trajectory
from mlagents.trainers.torch_entities.action_log_probs import LogProbsTuple
from mlagents_envs.base_env import (ActionSpec, ActionTuple, BehaviorSpec,
                                    DimensionProperty, ObservationSpec, ObservationType)

from trace_ppo import Trace, TorchPPOOptimizer, trainer
from mlagents.trainers.buffer import RewardSignalUtil, RewardSignalKeyPrefix


class TraceTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'decisions.csv'
        self.trace = Trace(self.path)
        self.path.write_text('seed,decision,turn,move,time,progress,rejection,loop,terminal,outcome\n'
                             '1,0,1,1,-0.001,0,0,0,0,\n'
                             '1,1,0,0,-0.001,0,0,0,-2,Timeout\n')
        register_trainer_plugins()
        set_torch_config(TorchSettings(device='cpu'))
        torch.set_default_device('cpu')
        settings = TrainerSettings.structure(dict(trainer_type='ppo', hyperparameters=dict(
            batch_size=2, buffer_size=2, num_epoch=2)), TrainerSettings)
        self.owner = trainer.PPOTrainer('Pilot', 10, settings, False, False, 18, directory.name)
        behavior = BehaviorIdentifiers.from_name_behavior_id('Pilot?team=0')
        shapes = [(5, 48, 48), (32,)]
        specs = [ObservationSpec(shape, (DimensionProperty.NONE,) + (DimensionProperty.TRANSLATIONAL_EQUIVARIANCE,) * (len(shape) - 1),
                                 ObservationType.DEFAULT, str(shape)) for shape in shapes]
        spec = BehaviorSpec(specs, ActionSpec.create_hybrid(1, (2,)))
        self.owner.add_policy(behavior, self.owner.create_policy(behavior, spec))
        obs = [np.zeros(shape, np.float32) for shape in shapes]
        self.segments = []
        for turn, move, reward, done in [(4., 1, -.001, False), (0., 0, -2.001, True)]:
            action = ActionTuple(np.array([turn], 'f'), np.array([move], 'i'))
            logs = LogProbsTuple(np.array([-.2], 'f'), np.array([-.3], 'f'))
            step = AgentExperience(obs, reward, done, action, logs, None, np.zeros(1), False, None, [], 0.)
            self.segments.append(Trajectory([step], obs, [], 'agent', behavior.behavior_id))

    def replay(self):
        for segment in self.segments:
            self.owner._process_trajectory(segment)
        self.owner._update_policy()

    def test_trace_without_learning(self):
        # Inference mode normally discards experience. Keep these two synthetic
        # rows to exercise real normalization and shuffling with a no-op update.
        def keep(owner, batch):
            batch.resequence_and_append(owner.update_buffer, training_length=1)

        with patch.object(trainer.PPOTrainer, '_append_to_update_buffer', keep), \
                patch.object(TorchPPOOptimizer, 'update', lambda *args: {}):
            rng = torch.get_rng_state()
            self.trace.run(self.replay)
            self.assertTrue(torch.equal(rng, torch.get_rng_state()))
        root = self.trace.directory
        self.assertEqual(json.loads((root / 'complete.json').read_text())['updates'], 2)
        with np.load(root / 'rollout-0000001.npz') as segment:
            self.assertEqual(segment['bootstrap'], 0)
            np.testing.assert_allclose(segment['target'], [-2.001], atol=1e-6)
            np.testing.assert_allclose(segment['value'] + segment['advantage'], segment['target'])
        for path in root.glob('update-*.npz'):
            with np.load(path) as update:
                np.testing.assert_array_equal(update['loss_old_value'], update['loss_target'])
                np.testing.assert_allclose(update['normalized_advantage'], 1 - 2 * update['row'], atol=1e-5)
                np.testing.assert_array_equal(update['before_log_prob'], update['after_log_prob'])

    def test_distinct_old_key_preserves_gae_actor_and_truncated_bootstrap(self):
        torch.manual_seed(23)
        self.setUp()
        np.random.seed(23)
        def keep(owner, batch):
            batch.resequence_and_append(owner.update_buffer, training_length=1)

        with patch.object(trainer.PPOTrainer, '_append_to_update_buffer', keep), \
                patch.object(TorchPPOOptimizer, 'update', lambda *args: {}):
            self.trace.run(self.replay)
        original = {}
        for path in self.trace.directory.glob('*.npz'):
            with np.load(path) as data:
                original[path.name] = {key: data[key].copy() for key in data.files}
        torch.manual_seed(23)
        self.setUp()
        np.random.seed(23)
        self.trace.correct_value_key = True
        with patch.object(trainer.PPOTrainer, '_append_to_update_buffer', keep), \
                patch.object(TorchPPOOptimizer, 'update', lambda *args: {}):
            self.trace.run(self.replay)
        self.assertEqual(RewardSignalUtil.value_estimates_key('extrinsic'), RewardSignalUtil.returns_key('extrinsic'))
        for path in self.trace.directory.glob('*.npz'):
            with np.load(path) as data:
                if path.name.startswith('rollout'):
                    for key in ('value', 'bootstrap', 'reward', 'advantage', 'target', 'done'):
                        np.testing.assert_array_equal(data[key], original[path.name][key])
                else:
                    for key in ('before_log_prob', 'after_log_prob', 'normalized_advantage', 'loss_target'):
                        np.testing.assert_array_equal(data[key], original[path.name][key])
                    self.assertFalse(np.array_equal(data['loss_old_value'], data['loss_target']))
        with np.load(self.trace.directory / 'rollout-0000000.npz') as first:
            self.assertFalse(first['done'][0])
            self.assertTrue(np.isfinite(first['bootstrap']).all())

    def test_checkpoint_load_maps_to_cpu_only_within_trace(self):
        checkpoint = self.path.parent / 'checkpoint.pt'
        torch.save({'value': torch.tensor([2.])}, checkpoint)
        original_load = torch.load

        def keep(owner, batch):
            batch.resequence_and_append(owner.update_buffer, training_length=1)

        def restore_and_replay():
            restored = torch.load(checkpoint)
            torch.testing.assert_close(restored['value'], torch.tensor([2.]))
            self.replay()

        with patch.object(trainer.PPOTrainer, '_append_to_update_buffer', keep), \
                patch.object(TorchPPOOptimizer, 'update', lambda *args: {}), \
                patch.object(torch, 'load', wraps=original_load) as loader:
            self.trace.run(restore_and_replay)
            loader.assert_called_once_with(checkpoint, map_location='cpu')
        self.assertIs(torch.load, original_load)

    def test_misalignment_stops_before_update(self):
        self.path.write_text(self.path.read_text().replace('1,0,1,1', '1,0,0,1'))
        with self.assertRaisesRegex(RuntimeError, 'mismatch'):
            self.trace.run(lambda: self.owner._process_trajectory(self.segments[0]))
        self.assertFalse((self.trace.directory / 'complete.json').exists())


if __name__ == '__main__':
    unittest.main()
