"""Single-arena v2 ML-Agents entry point. Install process-local observers only."""
import csv
from contextlib import nullcontext
from functools import partial
import json
import os
import shutil
from pathlib import Path
from unittest.mock import patch

import numpy as np
from mlagents.torch_utils import torch
from mlagents.trainers import learn
from mlagents.trainers.buffer import BufferKey as Key, RewardSignalKeyPrefix, RewardSignalUtil
from mlagents.trainers.ppo import trainer
from mlagents.trainers.ppo.optimizer_torch import TorchPPOOptimizer
from mlagents.trainers.torch_entities.agent_action import AgentAction
from mlagents.trainers.torch_entities.utils import ModelUtils
from mlagents.trainers.trajectory import ObsUtil

# An extra field follows the trainer's actual permutation through all epochs.
# IDs are zero-based CSV data rows within this launch, including on resume.
ROW = (RewardSignalKeyPrefix.VALUE_ESTIMATES, 'trace_row')


def save(path, **fields):
    if shutil.disk_usage(path.parent).free < 2 * 2**30:
        raise OSError('Less than 2 GiB free; stopping trace before disk exhaustion')
    temporary = path.with_suffix('.partial')
    with temporary.open('xb') as stream:
        np.savez_compressed(stream, **fields)
    temporary.rename(path)


@torch.no_grad()
def predictions(optimizer, batch):
    """Score the same sampled actions without sampling or advancing any RNG."""
    obs = [ModelUtils.list_to_tensor(field) for field in ObsUtil.from_buffer(batch, 2)]
    actor = optimizer.policy.actor
    encoding, _ = actor.network_body(obs)
    masks = ModelUtils.list_to_tensor(batch[Key.ACTION_MASK])
    distributions = actor.action_model._get_dists(encoding, masks)
    probabilities, _ = actor.action_model._get_probs_and_entropy(
        AgentAction.from_buffer(batch), distributions)
    values, _ = optimizer.critic.critic_pass(obs)
    return dict(log_prob=ModelUtils.to_numpy(probabilities.flatten()),
                turn_mean=ModelUtils.to_numpy(distributions.continuous.mean),
                turn_std=ModelUtils.to_numpy(distributions.continuous.std),
                move_probability=ModelUtils.to_numpy(distributions.discrete[0].probs[:, 1]),
                value=ModelUtils.to_numpy(values['extrinsic']))


def check_decisions(reader, batch):
    turns = np.clip(np.asarray(batch[Key.CONTINUOUS_ACTION]).ravel(), -3, 3) / 3
    moves = np.asarray(batch[Key.DISCRETE_ACTION]).ravel()
    for turn, move, reward, done in zip(turns, moves, batch[Key.ENVIRONMENT_REWARDS],
                                       batch[Key.DONE], strict=True):
        row = next(reader, None)
        if not row:
            raise RuntimeError('Missing Unity decision trace')
        total = sum(float(row[key]) for key in ('time', 'progress', 'rejection', 'loop', 'terminal'))
        # Unity component counters are cumulative float32, differenced per decision.
        if not (abs(float(row['turn']) - turn) < 1e-6 and int(row['move']) == move
                and abs(total - reward) < 1e-5 and bool(row['outcome']) == bool(done)):
            raise RuntimeError(f"Unity/trainer mismatch at seed {row['seed']} decision {row['decision']}")


class Trace:
    def __init__(self, csv_path, correct_value_key=False):
        self.correct_value_key = correct_value_key
        self.csv_path = csv_path
        self.directory = csv_path.parent / 'learning'
        self.directory.mkdir()
        self.rows = self.updates = 0
        self.stream = None
        self.estimates = None

    def record_rollout(self, owner, batch):
        if self.stream is None:
            self.stream = self.csv_path.open(newline='')
            self.reader = csv.DictReader(self.stream)
            modules = {**owner.policy.get_modules(), **owner.optimizer.get_modules()}
            torch.save({name: module.state_dict() for name, module in modules.items()},
                       self.directory / 'initial.pt')
        check_decisions(self.reader, batch)
        count = batch.num_experiences
        indices = np.arange(self.rows, self.rows + count)
        batch[ROW].set(indices)
        grid, vector = ObsUtil.from_buffer(batch, 2)
        if self.estimates is None:
            raise RuntimeError('Missing GAE inputs for rollout')
        value, bootstrap = self.estimates
        self.estimates = None
        save(self.directory / f'rollout-{self.rows:07d}.npz',
             row=indices, step=owner.get_step, grid=grid, vector=vector,
             next_grid=batch[ObsUtil.get_name_at_next(0)][-1],
             next_vector=batch[ObsUtil.get_name_at_next(1)][-1],
             turn=batch[Key.CONTINUOUS_ACTION], move=batch[Key.DISCRETE_ACTION],
             action_mask=batch[Key.ACTION_MASK], done=batch[Key.DONE],
             reward=batch[Key.ENVIRONMENT_REWARDS], value=value, bootstrap=bootstrap,
             advantage=batch[Key.ADVANTAGES], target=batch[Key.DISCOUNTED_RETURNS],
             turn_log_prob=batch[Key.CONTINUOUS_LOG_PROBS],
             move_log_prob=batch[Key.DISCRETE_LOG_PROBS])
        self.rows += count

    def run(self, entry_point):
        # Release 23 stores old values and returns under the same key. Capture
        # actual GAE inputs before the trainer writes its targets over that key.
        gae = trainer.get_gae
        append = trainer.PPOTrainer._append_to_update_buffer
        update = TorchPPOOptimizer.update

        def capture_gae(**kwargs):
            self.estimates = (np.copy(kwargs['value_estimates']), np.copy(kwargs['value_next']))
            return gae(**kwargs)

        def capture_rollout(owner, agentbuffer_trajectory):
            self.record_rollout(owner, agentbuffer_trajectory)
            return append(owner, agentbuffer_trajectory)

        def capture_update(optimizer, batch, num_sequences):
            before = predictions(optimizer, batch)
            stats = update(optimizer, batch, num_sequences)
            after = predictions(optimizer, batch)
            save(self.directory / f'update-{self.updates:07d}.npz',
                 row=batch[ROW], step=optimizer.policy.get_current_step(),
                 normalized_advantage=batch[Key.ADVANTAGES],
                 loss_old_value=batch[RewardSignalUtil.value_estimates_key('extrinsic')],
                 loss_target=batch[RewardSignalUtil.returns_key('extrinsic')],
                 stats=json.dumps(stats, default=float),
                 **{'before_' + key: value for key, value in before.items()},
                 **{'after_' + key: value for key, value in after.items()})
            self.updates += 1
            return stats

        try:
            # Transferred checkpoints retain their original CUDA storage tags.
            # Map loads inside this CPU trace process without changing ML-Agents
            # on disk or rewriting the preserved parent checkpoint.
            with patch.object(torch, 'load', partial(torch.load, map_location='cpu')), \
                    patch.object(trainer, 'get_gae', capture_gae), \
                    patch.object(trainer.PPOTrainer, '_append_to_update_buffer', capture_rollout), \
                    patch.object(TorchPPOOptimizer, 'update', capture_update), \
                    (patch.object(RewardSignalUtil, 'value_estimates_key',
                        side_effect=lambda name: (RewardSignalKeyPrefix.VALUE_ESTIMATES, name))
                     if self.correct_value_key else nullcontext()):
                entry_point()
        finally:
            if self.stream:
                self.stream.close()
        if not self.rows:
            raise RuntimeError('Trainer exited without a rollout trace')
        (self.directory / 'complete.json').write_text(json.dumps(
            dict(version=1, rows=self.rows, updates=self.updates, correct_value_key=self.correct_value_key)) + '\n')


if __name__ == '__main__':
    Trace(Path(os.environ['PPO_DECISION_TRACE']),
          correct_value_key=os.environ.get('PPO_CRITIC_FIX') == '1').run(learn.main)
