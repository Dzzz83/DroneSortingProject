"""Numerical pinned PPO value-loss check; never update weights or patch ML-Agents."""
import argparse
import json
from pathlib import Path

from mlagents.torch_utils import torch
from mlagents.trainers.buffer import RewardSignalUtil
from mlagents.trainers.torch_entities.utils import ModelUtils


def measure(prediction, old, target):
    value = torch.tensor([prediction], dtype=torch.float32, requires_grad=True)
    loss = ModelUtils.trust_region_value_loss({'extrinsic': value},
        {'extrinsic': torch.tensor([old])}, {'extrinsic': torch.tensor([target])},
        .2, torch.ones(1))
    loss.backward()
    return dict(loss=loss.item(), gradient=value.grad.item())


def check():
    assert RewardSignalUtil.value_estimates_key('extrinsic') == RewardSignalUtil.returns_key('extrinsic')
    records = []
    for prediction in (.1, 1.5, -1., 2.5):
        aliased = measure(prediction, 2., 2.)
        separate = measure(prediction, 0., 2.)
        records.append(dict(prediction=prediction, old=0., target=2., aliased=aliased, separate=separate))
    assert abs(records[0]['aliased']['loss'] - records[0]['separate']['loss']) < 1e-6
    assert records[1]['aliased']['gradient'] == -1. and records[1]['separate']['gradient'] == 0.
    assert abs(records[1]['separate']['loss'] - 3.24) < 1e-5
    # Supplying a different old-value field to value loss does not mutate GAE
    # inputs or actor-loss tensors; no key correction is installed here.
    advantage = torch.tensor([1., -1.])
    log_prob = torch.tensor([-.3, -.6]); old_log_prob = torch.tensor([-.4, -.5])
    inputs = [advantage.clone(), log_prob.clone(), old_log_prob.clone()]
    actor_before = ModelUtils.trust_region_policy_loss(advantage, log_prob, old_log_prob, torch.ones(2), .2)
    measure(1.5, 0., 2.)
    actor_after = ModelUtils.trust_region_policy_loss(advantage, log_prob, old_log_prob, torch.ones(2), .2)
    assert torch.equal(actor_before, actor_after)
    assert all(torch.equal(a, b) for a, b in zip(inputs, [advantage, log_prob, old_log_prob]))
    return dict(key_alias=True, material_value_loss_difference=True, optimizer_updates=0,
                installed_trainer_modified=False, actor_inputs_unchanged=True, cases=records)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    with args.output.open('x') as stream:
        json.dump(check(), stream, indent=2)
