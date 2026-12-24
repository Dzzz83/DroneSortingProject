"""Re-export one pilot checkpoint twice and compare deterministic CPU decisions."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
import yaml
from mlagents.torch_utils import torch, set_torch_config
from mlagents.trainers.settings import NetworkSettings, TorchSettings, TrainerSettings
from mlagents.trainers.policy.torch_policy import TorchPolicy
from mlagents.trainers.ppo.optimizer_torch import TorchPPOOptimizer
from mlagents.plugins.trainer_type import register_trainer_plugins
from mlagents.trainers.torch_entities.networks import SimpleActor
from mlagents.trainers.torch_entities.model_serialization import ModelSerializer
from mlagents_envs.base_env import ActionSpec, BehaviorSpec, ObservationSpec, DimensionProperty, ObservationType

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ROS1/package/python'))
from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy


def assert_state_equal(actual, expected):
    """Check loaded tensors and Adam moments without performing an update."""
    if isinstance(expected, dict):
        assert actual.keys() == expected.keys()
        for key in expected:
            assert_state_equal(actual[key], expected[key])
    elif isinstance(expected, (list, tuple)):
        assert len(actual) == len(expected)
        for value, reference in zip(actual, expected):
            assert_state_equal(value, reference)
    elif isinstance(expected, torch.Tensor):
        torch.testing.assert_close(actual.cpu(), expected.cpu(), rtol=0, atol=0)
    else:
        assert actual == expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoint', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--contract', choices=('shared_move_wait_v1', 'shared_move_wait_v2'))
    parser.add_argument('--fixtures', type=Path, help='Recorded evaluation observations and actions')
    parser.add_argument('--trainer-config', type=Path, help='Also strictly restore optimizer, critic and global step')
    args = parser.parse_args()
    original = PilotPolicy(args.model)
    if args.contract and (original.vector_size != (32 if args.contract == 'shared_move_wait_v2' else 28) or original.side != 48):
        raise ValueError('Export does not match the selected Move/Wait contract')
    specs = []
    observations = []
    rng = np.random.RandomState(17)
    for value in original.inputs:
        if value.name == 'action_masks':
            continue
        shape = tuple(value.shape[1:])
        properties = ((DimensionProperty.NONE, DimensionProperty.TRANSLATIONAL_EQUIVARIANCE,
                       DimensionProperty.TRANSLATIONAL_EQUIVARIANCE) if len(shape) == 3
                      else (DimensionProperty.NONE,))
        specs.append(ObservationSpec(shape, properties, ObservationType.DEFAULT, value.name))
        observations.append(rng.uniform(-1., 1., (8, *shape)).astype(np.float32))
    if args.fixtures:
        with np.load(args.fixtures) as fixture:
            observations = [fixture['obs_' + str(i)] for i in range(len(specs))]
            recorded_turns, recorded_moves = original(observations)
            np.testing.assert_allclose(recorded_turns, fixture['turns'], rtol=0, atol=1e-6)
            np.testing.assert_array_equal(recorded_moves, fixture['moves'])
    spec = BehaviorSpec(specs, ActionSpec.create_hybrid(1, (2,)))
    set_torch_config(TorchSettings(device='cpu'))
    # Release 23 does not reset Torch's default device when switching CUDA -> CPU.
    torch.set_default_device('cpu')
    policy = TorchPolicy(17, spec, NetworkSettings(hidden_units=128, num_layers=2, normalize=False),
                         SimpleActor, dict(conditional_sigma=False, tanh_squash=False))
    checkpoint = torch.load(args.checkpoint, map_location='cpu', weights_only=False)
    policy.actor.load_state_dict(checkpoint['Policy'], strict=True)
    restored_step = None
    if args.trainer_config:
        register_trainer_plugins()
        settings = TrainerSettings.structure(
            yaml.safe_load(args.trainer_config.read_text())['behaviors']['DronePolicyPilot'], TrainerSettings)
        optimizer = TorchPPOOptimizer(policy, settings)
        modules = {**policy.get_modules(), **optimizer.get_modules()}
        if modules.keys() != checkpoint.keys():
            raise ValueError('Checkpoint modules differ from the configured trainer')
        for name, module in modules.items():
            if isinstance(module, torch.nn.Module):
                module.load_state_dict(checkpoint[name], strict=True)
            else:
                module.load_state_dict(checkpoint[name])
            assert_state_equal(module.state_dict(), checkpoint[name])
        restored_step = policy.get_current_step()
    policy.actor.eval()
    serializer = ModelSerializer(policy)
    args.output.mkdir(parents=True, exist_ok=False)
    turns, moves = original(observations)
    hashes = []
    for name in ('export-one', 'export-two'):
        path = args.output / name
        serializer.export_policy_model(str(path))
        model = path.with_suffix('.onnx')
        actual_turns, actual_moves = PilotPolicy(model)(observations)
        np.testing.assert_allclose(actual_turns, turns, rtol=0, atol=1e-6)
        np.testing.assert_array_equal(actual_moves, moves)
        hashes.append(hashlib.sha256(model.read_bytes()).hexdigest())
    assert hashes[0] == hashes[1], 'Repeated checkpoint exports differ'
    result = dict(samples=len(observations[0]), recorded_evaluation_actions=bool(args.fixtures),
                  deterministic_actions_match=True, exports_byte_identical=True,
                  optimizer_restored=bool(args.trainer_config), restored_step=restored_step,
                  export_sha256=hashes)
    (args.output / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
