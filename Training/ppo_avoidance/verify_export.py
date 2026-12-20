"""Re-export one pilot checkpoint twice and compare deterministic CPU decisions."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from mlagents.torch_utils import torch, set_torch_config
from mlagents.trainers.settings import NetworkSettings, TorchSettings
from mlagents.trainers.policy.torch_policy import TorchPolicy
from mlagents.trainers.torch_entities.networks import SimpleActor
from mlagents.trainers.torch_entities.model_serialization import ModelSerializer
from mlagents_envs.base_env import ActionSpec, BehaviorSpec, ObservationSpec, DimensionProperty, ObservationType

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ROS1/package/python'))
from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoint', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    original = PilotPolicy(args.model)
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
    spec = BehaviorSpec(specs, ActionSpec.create_hybrid(1, (2,)))
    set_torch_config(TorchSettings(device='cpu'))
    # Release 23 does not reset Torch's default device when switching CUDA -> CPU.
    torch.set_default_device('cpu')
    policy = TorchPolicy(17, spec, NetworkSettings(hidden_units=128, num_layers=2, normalize=False),
                         SimpleActor, dict(conditional_sigma=False, tanh_squash=False))
    checkpoint = torch.load(args.checkpoint, map_location='cpu', weights_only=False)
    policy.actor.load_state_dict(checkpoint['Policy'], strict=True)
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
    result = dict(samples=8, deterministic_actions_match=True, exports_byte_identical=hashes[0] == hashes[1],
                  export_sha256=hashes)
    (args.output / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
