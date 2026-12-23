"""Create an untrained v2 fixture for export/communicator checks. No optimizer step."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from mlagents.torch_utils import torch, set_torch_config
from mlagents.trainers.settings import NetworkSettings, TorchSettings, TrainerSettings
from mlagents.trainers.policy.torch_policy import TorchPolicy
from mlagents.trainers.ppo.optimizer_torch import TorchPPOOptimizer
from mlagents.plugins.trainer_type import register_trainer_plugins
from mlagents.trainers.torch_entities.networks import SimpleActor
from mlagents.trainers.torch_entities.model_serialization import ModelSerializer
from mlagents_envs.base_env import ActionSpec, BehaviorSpec, ObservationSpec, DimensionProperty, ObservationType
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ROS1/package/python'))
from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    register_trainer_plugins()
    set_torch_config(TorchSettings(device='cpu'))
    torch.set_default_device('cpu')
    specs = [ObservationSpec((5, 48, 48), (DimensionProperty.NONE,
             DimensionProperty.TRANSLATIONAL_EQUIVARIANCE, DimensionProperty.TRANSLATIONAL_EQUIVARIANCE),
             ObservationType.DEFAULT, 'GridSensor'),
             ObservationSpec((32,), (DimensionProperty.NONE,), ObservationType.DEFAULT, 'VectorSensor_size32')]
    policy = TorchPolicy(18, BehaviorSpec(specs, ActionSpec.create_hybrid(1, (2,))),
        NetworkSettings(hidden_units=128, num_layers=2, normalize=False), SimpleActor,
        dict(conditional_sigma=False, tanh_squash=False))
    config = yaml.safe_load(Path(__file__).with_name('ppo_curriculum.yaml').read_text())
    settings = TrainerSettings.structure(config['behaviors']['DronePolicyPilot'], TrainerSettings)
    optimizer = TorchPPOOptimizer(policy, settings)
    modules = {**policy.get_modules(), **optimizer.get_modules()}
    torch.save({name: module.state_dict() for name, module in modules.items()}, args.output / 'checkpoint.pt')
    assert policy.get_current_step() == 0
    ModelSerializer(policy).export_policy_model(str(args.output / 'model'))
    rng = np.random.RandomState(18)
    observations = [rng.uniform(-1, 1, (8, 5, 48, 48)).astype(np.float32),
                    rng.uniform(-1, 1, (8, 32)).astype(np.float32)]
    turn, move = PilotPolicy(args.output / 'model.onnx')(observations)
    np.savez_compressed(args.output / 'fixtures.npz', obs_0=observations[0], obs_1=observations[1], turns=turn, moves=move)
    (args.output / 'trainer.yaml').write_text(yaml.safe_dump(config))
    (args.output / 'result.json').write_text(json.dumps(dict(step=0, optimizer_updates=0, vector=32)))


if __name__ == '__main__':
    main()
