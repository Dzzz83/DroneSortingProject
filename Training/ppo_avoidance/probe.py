"""Capture real Unity pilot tensors, hybrid decisions and warmed CPU latency."""
import argparse
import json
import os
from pathlib import Path
import sys
import time
import numpy as np
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from evaluate import onnx_policy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    params = EnvironmentParametersChannel()
    params.set_float_parameter('eval_seed', 17.)
    engine = EngineConfigurationChannel()
    engine.set_configuration_parameters(time_scale=20., target_frame_rate=-1)
    policy = onnx_policy(args.model, pilot=True)
    samples = []
    env = UnityEnvironment(file_name=None, side_channels=[params, engine], timeout_wait=120)
    try:
        env.reset()
        behavior = next(name for name in env.behavior_specs if name.startswith('DronePolicyPilot'))
        spec = env.behavior_specs[behavior]
        assert spec.action_spec.continuous_size == 1
        assert list(spec.action_spec.discrete_branches) == [2]
        for step in range(12):
            decision, _ = env.get_steps(behavior)
            if len(decision):
                actions = policy(decision.obs)
                repeated = policy(decision.obs)
                np.testing.assert_array_equal(actions.continuous, repeated.continuous)
                np.testing.assert_array_equal(actions.discrete, repeated.discrete)
                values = {len(array.shape): array for array in decision.obs}
                vector = values[2][0]
                grid = values.get(4)
                if grid is not None:
                    side = int(os.environ.get('PPO_SHARED_GRID', '64'))
                    assert grid.shape[1:] == (5, side, side), grid.shape
                    if 'PPO_SHARED_GRID' not in os.environ:
                        assert grid[0, 2, 0, 0] == -.5 and grid[0, 3, 0, 0] == .75
                    expected = 32 if os.environ.get('PPO_CONTRACT') == 'shared_move_wait_v2' else 28
                    assert vector.shape == (expected,), vector.shape
                samples.append(dict(vector=vector.tolist(),
                    grid=[] if grid is None else grid[0].reshape(-1).tolist(),
                    turn=float(actions.continuous[0, 0]), move=int(actions.discrete[0, 0])))
                env.set_actions(behavior, actions)
            env.step()
        observations = [array[:1].copy() for array in decision.obs]
    finally:
        env.close()
    for _ in range(20):
        policy(observations)
    timings = []
    for _ in range(200):
        start = time.perf_counter()
        policy(observations)
        timings.append((time.perf_counter() - start) * 1000)
    arrays = {'obs_' + str(i): np.asarray([sample['grid'] for sample in samples], np.float32).reshape(-1, 5, side, side)
              if obs.ndim == 4 else np.asarray([sample['vector'] for sample in samples], np.float32)
              for i, obs in enumerate(observations)}
    np.savez_compressed(args.output.with_suffix('.npz'), **arrays,
                        turns=np.asarray([[sample['turn']] for sample in samples], np.float32),
                        moves=np.asarray([[sample['move']] for sample in samples], np.int32))
    args.output.write_text(json.dumps(dict(samples=samples), separators=(',', ':')) + '\n')
    args.output.with_suffix('.metrics.json').write_text(json.dumps(dict(
        samples=len(samples), observation_shapes=[list(a.shape) for a in observations],
        median_inference_ms=float(np.median(timings)), p99_inference_ms=float(np.percentile(timings, 99))), indent=2)+'\n')
    print('Signed tensor and deterministic hybrid probe passed:', args.output)


if __name__ == '__main__':
    main()
