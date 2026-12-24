"""Replay real shared-grid episodes and verify terminal contact while waiting."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from mlagents_envs.base_env import ActionTuple
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.stats_side_channel import StatsSideChannel


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--reward-schedule', choices=('baseline', 'stage2_reward_v1', 'loop_recovery_v2'), default='baseline')
    parser.add_argument('--contract', choices=('shared_move_wait_v1', 'shared_move_wait_v2'), default='shared_move_wait_v1')
    args = parser.parse_args()
    parameters = EnvironmentParametersChannel()
    parameters.set_float_parameter('eval_seed', 2.)  # First encounter is overtaking.
    engine = EngineConfigurationChannel()
    engine.set_configuration_parameters(time_scale=20., target_frame_rate=-1)
    stats = StatsSideChannel()
    env = UnityEnvironment(file_name=None, side_channels=[parameters, engine, stats], timeout_wait=120)
    attempts = []
    try:
        for replay in range(2):
            env.reset()
            behavior = next(name for name in env.behavior_specs if name.startswith('DronePolicyPilot'))
            frames = []
            for step in range(150):
                decision, terminal = env.get_steps(behavior)
                if len(terminal):
                    assert not terminal.interrupted.any(), 'Contact must terminate, not truncate'
                    expected = -3. if args.reward_schedule != 'baseline' else -1.
                    # Contact may occur on any of the five physics ticks between decisions.
                    assert ((terminal.reward >= expected - .00101) &
                            (terminal.reward <= expected - .00019)).all(), terminal.reward
                    outcomes = stats.get_and_reset_stats()
                    contact = [value for value, aggregation in outcomes.get('Avoidance/ContactRate', [])]
                    assert contact and all(value == 1 for value in contact), outcomes
                    attempts.append(dict(decisions=step, frames=frames, terminal_reward=terminal.reward.tolist(), contact=contact))
                    break
                assert len(decision) == 1, 'This control requires --arenas 1'
                shapes = {tuple(array.shape[1:]) for array in decision.obs}
                assert shapes == {(32 if args.contract == 'shared_move_wait_v2' else 28,), (5, 48, 48)}, shapes
                assert all(np.isfinite(array).all() for array in decision.obs)
                frames.append([hashlib.sha256(array.tobytes()).hexdigest() for array in decision.obs])
                env.set_actions(behavior, ActionTuple(continuous=np.zeros((1, 1), np.float32),
                                                     discrete=np.zeros((1, 1), np.int32)))
                env.step()
            else:
                raise AssertionError('Waiting agent did not terminate on the overtaking proxy')
        assert attempts[0] == attempts[1], 'Seed/reset did not replay tensors and terminal contact'
    finally:
        env.close()
    args.output.write_text(json.dumps(dict(passed=True, reward_schedule=args.reward_schedule, seed=2, move=0, attempts=attempts), indent=2) + '\n')
    print('Stationary contact and seeded episode replay passed:', args.output)


if __name__ == '__main__':
    main()
