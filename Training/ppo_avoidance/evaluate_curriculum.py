"""Evaluate one fixed curriculum stage, retaining explicit outcomes and actions."""
import argparse
import hashlib
import json
from pathlib import Path
import statistics

import numpy as np
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.stats_side_channel import StatsSideChannel

from evaluate import onnx_policy
from curriculum import evaluation_passes


def metric(stats, name):
    values = stats.get('Avoidance/' + name, stats.get('Curriculum/' + name, []))
    if len(values) != 1 or not np.isfinite(values[0][0]):
        raise RuntimeError('Missing or ambiguous episode metric: ' + name)
    return float(values[0][0])


def summarize(records):
    groups = {}
    for record in records:
        label = 'layout_%d_encounter_%d' % (record['layout'], record['encounter'])
        groups.setdefault(label, []).append(record)
    summaries = {}
    for label, episodes in groups.items():
        goal_times = [record['seconds'] for record in episodes if record['outcome'] == 'goal']
        summaries[label] = dict(episodes=len(episodes),
            outcomes={outcome: sum(record['outcome'] == outcome for record in episodes)
                      for outcome in ('goal', 'contact', 'timeout')},
            mean_waiting_seconds=statistics.mean(record['waiting_seconds'] for record in episodes),
            total_rejections=sum(record['rejections'] for record in episodes),
            median_goal_seconds=statistics.median(goal_times) if goal_times else None)
    return summaries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('output', type=Path, help='New evaluation directory')
    parser.add_argument('--stage', type=int, choices=range(1, 7), required=True)
    parser.add_argument('--seed', type=int, default=101)
    parser.add_argument('--episodes', type=int, default=100)
    args = parser.parse_args()
    if args.seed <= 0 or args.episodes <= 0:
        parser.error('Seed and episode count must be positive')
    args.output.mkdir(parents=True, exist_ok=False)
    parameters = EnvironmentParametersChannel()
    parameters.set_float_parameter('eval_seed', float(args.seed))
    parameters.set_float_parameter('curriculum_stage', float(args.stage))
    engine = EngineConfigurationChannel()
    engine.set_configuration_parameters(time_scale=20., target_frame_rate=-1)
    stats = StatsSideChannel()
    policy = onnx_policy(str(args.model), pilot=True)
    model_hash = hashlib.sha256(args.model.read_bytes()).hexdigest()
    report = dict(stage=args.stage, seed=args.seed, model_sha256=model_hash, episodes=[])
    samples, sample_turns, sample_moves = [], [], []
    env = UnityEnvironment(file_name=None, side_channels=[parameters, engine, stats], timeout_wait=300)
    try:
        env.reset()
        behavior = next(name for name in env.behavior_specs if name.startswith('DronePolicyPilot'))
        stats.get_and_reset_stats()
        digest = hashlib.sha256()
        decisions = 0
        with (args.output / 'actions.jsonl').open('w') as trace:
            while len(report['episodes']) < args.episodes:
                decision, terminal = env.get_steps(behavior)
                episode_stats = stats.get_and_reset_stats()
                if len(terminal):
                    if len(terminal) != 1:
                        raise RuntimeError('Curriculum evaluation requires exactly one arena')
                    goal, contact, timeout = [metric(episode_stats, key) for key in
                                              ('GoalRate', 'ContactRate', 'TimeoutRate')]
                    if (goal, contact, timeout).count(1.) != 1 or any(
                            value not in (0., 1.) for value in (goal, contact, timeout)):
                        raise RuntimeError('Invalid terminal outcome metrics')
                    outcome = 'goal' if goal else 'contact' if contact else 'timeout'
                    report['episodes'].append(dict(episode=len(report['episodes']), outcome=outcome,
                        stage=int(metric(episode_stats, 'Stage')), seconds=metric(episode_stats, 'ElapsedSeconds'),
                        waiting_seconds=metric(episode_stats, 'WaitingSeconds'),
                        rejections=int(metric(episode_stats, 'RejectedActions')),
                        layout=int(metric(episode_stats, 'Layout')), movers=int(metric(episode_stats, 'Movers')),
                        encounter=int(metric(episode_stats, 'Encounter')), decisions=decisions,
                        action_observation_sha256=digest.hexdigest()))
                    (args.output / 'evaluation.json').write_text(json.dumps(report, indent=2) + '\n')
                    print('Episode', len(report['episodes']), outcome, flush=True)
                    digest = hashlib.sha256()
                    decisions = 0
                    if len(report['episodes']) == args.episodes:
                        break
                if len(decision):
                    if len(decision) != 1:
                        raise RuntimeError('Curriculum evaluation requires exactly one arena')
                    actions = policy(decision.obs)
                    observation_hash = hashlib.sha256(b''.join(obs.tobytes() for obs in decision.obs)).hexdigest()
                    row = dict(episode=len(report['episodes']), decision=decisions,
                               observations_sha256=observation_hash,
                               turn=float(actions.continuous[0, 0]), move=int(actions.discrete[0, 0]))
                    encoded = json.dumps(row, sort_keys=True)
                    trace.write(encoded + '\n')
                    digest.update(encoded.encode())
                    # Two real observation/action samples from every episode,
                    # rather than a consecutive prefix of the first layout.
                    if decisions in (0, 10):
                        samples.append([obs.copy() for obs in decision.obs])
                        sample_turns.append(actions.continuous.copy())
                        sample_moves.append(actions.discrete.copy())
                    env.set_actions(behavior, actions)
                    decisions += 1
                    if decisions > 3010:
                        raise RuntimeError('Episode exceeded the 300-second simulation bound')
                env.step()
    finally:
        env.close()
        report['passed'] = evaluation_passes(report, args.stage, args.seed)
        report['by_scenario'] = summarize(report['episodes'])
        (args.output / 'evaluation.json').write_text(json.dumps(report, indent=2) + '\n')
        if samples:
            arrays = {'obs_' + str(i): np.concatenate([sample[i] for sample in samples])
                      for i in range(len(samples[0]))}
            np.savez_compressed(args.output / 'action-fixtures.npz', **arrays,
                                turns=np.concatenate(sample_turns), moves=np.concatenate(sample_moves))
    print(json.dumps(dict(passed=report['passed'], episodes=len(report['episodes']), model_sha256=model_hash)))


if __name__ == '__main__':
    main()
