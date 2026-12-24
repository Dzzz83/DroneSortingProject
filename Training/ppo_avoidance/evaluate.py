"""Fixed-seed evaluation of DroneAvoidance policies in the Unity editor.

Every policy flies the same layouts: with the "eval_seed" parameter set, arena i's
k-th episode after env.reset() always gets the same flight height, obstacles,
start, goal, heading and speed. Models from round 5 on fit. Actions are deterministic (no sampling),
so a policy's result is repeatable and differences between policies come from the
policies alone.

Usage (ppo-rl venv, from the repository root), then press Play in Unity, or use
headless.sh eval, which takes the same arguments:
    python Training/ppo_avoidance/evaluate.py MODEL.onnx [MODEL.onnx ...]
        [--seed 1] [--episodes-per-arena 14] [--csv Training/results/eval.csv]

A model is an ML-Agents ONNX export. Pass the same model twice to check repeatability.
"""
import argparse
import csv
import math
import os
from pathlib import Path
import sys
from typing import Callable, Dict, List, Tuple

import numpy as np
import onnxruntime as ort
from mlagents_envs.base_env import ActionTuple
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.stats_side_channel import StatsSideChannel

DECISION_SECONDS = 0.1  # DecisionPeriod 5 at 50 Hz physics.

Policy = Callable[[List[np.ndarray]], ActionTuple]


def onnx_policy(path: str, pilot: bool = False) -> Policy:
    """Deterministic actions from an ML-Agents ONNX export."""
    if pilot:
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ROS1/package/python'))
        from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy
        policy = PilotPolicy(path)

        def act_pilot(observations):
            turn, move = policy(observations)
            return ActionTuple(continuous=turn, discrete=move)

        return act_pilot
    sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    size = sess.get_inputs()[0].shape[-1]  # round 5 models use the first 21 values

    def act(observations: List[np.ndarray]) -> ActionTuple:
        obs = observations[0]
        out = sess.run(["deterministic_continuous_actions"], {"obs_0": obs[:, :size].astype(np.float32)})[0]
        return ActionTuple(continuous=np.clip(out, -1.0, 1.0))

    return act


def run_policy(env: UnityEnvironment, behavior: str, policy: Policy, per_arena: int) -> List[dict]:
    """Fly every arena until each has finished `per_arena` episodes; one record per episode."""
    env.reset()  # Restarts Unity's per-arena layout counters.
    decision_steps, _ = env.get_steps(behavior)
    # Arenas create their agents in order, so agent-id rank is the arena index.
    arena_of = {aid: rank for rank, aid in enumerate(sorted(decision_steps.agent_id))}
    episode_of = {aid: 0 for aid in arena_of}
    decisions = {aid: 0 for aid in arena_of}
    records = []

    while min(episode_of.values()) < per_arena:
        if len(decision_steps) > 0:
            env.set_actions(behavior, policy(decision_steps.obs))
        env.step()
        decision_steps, terminal_steps = env.get_steps(behavior)

        for aid in decision_steps.agent_id:
            decisions[aid] += 1
        for i, aid in enumerate(terminal_steps.agent_id):
            k = episode_of[aid]
            if k < per_arena:
                if terminal_steps.interrupted[i]:
                    outcome = "timeout"
                elif terminal_steps.reward[i] < -1.:  # only a traffic contact costs this much
                    outcome = "contact"
                else:
                    outcome = "goal"
                records.append({
                    "arena": arena_of[aid],
                    "episode": k,
                    "outcome": outcome,
                    "seconds": round(decisions[aid] * DECISION_SECONDS, 1),
                })
            episode_of[aid] = k + 1
            # The agent's next decision step opens a new episode; it was counted above.
            decisions[aid] = 1 if aid in decision_steps.agent_id else 0
    return records


def wilson(successes: int, n: int, z: float = 1.96) -> Tuple[float, float]:
    if n == 0:
        return 0.0, 0.0
    p = successes / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return centre - half, centre + half


def summarize(label: str, records: List[dict]) -> None:
    n = len(records)
    counts = {o: sum(r["outcome"] == o for r in records) for o in ("goal", "timeout", "contact")}
    lo, hi = wilson(counts["goal"], n)
    goal_times = [r["seconds"] for r in records if r["outcome"] == "goal"]
    mean_time = f"{np.mean(goal_times):.1f} s" if goal_times else "-"
    print(f"{label}: {n} episodes | goal {counts['goal'] / n:.1%} (95% CI {lo:.1%}-{hi:.1%}) | "
          f"timeout {counts['timeout'] / n:.1%} | contact {counts['contact'] / n:.1%} | "
          f"mean time to goal {mean_time}")


def compare(label_a: str, a: List[dict], label_b: str, b: List[dict]) -> None:
    key = lambda r: (r["arena"], r["episode"])
    ga = {key(r): r["outcome"] == "goal" for r in a}
    gb = {key(r): r["outcome"] == "goal" for r in b}
    shared = ga.keys() & gb.keys()
    both = sum(ga[k] and gb[k] for k in shared)
    only_a = sum(ga[k] and not gb[k] for k in shared)
    only_b = sum(gb[k] and not ga[k] for k in shared)
    neither = len(shared) - both - only_a - only_b
    identical = all(
        (r["outcome"], r["seconds"]) == (s["outcome"], s["seconds"])
        for r, s in zip(sorted(a, key=key), sorted(b, key=key))
    ) and len(a) == len(b)
    print(f"{label_a} vs {label_b} on the same {len(shared)} layouts: both reach goal {both}, "
          f"only {label_a} {only_a}, only {label_b} {only_b}, neither {neither}"
          f"{' | identical episode by episode' if identical else ''}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("models", nargs="+", help="ML-Agents ONNX files (round 7: PPO_CONTRACT=traffic_v1 and --behavior TrafficAvoidance)")
    parser.add_argument("--seed", type=int, default=1, help="evaluation layout set (non-zero)")
    parser.add_argument("--episodes-per-arena", type=int, default=14)  # 36 arenas: 504 layouts
    parser.add_argument("--pilot", action="store_true", help="Experimental turn + Move/Wait policy")
    parser.add_argument("--behavior", default="DroneAvoidance")
    parser.add_argument("--port", type=int, default=5004)
    parser.add_argument("--time-scale", type=float, default=20.0)
    parser.add_argument("--csv", help="write one row per episode")
    args = parser.parse_args()
    if args.seed == 0:
        parser.error("--seed must be non-zero; 0 means unseeded training layouts")

    if args.pilot and args.behavior == "DroneAvoidance":
        args.behavior = "DronePolicyPilot"
    params = EnvironmentParametersChannel()
    engine = EngineConfigurationChannel()
    params.set_float_parameter("eval_seed", float(args.seed))
    engine.set_configuration_parameters(time_scale=args.time_scale, target_frame_rate=-1)

    print(f"Waiting for Unity on port {args.port}: press Play in the editor.")
    env = UnityEnvironment(file_name=None, base_port=args.port, side_channels=[params, engine, StatsSideChannel()], timeout_wait=300)
    results: Dict[str, List[dict]] = {}
    try:
        env.reset()
        behavior = next(name for name in env.behavior_specs if name.startswith(args.behavior))
        for i, path in enumerate(args.models):
            label = f"[{i}] {os.path.basename(os.path.dirname(path)) or path}"
            results[label] = run_policy(env, behavior, onnx_policy(path, args.pilot), args.episodes_per_arena)
            summarize(label, results[label])
    finally:
        env.close()

    labels = list(results)
    for i in range(len(labels)):
        for j in range(i + 1, len(labels)):
            compare(labels[i], results[labels[i]], labels[j], results[labels[j]])

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=["model", "seed", "arena", "episode", "outcome", "seconds"])
            writer.writeheader()
            for label, recs in results.items():
                for r in recs:
                    writer.writerow({"model": label, "seed": args.seed, **r})
        print(f"Wrote {args.csv}")


if __name__ == "__main__":
    main()
