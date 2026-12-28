"""Print reward and outcome rates over a training run from its TensorBoard events.

Usage: python Training/ppo_avoidance/summarize_run.py Training/results/avoid_ppo_01
"""
import sys
from pathlib import Path

from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

TAGS = {
    "Environment/Cumulative Reward": "reward",
    "Avoidance/GoalRate": "goal",
    "Avoidance/CollisionRate": "collision",  # rounds 1-4
    "Avoidance/CleanGoalRate": "clean",  # round 5 on: goal without touching the safety box
    "Avoidance/BlockedSeconds": "held_s",
    "Avoidance/TimeoutRate": "timeout",
    "Avoidance/ContactRate": "contact",
}


def main(run_dir: str) -> None:
    rows: dict[int, dict[str, float]] = {}
    for events in sorted(Path(run_dir).rglob("events.out.tfevents.*")):
        acc = EventAccumulator(str(events), size_guidance={"scalars": 0})
        acc.Reload()
        for tag, short in TAGS.items():
            if tag in acc.Tags()["scalars"]:
                for e in acc.Scalars(tag):
                    rows.setdefault(e.step, {})[short] = e.value
    print(f"{'step':>9} " + " ".join(f"{s:>9}" for s in TAGS.values()))
    steps = sorted(rows)
    stride = max(1, len(steps) // 12)
    for step in steps[::stride] + ([steps[-1]] if steps and steps[-1] not in steps[::stride] else []):
        r = rows[step]
        print(f"{step:>9} " + " ".join(f"{r.get(s, float('nan')):>9.3f}" for s in TAGS.values()))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "Training/results/avoid_ppo_01")
