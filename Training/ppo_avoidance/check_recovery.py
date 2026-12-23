"""Compare Unity recovery fixtures and summarize recorded loop-trigger controls."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ROS1/package/python'))
from drone_sorting.mapping.ppo_recovery import RecoveryMemory


def compare(samples, stride):
    history = RecoveryMemory()
    maximum_error = 0.
    triggered = 0
    for row in np.asarray(samples, dtype=np.float64).reshape(-1, stride):
        # Unity angle is atan2(X,Z); ROS policy clockwise angle differs by a
        # constant, which cancels in the integrated heading changes.
        history.record(row[1:3], row[3], row[0], row[4])
        actual = history.features()
        # JSON decimal float round trips near return boundaries can change a
        # discrete visit. The fixtures avoid ambiguous boundary controls.
        np.testing.assert_allclose(actual, row[5:9], rtol=0, atol=3e-4)
        maximum_error = max(maximum_error, float(np.max(np.abs(actual - row[5:9]))))
        if stride == 11:
            assert history.loop_window == bool(row[10]), 'Unity/ROS loop eligibility differs'
        triggered += int(history.loop_window)
    return maximum_error, triggered


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    fixture = json.loads(args.fixtures.read_text())
    # Each mirror starts with an empty history.
    controls = fixture['controls']
    half = len(controls) // 2
    errors = [compare(controls[:half], 9)[0], compare(controls[half:], 9)[0]]
    records = []
    for episode in fixture['episodes']:
        error, triggers = compare(episode['samples'], 11)
        errors.append(error)
        records.append(dict(seed=episode['seed'], episode=episode['episode'], goal=episode['goal'],
                            decisions=episode['decisions'], rejections=episode['rejections'],
                            trigger_decisions=triggers, loop_reward=episode['loop_reward'],
                            total_reward=episode['total_reward'], seconds=episode['seconds']))
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'episodes.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]) if records else [])
        writer.writeheader()
        writer.writerows(records)
    report = dict(assertions=fixture['assertions'], episodes=len(records), maximum_feature_error=max(errors),
                  failures=len([r for r in records if not r['goal']]),
                  failures_triggered=len([r for r in records if not r['goal'] and r['loop_reward'] < 0]),
                  successes=len([r for r in records if r['goal']]),
                  successes_triggered=len([r for r in records if r['goal'] and r['loop_reward'] < 0]),
                  successes_below_stationary_timeout=sum(r['goal'] and r['total_reward'] <= -5. for r in records),
                  trigger_decisions=sum(r['trigger_decisions'] for r in records),
                  eligible_translation_seconds=-sum(r['loop_reward'] for r in records) / .02)
    (args.output / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
