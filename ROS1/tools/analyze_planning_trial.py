"""Summarize each logged planning call once and check the final controller totals."""
import argparse
import json
import math
from pathlib import Path


def summarize_planning(folder):
    calls = []
    for line in (folder / 'ros.log').read_text().splitlines():
        marker = 'Planning call: '
        if marker in line:
            calls.append(json.loads(line.split(marker, 1)[1]))
    if not calls:
        raise ValueError('No planning calls recorded')
    if [call['call'] for call in calls] != list(range(1, len(calls) + 1)):
        raise ValueError('Missing, duplicate or out-of-order planning calls')
    algorithm = calls[0]['algorithm']
    if any(call['algorithm'] != algorithm for call in calls):
        raise ValueError('Mixed algorithms in planning log')
    durations = [call['seconds'] for call in calls]
    if any(not math.isfinite(value) or value < 0 for value in durations):
        raise ValueError('Invalid planning duration')
    outcomes = {state: sum(call['state'] == state for call in calls)
                for state in ('READY', 'HOLD', 'FAILED')}
    if sum(outcomes.values()) != len(calls):
        raise ValueError('Unknown planning result')
    statuses = []
    for line in (folder / 'observations.jsonl').read_text().splitlines():
        row = json.loads(line)
        if row['kind'] == 'navigation':
            statuses.append(row['data'])
    if not statuses:
        raise ValueError('No navigation status recorded')
    final = statuses[-1]
    totals = final['planning_metrics']
    total = sum(durations)
    average = total / len(calls)
    maximum = max(durations)
    if (final['algorithm'] != algorithm or totals['calls'] != len(calls)
            or totals['results'] != outcomes
            or not math.isclose(totals['total_seconds'], total, abs_tol=1e-9)
            or not math.isclose(totals['average_seconds'], average, abs_tol=1e-9)
            or not math.isclose(totals['maximum_seconds'], maximum, abs_tol=1e-9)):
        raise ValueError('Planning log does not match final controller totals')
    return dict(algorithm=algorithm, calls=len(calls), total_seconds=total,
                average_seconds=average, maximum_seconds=maximum, results=outcomes,
                final_navigation_state=final['state'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize_planning(args.folder), indent=2))


if __name__ == '__main__':
    main()
