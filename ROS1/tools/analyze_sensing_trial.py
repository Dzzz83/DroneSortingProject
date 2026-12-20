"""Reduce version 2 sensing costs and observer timing from one closed speed trial.

Observer receipt gaps include transport and callback scheduling; they do not
measure the controller's feedback receipt time. Planning calls are worker compute
costs, not queue delay. Acquisition age includes generation and serialization.
"""
import argparse
import json
import math
from pathlib import Path

from analyze_planning_trial import summarize_planning


def distribution(values):
    ordered = sorted(values)
    if not ordered or any(not math.isfinite(value) or value < 0 for value in ordered):
        raise ValueError('Missing or invalid timing samples')

    def percentile(fraction):
        position = (len(ordered) - 1) * fraction
        lower = math.floor(position)
        upper = math.ceil(position)
        return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)

    return dict(samples=len(ordered), p50=percentile(.5), p95=percentile(.95),
                p99=percentile(.99), maximum=ordered[-1])


def summarize_sensing(folder):
    rows = [json.loads(line) for line in (folder / 'observations.jsonl').read_text().splitlines()]
    occupancy = [row for row in rows if row['kind'] == 'occupancy']
    feedback = [row for row in rows if row['kind'] == 'trajectory']
    if not occupancy or len(feedback) < 2:
        raise ValueError('Missing occupancy or feedback')
    shapes = {tuple(row['data']['shape']) for row in occupancy}
    if len(shapes) != 1 or any(row['data']['version'] != 2 for row in occupancy):
        raise ValueError('Mixed sensing configuration')
    calls = []
    for line in (folder / 'ros.log').read_text().splitlines():
        if 'Planning call: ' in line:
            calls.append(json.loads(line.split('Planning call: ', 1)[1])['seconds'] * 1000)
    planning = summarize_planning(folder)
    return dict(shape=list(shapes.pop()),
                capture_ms=distribution([row['data']['capture_ms'] for row in occupancy]),
                acquisition_to_observer_ms=distribution([
                    (row['received'] - row['data']['stamp']) * 1000 for row in occupancy]),
                snapshot_receipt_gap_ms=distribution([
                    (b['received'] - a['received']) * 1000 for a, b in zip(occupancy, occupancy[1:])]),
                payload_bytes=distribution([row['data']['payload_bytes'] for row in occupancy]),
                feedback_receipt_gap_ms=distribution([
                    (b['received'] - a['received']) * 1000 for a, b in zip(feedback, feedback[1:])]),
                feedback_source_gap_ms=distribution([
                    b['data']['stamp_ms'] - a['data']['stamp_ms'] for a, b in zip(feedback, feedback[1:])]),
                worker_compute_ms=distribution(calls), planning=planning,
                physical_and_speed=json.loads((folder / 'speed-summary.json').read_text()),
                observer_issues=json.loads((folder / 'observer-issues.json').read_text()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize_sensing(args.folder), indent=2))


if __name__ == '__main__':
    main()
