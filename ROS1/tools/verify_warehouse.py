"""Summarize an independent physical warehouse trace; no movement authority."""
import argparse
import json
import math
from pathlib import Path


def analyze(path):
    """Level turns are unrestricted. Vertical transitions require an observed STOP."""
    samples = [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    if not samples:
        raise ValueError('Empty physical trace')
    first = next((i for i, sample in enumerate(samples) if sample['attached']), None)
    if first is None:
        raise ValueError('No physical attachment observed')
    active = samples[first:]
    positions = [tuple(sample['position'][a] for a in 'xyz') for sample in active]
    initial = json.loads(active[0]['trajectory'])
    previous = positions[0]
    direction = None
    stationary_since = None
    distance = 0.
    multi_axis = mixed = unconfirmed = 0
    for sample, position in zip(active, positions):
        status = json.loads(sample['trajectory'])
        if any(status.get(key) != initial.get(key) for key in ('session', 'reset_sequence')):
            raise ValueError('Physical trace spans multiple runs')
        delta = tuple(b - a for a, b in zip(previous, position))
        distance += math.dist(previous, position)
        horizontal = math.hypot(*delta[:2]) > 1e-5
        vertical = abs(delta[2]) > 1e-5
        multi_axis += sum(abs(d) > 1e-5 for d in delta) > 1
        mixed += horizontal and vertical
        if horizontal or vertical:
            leg = 'level' if horizontal else 'up' if delta[2] > 0 else 'down'
            if direction is not None and direction != leg:
                unconfirmed += 1
            direction = leg
        confirmed = (status['stopped'] and status['queued_segments'] == 0
                     and status.get('actual_speed', 0.) == 0.
                     and status.get('stop_reason') == 'requested_stop')
        if confirmed:
            direction = None
        if not confirmed or position != previous or stationary_since is None:
            stationary_since = sample['stamp'] if confirmed else None
        previous = position

    dwell = active[-1]['stamp'] - stationary_since if stationary_since is not None else 0.
    # The pose samples measure chords. Unity accumulates each swept leg even
    # when a single rendered frame covers multiple turns.
    applied = None
    if 'applied_distance' in initial and 'applied_distance' in status:
        applied = status['applied_distance'] - initial['applied_distance']
    result = dict(
        samples=len(samples), duration_s=active[-1]['stamp'] - active[0]['stamp'],
        start=positions[0], end=positions[-1], distance_m=distance, applied_distance_m=applied,
        contact_samples=sum(s['contact'] for s in active),
        detached_samples=sum(not s['attached'] for s in active),
        multi_axis_samples=multi_axis, climbing_diagonal_samples=mixed,
        unconfirmed_transitions=unconfirmed, stopped_dwell_s=dwell,
        goal_error_m=math.dist(positions[-1], (34., 119.5, 2.8)),
        stopped=status['stopped'], queued_segments=status['queued_segments'],
    )
    # The recorder waits two seconds from physical stop, including the STOP round trip.
    result['accepted'] = (
        result['contact_samples'] == 0 and result['detached_samples'] == 0
        and mixed == 0 and unconfirmed == 0 and dwell >= 1.9
        and result['goal_error_m'] < .05
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    args = parser.parse_args()
    result = analyze(args.trace)
    print(json.dumps(result, indent=2))
    return 0 if result['accepted'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
