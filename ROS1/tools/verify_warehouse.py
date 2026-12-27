"""Summarize an independent physical warehouse trace; no movement authority."""
import argparse
import json
import math
from pathlib import Path


def recorded_destination(path, initial, emergency_sequences=None):
    """Use the same-run ROS goal; retain the original goal for legacy traces."""
    observations = Path(path).with_name('observations.jsonl')
    goals = set()
    has_recorded_goal = False
    if observations.exists():
        with observations.open() as stream:
            for line in stream:
                row = json.loads(line)
                if emergency_sequences is not None and row.get('kind') == 'command':
                    packet = row['data']
                    if (packet.get('emergency') is True and not packet.get('stop')
                            and initial.get('session') and packet.get('session') == initial['session']
                            and packet.get('reset_sequence') == initial['reset_sequence']):
                        emergency_sequences.add(packet['sequence'])
                if row.get('kind') != 'navigation' or 'goal' not in row['data']:
                    continue
                has_recorded_goal = True
                data = row['data']
                run = data.get('run', {})
                if initial.get('session') is not None and (
                    run.get('unity_session_id') != initial['session']
                    or run.get('reset_sequence') != initial.get('reset_sequence')
                ):
                    continue
                goal = data['goal']
                if (not isinstance(goal, (list, tuple)) or len(goal) != 3
                        or any(type(v) not in (int, float) or not math.isfinite(v) for v in goal)):
                    raise ValueError('Invalid recorded destination')
                goals.add(tuple(goal))
    if len(goals) > 1 or (has_recorded_goal and not goals):
        raise ValueError('Recorded destination changed or belongs to another run')
    return next(iter(goals)) if goals else (34., 119.5, 2.8)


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
    emergency_sequences = set()
    goal = recorded_destination(path, initial, emergency_sequences)
    previous_status = initial
    previous = positions[0]
    direction = None
    stationary_since = None
    distance = 0.
    multi_axis = mixed = emergency_mixed = unconfirmed = 0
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
            # Unity may acknowledge STOP on the frame containing the final displacement.
            escape = (status.get('sequence') in emergency_sequences or
                      (status['stopped'] and not previous_status['stopped']
                       and previous_status.get('sequence') in emergency_sequences))
            if escape:
                leg = 'escape'
                emergency_mixed += horizontal and vertical
            else:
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
        previous_status = status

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
        emergency_diagonal_samples=emergency_mixed, unconfirmed_transitions=unconfirmed, stopped_dwell_s=dwell,
        goal_error_m=math.dist(positions[-1], goal),
        stopped=status['stopped'], queued_segments=status['queued_segments'],
    )
    # The recorder waits two seconds from physical stop, including the STOP round trip.
    result['accepted'] = (
        result['contact_samples'] == 0 and result['detached_samples'] == 0
        and mixed == emergency_mixed and unconfirmed == 0 and dwell >= 1.9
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
