"""Check recorded physical acceptance and speed-profile continuity together."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from verify_warehouse import analyze


def rejection_history(folder, trace):
    """Cross-check per-event evidence against Unity's cumulative counters."""
    with (folder / 'rejections.jsonl').open() as stream:
        events = [json.loads(line) for line in stream]
    count = 0
    identity = trace[0]['session'], trace[0]['reset_sequence']
    for event in events:
        if (event['session'], event['reset_sequence']) != identity:
            raise ValueError('rejection from a different session')
        if not isinstance(event['reason'], str) or not event['reason']:
            raise ValueError('missing rejection reason')
        if type(event['sequence']) is not int or event['sequence'] < 0:
            raise ValueError('invalid command identity')
        if any(type(event[field]) is not int for field in ('issued_ms', 'received_ms', 'rejected_ms',
                                                               'expires_ms', 'queued_segments')):
            raise ValueError('missing rejection timing')
        if (event['rejected_ms'] < event['received_ms'] or not math.isfinite(event['queued_seconds'])
                or event['queued_seconds'] < 0 or event['queued_segments'] < 0):
            raise ValueError('invalid rejection timing')
    for sample in trace:
        current = sample['rejection_count']
        if type(current) is not int or not count <= current <= len(events):
            raise ValueError('missing or decreasing rejection count')
        if (sample['session'], sample['reset_sequence']) != identity:
            raise ValueError('trial reset or session change')
        first = sample['first_rejected_sequence'], sample['first_rejection_reason']
        expected = (events[0]['sequence'], events[0]['reason']) if current else (0, '')
        if first != expected:
            raise ValueError('inconsistent first rejection')
        count = current
    if count != len(events):
        raise ValueError('unexpected rejection records')
    return events


def analyze_shared(folder, result, observations, requested, profile, require_report=False):
    """Compare commands with independently recorded movement in Unity seconds."""
    commands = [row['data'] for row in observations if row['kind'] == 'command']
    navigation = [row['data'] for row in observations if row['kind'] == 'navigation']
    trace = [json.loads(json.loads(line)['trajectory'])
             for line in (folder / 'physical.jsonl').read_text().splitlines()]
    violations = set()
    dynamic = profile == 'dynamic'
    profiles = {s.get('motion_profile') for s in navigation if 'motion_profile' in s}
    observed = next(iter(profiles)) if len(profiles) == 1 else None
    if (profiles or dynamic) and observed != profile:
        violations.add('navigation_profile_mismatch')
    heading = None
    turns = moves = 0
    sequence = None
    for packet in commands:
        if packet.get('stop'):
            heading = None
            sequence = packet['sequence']
            continue
        if sequence is None or packet['sequence'] != sequence + 1:
            violations.add('missing_or_reordered_command')
        sequence = packet['sequence']
        moves += 1
        valid_speed = 0 < packet['speed'] <= requested if dynamic else packet['speed'] == requested
        if packet.get('profile') or packet.get('dynamic', False) != dynamic or not valid_speed:
            violations.add('wrong_speed_or_profile')
        dx, dy, dz = (packet['end'][axis] - packet['start'][axis] for axis in 'xyz')
        if packet.get('emergency'):
            heading = None
        elif dz == 0:
            angle = math.atan2(dy, dx)
            if heading is not None and math.cos(angle - heading) < math.cos(math.radians(1)):
                turns += 1
            heading = angle
        elif dx or dy or heading is not None:
            violations.add('mixed_or_unconfirmed_climb')

    speeds = []
    moving_seconds = 0.
    for a, b in zip(trace, trace[1:]):
        dt = b['simulation_time'] - a['simulation_time']
        distance = b['applied_distance'] - a['applied_distance']
        if dt < 0 or distance < 0 or (dt == 0 and distance > 0):
            violations.add('invalid_execution_counters')
        elif distance > 0:
            moving_seconds += dt
            speeds.append(distance / dt)
    peak = max(speeds, default=0.)
    reported = max(sample['actual_speed'] for sample in trace)
    if dynamic:
        measured = 0 < reported <= requested + .001 and 0 < peak <= requested + .02
    else:
        measured = (math.isclose(reported, requested, abs_tol=.001)
                    and math.isclose(peak, requested, abs_tol=.02))
    if not 0 < requested <= 2 or not measured:
        violations.add('measured_speed_mismatch')
    expected = {'', 'initial', 'requested_stop', 'chain_complete', 'command_starvation'}
    rejected = {sample['stop_reason'] for sample in trace} - expected
    if require_report or any('rejection_count' in sample for sample in trace):
        gaps_ms = [b['stamp_ms'] - a['stamp_ms'] for a, b in zip(trace, trace[1:])
                   if 'stamp_ms' in a and 'stamp_ms' in b]
        if gaps_ms:
            result.update(max_feedback_gap_ms=max(gaps_ms), gaps_over_80ms=sum(g > 80 for g in gaps_ms))
        try:
            events = rejection_history(folder, trace)
        except (OSError, ValueError, KeyError, TypeError, IndexError):
            violations.add('incomplete_rejection_history')
        else:
            rejected.update(event['reason'] for event in events)
            result.update(rejection_count=len(events), first_rejection=events[0] if events else None)
    starvation = max(sample['starvation_count'] for sample in trace)
    # Queue backpressure can occur during full-speed flight. Count status
    # samples separately from actual executor stops and synchronous plan time.
    active = [s for s in navigation if s['position'] is not None and s['state'] == 'NAVIGATING']
    reasons = Counter(s['reason'] for s in active if s['reason'] != 'MOVING')
    if not active or any(s['speed_ceiling'] != requested for s in active):
        violations.add('missing_or_inconsistent_speed_setting')
    recorder = folder / 'result.txt'
    arrived = recorder.is_file() and recorder.read_text().strip() == 'ARRIVED'
    result.update(
        observed_profile=observed,
        emergency_commands=sum(bool(c.get('emergency')) for c in commands),
        requested_speed_m_s=requested, peak_reported_speed_m_s=reported,
        peak_sampled_simulation_speed_m_s=peak,
        moving_speed_m_s=result['applied_distance_m'] / moving_seconds if moving_seconds else None,
        movement_commands=moves, turns_over_one_degree=turns,
        status_samples=dict(reasons), planning=active[-1]['planning_metrics'] if active else None,
        starvation_count=starvation, executor_rejections=sorted(rejected),
        profile_violations=sorted(violations), recorder_arrived=arrived,
    )
    result['accepted'] = bool(result['accepted'] and arrived and moves and speeds
                              and not violations and not rejected and not starvation)
    return result


def analyze_speed_trial(folder):
    result = analyze(folder / 'physical.jsonl')
    observations = [json.loads(line) for line in
                    (folder / 'observations.jsonl').read_text().splitlines()]
    config = folder / 'configuration.json'
    if config.exists():
        settings = json.loads(config.read_text())
        # Earlier constant-chain trials stored the profile only in navigation status.
        profile = next((row['data'].get('motion_profile') for row in observations
                        if row['kind'] == 'navigation'), None)
        profile = settings.get('motion_profile', profile)
        if profile in ('constant', 'dynamic'):
            return analyze_shared(folder, result, observations, settings['speed'], profile,
                                  require_report=settings.get('rejection_report', False))
    statuses = [row['data'] for row in observations if row['kind'] == 'trajectory']
    commands = [row['data'] for row in observations if row['kind'] == 'command']
    profiles = [packet for packet in commands if packet.get('profile') == 'linear_speed_v1']
    violations = []
    previous_speed = 0.
    previous_sequence = None
    previous_direction = None
    for packet in commands:
        if packet.get('stop'):
            previous_speed = 0.
            previous_sequence = packet['sequence']
            previous_direction = None
            continue
        if packet.get('profile') != 'linear_speed_v1':
            violations.append('missing_profile')
            continue
        if previous_sequence is not None and packet['sequence'] != previous_sequence + 1:
            violations.append('missing_or_reordered_command')
        delta = [packet['end'][axis] - packet['start'][axis] for axis in 'xyz']
        direction = tuple((axis, value > 0) for axis, value in enumerate(delta) if value)
        if len(direction) != 1 or previous_direction not in (None, direction):
            violations.append('invalid_axis_or_turn_without_stop')
        previous_direction = direction
        previous_sequence = packet['sequence']
        start, end = packet['start_speed'], packet['end_speed']
        slope = (end - start) / packet['duration']
        if (not math.isclose(start, previous_speed, abs_tol=1e-5)
                or not -1.50001 <= slope <= 1.00001
                or not 0 <= min(start, end) <= max(start, end) <= 2.00001):
            violations.append('speed_continuity_or_limit')
        previous_speed = end
    speeds = [status['actual_speed'] for status in statuses]
    starvation = max((status['starvation_count'] for status in statuses), default=0)
    rejected = sorted({status['stop_reason'] for status in statuses
                       if status['stop_reason'].startswith(('invalid_', 'queue_', 'segment_expired'))})
    physical = [json.loads(line) for line in (folder / 'physical.jsonl').read_text().splitlines()]
    intervals = [(a, b, b['stamp'] - a['stamp']) for a, b in zip(physical, physical[1:])]
    sampled_speeds = [math.dist(tuple(a['position'][axis] for axis in 'xyz'),
                               tuple(b['position'][axis] for axis in 'xyz')) / dt
                      for a, b, dt in intervals if dt > 0]
    simulation_speeds = []
    for a, b, _wall_dt in intervals:
        simulation_dt = (json.loads(b['trajectory'])['simulation_time']
                         - json.loads(a['trajectory'])['simulation_time'])
        if simulation_dt > 0:
            distance = math.dist(tuple(a['position'][axis] for axis in 'xyz'),
                                 tuple(b['position'][axis] for axis in 'xyz'))
            simulation_speeds.append(distance / simulation_dt)
    result.update(
        peak_sampled_simulation_speed_m_s=max(simulation_speeds, default=0.),
        peak_sampled_physical_speed_m_s=max(sampled_speeds, default=0.),
        maximum_physical_sample_gap_s=max((dt for _a, _b, dt in intervals), default=0.),
        profile_commands=len(profiles), actual_speed_samples=len(speeds),
        peak_reported_speed_m_s=max(speeds, default=0.),
        starvation_count=starvation, executor_rejections=rejected,
        profile_violations=violations,
        recorder_arrived=(folder / 'result.txt').is_file() and
        (folder / 'result.txt').read_text().strip() == 'ARRIVED',
    )
    result['smoothness_accepted'] = bool(
        profiles and speeds and not violations and not rejected and starvation == 0
        and max(speeds) <= 2.02
        and max(simulation_speeds, default=0.) <= 2.02)
    result['accepted'] = bool(result['accepted'] and result['recorder_arrived']
                              and result['smoothness_accepted'])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    result = analyze_speed_trial(args.folder)
    print(json.dumps(result, indent=2))
    return 0 if result['accepted'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
