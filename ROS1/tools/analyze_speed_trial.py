"""Check recorded physical acceptance and speed-profile continuity together."""
import argparse
import json
import math
from pathlib import Path

from verify_warehouse import analyze


def analyze_speed_trial(folder):
    result = analyze(folder / 'physical.jsonl')
    observations = [json.loads(line) for line in
                    (folder / 'observations.jsonl').read_text().splitlines()]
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
