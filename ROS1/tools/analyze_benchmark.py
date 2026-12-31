"""Summarize a single frozen benchmark without rerunning or merging trials."""
import argparse
from collections import Counter
import csv
import fcntl
import hashlib
import json
import math
from pathlib import Path
import statistics

from history_format import validate_detail, validate_summary

MOTION = ('elapsed_s', 'distance_m', 'average_speed_m_s', 'peak_executor_speed_m_s',
          'goal_error_m', 'startup_s', 'verification_dwell_s', 'heading_change_deg',
          'significant_turns', 'stops', 'stationary_s', 'planning_blocked_s')
PLANNING = ('calls', 'total_seconds', 'average_seconds', 'maximum_seconds',
            'smoothing_seconds', 'ppo_startup_seconds', 'sweep_seconds')
WAITS = ('execution', 'sensing', 'authorization', 'stop_confirmation', 'unknown')
METRICS = (*MOTION, 'efficiency', 'clearance_m', *('planning_' + k for k in PLANNING),
           *('wait_' + k + '_s' for k in WAITS))


def measurements(record):
    motion = record['motion']
    metrics = {key: motion[key] for key in MOTION}
    metrics.update(efficiency=record['efficiency'], clearance_m=record['clearance_m'])
    for key in PLANNING:
        metrics['planning_' + key] = record['planning'][key]
    for reason in WAITS:
        metrics['wait_' + reason + '_s'] = motion['waits_s'].get(reason, 0.)
    return metrics


def read(path):
    return json.loads(path.read_text())


def check_conditions(plan, slot, config, record):
    conditions = plan['conditions']
    hashes = conditions['sha256']
    scene = next(value for key, value in hashes.items() if key.endswith('/TwoWarehouseDelivery.unity'))
    model_hash = (conditions['transformer_sha256'] if slot['algorithm'] == 'transformer'
                  else hashes['ROS1/package/models/ppo_traffic.onnx'])
    expected = dict(run_id=slot['run_id'], experiment_id=plan['experiment_id'],
                    algorithm=slot['algorithm'], speed=slot['speed'], motion_profile=slot.get('motion_profile', 'constant'),
                    scene_sha256=scene, model_sha256=model_hash,
                    scenario='TwoWarehouseDelivery', load='fixture-attached', ros='noetic',
                    unity='6000.6.0f1', head=conditions['revision'], os=conditions['os'])
    for key, value in expected.items():
        if config[key] != value:
            raise ValueError('mismatched ' + key)
    if not config['hardware'].endswith(conditions['cpu'].split(':', 1)[-1].strip()):
        raise ValueError('hardware changed')
    if hashlib.sha256(config['tuning'].encode()).hexdigest() != hashes['ROS1/package/config/navigation.yaml']:
        raise ValueError('changed settings')
    if (record['run_id'] != slot['run_id'] or record['algorithm'] != slot['algorithm']
            or record['requested_speed_m_s'] != slot['speed'] or record['schema_version'] != 1):
        raise ValueError('record mismatch')
    if record['outcome'] == 'accepted':
        if (math.dist(record['goal'], conditions.get('goal', [34, 119.5, 2.8])) > .001
                or math.dist(record['motion']['start'], [34, 50, 3]) > .001):
            raise ValueError('changed start or goal')


def attempt(folder, plan, slot):
    trial = folder / slot['name']
    row = dict(slot, status='incomplete', reason=None, outcome=None, metrics={})
    if not trial.exists():
        return dict(row, status='pending')
    try:
        if (trial / 'conditions-changed').exists():
            return dict(row, reason='changed_conditions')
        if not (trial / 'results.json').exists():
            return dict(row, reason='interrupted_or_missing_results')
        result = read(trial / 'results.json')
        if result.get('other_editors'):
            return dict(row, reason='concurrent_unity_editor')
        if result.get('timeout'):
            return dict(row, status='timeout', reason='editor_timeout')
        if result.get('error'):
            return dict(row, status='failed', reason=result['error'])
        if result['unity_exit'] != 0 and not (trial / 'result.txt').exists():
            return dict(row, status='failed', reason=f"editor_exit_{result['unity_exit']}")
        record = read(trial / 'run-record.json')
        config = read(trial / 'configuration.json')
        row.update(hardware=config['hardware'], session=record['session'], outcome=record['outcome'],
                   contact=record['contact'], detached=record['detached'])
        validate_summary(record)
        validate_detail(record)
        check_conditions(plan, slot, config, record)
        if record['outcome'] != 'accepted':
            return dict(row, status=record['outcome'], reason=record['failure_reason'])
        row['metrics'] = measurements(record)
        speed = read(trial / 'speed-summary.json')
        incomplete = 'incomplete_rejection_history' in speed['profile_violations']
        if config.get('rejection_report') and (incomplete or 'rejection_count' not in speed):
            return dict(row, reason='incomplete_rejection_history')
        if not result['physical_accepted'] or not speed['accepted'] or not result['accepted']:
            reasons = speed['profile_violations'] + speed['executor_rejections']
            if speed['starvation_count']:
                reasons.append('starvation')
            return dict(row, status='failed', reason=', '.join(reasons) or 'verification_failed')
        if read(trial / 'exit.json') != 0 or result['unity_exit'] != 0:
            return dict(row, reason='runner_exit')
        return dict(row, status='success')
    except FileNotFoundError as error:
        return dict(row, reason='missing ' + Path(error.filename).name)
    except (ValueError, KeyError, AttributeError, TypeError, OSError) as error:
        return dict(row, reason='invalid evidence: ' + str(error))


def describe(values):
    if not values:
        return dict(n=0, mean=None, median=None, minimum=None, maximum=None, stdev=None)
    return dict(n=len(values), mean=statistics.mean(values), median=statistics.median(values),
                minimum=min(values), maximum=max(values),
                stdev=statistics.stdev(values) if len(values) > 1 else None)


def aggregate(rows):
    groups = []
    passed = {}
    def key_for(row):
        return row['algorithm'], row['speed'], row.get('motion_profile', 'constant')

    for algorithm, speed, profile in sorted({key_for(r) for r in rows}):
        group = [r for r in rows if key_for(r) == (algorithm, speed, profile)]
        attempted = [r for r in group if r['status'] != 'pending']
        successes = [r for r in attempted if r['status'] == 'success']
        metrics = {}
        for key in METRICS:
            values = [r['metrics'].get(key) for r in successes]
            metrics[key] = describe([v for v in values if v is not None])
        groups.append(dict(algorithm=algorithm, motion_profile=profile, speed=speed, planned=len(group),
                           attempts=len(attempted), successes=len(successes),
                           outcomes=dict(Counter(r['status'] for r in attempted)),
                           reasons=dict(Counter(r['reason'] for r in attempted if r['reason'])),
                           metrics=metrics))
        passed.setdefault(algorithm, set())
        if all(r['status'] == 'success' for r in rows
               if (r['algorithm'], r['speed']) == (algorithm, speed)):
            passed[algorithm].add(speed)
    return dict(groups=groups, highest_common_m_s=max(set.intersection(*passed.values()), default=None),
                highest_by_algorithm_m_s={a: max(s, default=None) for a, s in passed.items()})


def report(folder):
    plan = read(folder / 'manifest.json')
    if plan['version'] != 1 or not plan['slots']:
        raise ValueError('Unsupported or empty benchmark')
    rows = [attempt(folder, plan, slot) for slot in plan['slots']]
    for key in ('run_id', 'session'):
        counts = Counter(row.get(key) for row in rows)
        for row in rows:
            if row.get(key) and counts[row[key]] > 1:
                row.update(status='incomplete', reason='duplicate_' + key, metrics={})
    return dict(version=1, experiment_id=plan['experiment_id'], source=plan['source'],
                conditions=plan['conditions'], attempts=rows, **aggregate(rows))


def write_report(folder, data):
    (folder / 'report.json').write_text(json.dumps(data, indent=2, allow_nan=False))
    identity = dict(experiment_id=data['experiment_id'], source=data['source'],
                    host=data['conditions']['host'])
    with (folder / 'attempts.csv').open('w', newline='') as stream:
        keys = ('name', 'run_id', 'algorithm', 'motion_profile', 'speed', 'repetition', 'hardware', 'session',
                'status', 'reason', 'outcome', 'contact', 'detached')
        writer = csv.DictWriter(stream, fieldnames=[*identity, *keys, *METRICS])
        writer.writeheader()
        for row in data['attempts']:
            writer.writerow({**identity, **{k: row.get(k) for k in keys}, **row['metrics']})
    with (folder / 'summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow([*identity, 'algorithm', 'motion_profile', 'speed', 'planned', 'attempts', 'successes',
                         'reasons', 'metric', *describe([])])
        for group in data['groups']:
            for key, stats in group['metrics'].items():
                writer.writerow([*identity.values(), group['algorithm'], group['motion_profile'], group['speed'], group['planned'],
                                 group['attempts'], group['successes'], json.dumps(group['reasons']),
                                 key, *stats.values()])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    with (args.folder / '.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('Stop or finish the matrix before reporting.')
        data = report(args.folder)
        write_report(args.folder, data)
    for group in data['groups']:
        print(group['algorithm'], group['motion_profile'], group['speed'], f"{group['successes']}/{group['attempts']}",
              'of', group['planned'], group['reasons'])
    print('Highest common target (m/s)', data['highest_common_m_s'])
