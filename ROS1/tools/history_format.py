"""Validate the versioned exchange boundary before opening a database transaction."""
from datetime import datetime
import json
import re
from uuid import UUID


def require(condition, field):
    if not condition:
        raise ValueError(f'Invalid history field: {field}')


def fields(value, names):
    require(isinstance(value, dict) and set(value) == set(names.split()), names)


def number(value):
    return type(value) in (int, float)


def vector(value):
    return isinstance(value, list) and len(value) == 3 and all(map(number, value))


def unique_object(pairs):
    result = dict(pairs)
    require(len(result) == len(pairs), 'duplicate key')
    return result


def read_document(path):
    doc = json.loads(path.read_text(), object_pairs_hook=unique_object)
    json.dumps(doc, allow_nan=False)
    fields(doc, 'exchange_version configuration record')
    config, record = doc['configuration'], doc['record']
    fields(config, 'run_id experiment_id developer started_at scenario load ros os hardware unity '
                   'model_sha256 scene_sha256 dirty observer_report head tuning algorithm speed motion_profile')
    fields(record, 'schema_version run_id session reset_sequence algorithm requested_speed_m_s goal '
                   'units clocks coverage outcome failure_reason counts contact detached motion efficiency '
                   'planning clearance_m clearance_status samples events')
    for version in (doc['exchange_version'], record['schema_version']):
        require(type(version) is int and version == 1, 'version')
    validate_configuration(config, record)
    validate_summary(record)
    validate_detail(record)
    return doc


def validate_configuration(config, record):
    for key, value in config.items():
        if key in ('dirty', 'observer_report'):
            require(type(value) is bool, key)
        elif key == 'speed':
            require(number(value) and 0 < value <= 2, key)
        else:
            require(isinstance(value, str) and value.strip(), key)
    for key in ('run_id', 'experiment_id'):
        require(str(UUID(config[key])) == config[key], key)
    require(datetime.fromisoformat(config['started_at']).tzinfo, 'started_at')
    for key in ('scene_sha256', 'model_sha256'):
        require(re.fullmatch('[0-9a-f]{64}', config[key]), key)
    require(config['algorithm'] in ('astar', 'dstar_lite', 'heuristic', 'ppo', 'transformer'), 'algorithm')
    require(config['run_id'] == record['run_id'] and config['algorithm'] == record['algorithm']
            and number(record['requested_speed_m_s']) and config['speed'] == record['requested_speed_m_s'],
            'configuration mismatch')


def validate_summary(record):
    require(record['goal'] is None or vector(record['goal']), 'goal')
    fields(record['units'], 'position time angle')
    fields(record['clocks'], 'motion planning alignment')
    for key in ('units', 'clocks'):
        require(all(isinstance(v, str) for v in record[key].values()), key)
    for key in ('contact', 'detached'):
        require(record[key] is None or type(record[key]) is bool, key)
    for key in ('failure_reason', 'session', 'clearance_status'):
        require(record[key] is None or isinstance(record[key], str), key)
    for key in ('efficiency', 'clearance_m'):
        require(record[key] is None or number(record[key]), key)
    require(record['reset_sequence'] is None or type(record['reset_sequence']) is int, 'reset_sequence')
    outcomes = ('accepted', 'failed', 'incomplete', 'timeout')
    outcome = record['outcome']
    require(outcome in outcomes and record['counts'] == dict(
        attempts=1, **{k: int(k == outcome) for k in outcomes}), 'outcome')
    coverage = record['coverage']
    fields(coverage, 'partial issues trajectory_samples course_samples grid_calls_observed gap_threshold_s')
    require(isinstance(coverage['issues'], list) and all(isinstance(s, str) for s in coverage['issues'])
            and coverage['partial'] is bool(coverage['issues']), 'coverage')
    for key in ('trajectory_samples', 'course_samples', 'grid_calls_observed'):
        require(type(coverage[key]) is int and coverage[key] >= 0, key)
    require(number(coverage['gap_threshold_s']), 'gap_threshold_s')
    motion = record['motion']
    require(isinstance(motion, dict), 'motion')
    if motion:
        fields(motion, 'start start_s end_s elapsed_s startup_s verification_dwell_s distance_m goal_error_m '
                       'average_speed_m_s peak_executor_speed_m_s heading_change_deg significant_turns stops '
                       'stationary_s waits_s planning_blocked_s')
        require(vector(motion['start']), 'start')
        require(isinstance(motion['waits_s'], dict) and all(map(number, motion['waits_s'].values())), 'waits')
        for key, value in motion.items():
            if key not in ('start', 'waits_s'):
                require(number(value) or value is None, key)
    planning = record['planning']
    if planning is not None:
        fields(planning, 'calls total_seconds smoothing_seconds ppo_startup_seconds sweep_seconds '
                         'average_seconds maximum_seconds results')
        fields(planning['results'], 'READY FAILED HOLD')
        require(all(type(v) is int and v >= 0 for v in planning['results'].values()), 'results')
        require(all(number(v) for k, v in planning.items() if k != 'results'), 'planning')

    if outcome == 'accepted':
        require(record['session'] and record['goal'] and motion and planning and record['samples']
                and not coverage['partial'] and record['contact'] is False and record['detached'] is False
                and record['failure_reason'] is None, 'accepted')


def validate_detail(record):
    require(isinstance(record['samples'], list), 'samples')
    for sample in record['samples']:
        fields(sample, 't_s speed_m_s distance_m goal_error_m planning_calls planning_total_s')
        for key, value in sample.items():
            require(number(value) or (key.startswith('planning_') and value is None), key)
    events = record['events']
    require(isinstance(events, list) and events and events[-1] == dict(
        kind='terminal', outcome=record['outcome'], reason=record['failure_reason']), 'terminal')
    shapes = dict(gap='kind start_s end_s', starvation='kind t_s count', wait='kind reason start_s end_s',
                  movement_started='kind t_s', confirmed_stop='kind t_s')
    for event in events[:-1]:
        require(isinstance(event, dict) and isinstance(event.get('kind'), str)
                and event['kind'] in shapes, 'event')
        fields(event, shapes[event['kind']])
        for key, value in event.items():
            require(isinstance(value, str) if key in ('reason', 'kind') else number(value), key)
