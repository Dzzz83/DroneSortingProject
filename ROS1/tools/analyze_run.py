"""Reduce one closed speed trial to a scalar record without replay data."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import uuid

from analyze_planning_trial import summarize_planning
from verify_warehouse import analyze
from drone_sorting.dashboard.metrics import planner_statistics
from drone_sorting.dashboard.telemetry import integer, number, text, vector

MAX_GAP = .5
NOISE_M = .0001
TURN_DEG = 5.
OUTCOMES = ('accepted', 'failed', 'timeout', 'incomplete')


def observation_rows(path, issues):
    if not path.exists():
        return
    with path.open() as stream:
        for line in stream:
            try:
                row = json.loads(line)
                if row['kind'] in ('course', 'trajectory', 'navigation'):
                    yield row['kind'], row['data']
            except (ValueError, TypeError, KeyError):
                issues.add('invalid_observation')


def trajectory_sample(data):
    return dict(
        t=number(data['simulation_time']), utc=integer(data['stamp_ms']) / 1000.,
        position=vector(data['position']), speed=number(data['actual_speed']),
        reason=data['stop_reason'], starvation=integer(data['starvation_count']),
        confirmed=data['stopped'] is True and data['queued_segments'] == 0
        and data['actual_speed'] == 0 and data['stop_reason'] == 'requested_stop')


def read_observations(path):
    """One attempt has one epoch. Never stitch a reset or a producer restart."""
    epochs, producers = set(), set()
    trajectory, course, navigation = {}, {}, {}
    smoothing = {}
    issues = set()
    for kind, data in observation_rows(path, issues):
        try:
            identity = data['run'] if kind == 'navigation' else data
            session = identity.get('unity_session_id', identity.get('session'))
            if kind == 'navigation' and session is None:
                continue  # Unbound startup heartbeat.
            epochs.add((text(session), integer(identity['reset_sequence'])))
            if len(epochs) > 1:
                issues.add('session_or_reset_changed')
                break
            if kind == 'trajectory':
                sample = trajectory_sample(data)
                trajectory[sample['t']] = sample
            elif kind == 'course':
                if any(type(data[k]) is not bool for k in ('package_attached', 'collision_observed')):
                    raise ValueError('Invalid course observation')
                course[number(data['stamp_utc_s'])] = (data['package_attached'], data['collision_observed'])
            else:
                producers.add(text(identity['producer_session_id']))
                if len(producers) > 1:
                    issues.add('producer_restart')
                    break
                stats = data.get('planner_stats')
                if stats and stats['call'] not in smoothing:
                    validated = planner_statistics(stats)
                    smoothing[validated['call']] = validated['smoothing_seconds']
                integer(data['planning_metrics']['calls'])
                navigation[number(data['stamp'])] = dict(
                    reason=data['reason'], state=data['state'], goal=vector(data['goal']),
                    planning=data['planning_metrics'])
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
            issues.add('invalid_observation')
    epoch = next(iter(epochs)) if len(epochs) == 1 else (None, None)
    return epoch, [trajectory[t] for t in sorted(trajectory)], course, navigation, smoothing, issues


def wait_reason(sample, status):
    if sample['reason'] == 'command_starvation':
        return 'execution'
    reason = status.get('reason')
    if reason == 'occupancy_unavailable':
        return 'sensing'
    if reason in ('fresh_stopping_sweep_blocked', 'authorization_inputs_expired_during_planning',
                  'approval_unavailable'):
        return 'authorization'
    if reason == 'awaiting_confirmed_stop':
        return 'stop_confirmation'
    # Planner latency and waiting_for_queue alone do not prove a blocked flight.
    return 'unknown'


def measure_motion(samples, goal, navigation, issues):
    """Use physical ROS XYZ chords and Unity seconds. Never bridge a gap."""
    if len(samples) < 2:
        issues.add('missing_motion')
        return {}, [], []
    changes = [i for i in range(1, len(samples))
               if math.dist(samples[i-1]['position'], samples[i]['position']) > NOISE_M]
    if not changes:
        issues.add('no_movement')
        return {}, [], []
    first = changes[0] - 1
    stop = next((i for i in range(changes[-1], len(samples)) if samples[i]['confirmed']), None)
    if stop is None:
        issues.add('missing_final_stop')
    last = len(samples) - 1 if stop is None else stop
    start, end = samples[first], samples[last]
    elapsed = end['t'] - start['t']
    distance = turn = 0.
    significant = stops = 0
    heading = None
    waiting = False
    waits, graph, events = {}, [], []
    stamps = sorted(navigation)
    for i in range(first + 1, last + 1):
        a, b = samples[i-1], samples[i]
        dt = b['t'] - a['t']
        delta = tuple(y-x for x, y in zip(a['position'], b['position']))
        length = math.dist(a['position'], b['position'])
        if not 0 < dt <= MAX_GAP or length > 2 * dt + .02:
            issues.add('trajectory_gap')
            events.append(dict(kind='gap', start_s=a['t'], end_s=b['t']))
            heading, waiting = None, False
            continue
        j = bisect_right(stamps, b['utc']) - 1
        status = navigation[stamps[j]] if j >= 0 and b['utc'] - stamps[j] <= MAX_GAP else {}
        if b['starvation'] > a['starvation']:
            events.append(dict(kind='starvation', t_s=b['t'], count=b['starvation'] - a['starvation']))
        if length <= NOISE_M:
            reason = wait_reason(b, status)
            waits[reason] = waits.get(reason, 0.) + dt
            if not waiting:
                stops += 1
            if not waiting or events[-1].get('reason') != reason:
                events.append(dict(kind='wait', reason=reason, start_s=a['t']))
            events[-1]['end_s'] = b['t']
            waiting = True
        else:
            waiting = False
            distance += length
            if math.hypot(*delta[:2]) > NOISE_M:
                angle = math.degrees(math.atan2(delta[1], delta[0]))
                if heading is not None:
                    change = abs((angle - heading + 180) % 360 - 180)
                    turn += change
                    significant += change >= TURN_DEG
                heading = angle
        if not graph or b['t'] - graph[-1]['t_s'] >= .1 or i == last:
            planning = status.get('planning', {})
            graph.append(dict(t_s=b['t'], speed_m_s=b['speed'], distance_m=distance,
                              goal_error_m=math.dist(b['position'], goal),
                              planning_calls=planning.get('calls'),
                              planning_total_s=planning.get('total_seconds')))
    return dict(
        start=start['position'], start_s=start['t'], end_s=end['t'], elapsed_s=elapsed,
        startup_s=start['t'] - samples[0]['t'],
        verification_dwell_s=None if stop is None else samples[-1]['t'] - end['t'],
        distance_m=distance, goal_error_m=math.dist(end['position'], goal),
        average_speed_m_s=distance / elapsed if elapsed > 0 and 'trajectory_gap' not in issues else None,
        peak_executor_speed_m_s=max(s['speed'] for s in samples[first:last+1]),
        heading_change_deg=turn, significant_turns=significant, stops=stops,
        stationary_s=sum(waits.values()), waits_s=waits, planning_blocked_s=None,
    ), graph, events


def physical_evidence(folder, epoch, issues):
    path = folder / 'physical.jsonl'
    try:
        with path.open() as stream:
            first = json.loads(json.loads(next(stream))['trajectory'])
        if (first['session'], first['reset_sequence']) != epoch:
            issues.add('physical_epoch_mismatch')
            return None
        return analyze(path)
    except (OSError, StopIteration, ValueError, KeyError, TypeError):
        issues.add('physical_trace_unavailable')
        return None


def classify(final, physical, contact, detached, issues, recorder):
    if contact or detached:
        return 'failed', 'contact' if contact else 'detachment'
    if final.get('reason') == 'timeout' or recorder == 'TIMEOUT':
        return 'timeout', 'timeout'
    if final.get('state') == 'FAILED':
        return 'failed', final['reason']
    if issues or not physical or final.get('state') != 'ARRIVED' or not recorder:
        return 'incomplete', ', '.join(sorted(issues)) or 'missing_terminal_evidence'
    if recorder != 'ARRIVED' or not physical['accepted']:
        return 'failed', 'physical_verification_failed'
    return 'accepted', None


def build_record(folder):
    config = json.loads((folder / 'configuration.json').read_text())
    epoch, samples, course, navigation, smoothing, issues = read_observations(folder / 'observations.jsonl')
    if config.get('observer_report'):
        try:
            issues.update(json.loads((folder / 'observer-issues.json').read_text()))
        except (OSError, ValueError):
            issues.add('observer_shutdown_unconfirmed')
    final = navigation[max(navigation)] if navigation else {}
    goal = final.get('goal')
    stamps = sorted(course)
    loaded = next((t for t in stamps if course[t][0]), None)
    if loaded is None:
        issues.add('missing_load')
        samples = []
    else:
        samples = [s for s in samples if s['utc'] >= loaded - .001]
        stamps = [t for t in stamps if t >= loaded]
        if (not samples or samples[0]['utc'] - loaded > MAX_GAP
                or samples[-1]['utc'] - stamps[-1] > MAX_GAP
                or any(b-a > MAX_GAP for a, b in zip(stamps, stamps[1:]))):
            issues.add('course_gap')
    if samples and any(b['t'] - a['t'] > MAX_GAP for a, b in zip(samples, samples[1:])):
        issues.add('trajectory_gap')
    if samples and (samples[0]['speed'] > 0 or not samples[0]['reason']):
        issues.add('late_start')
    if goal is None:
        issues.add('missing_navigation')
        samples = []
    motion, graph, events = measure_motion(samples, goal, navigation, issues)
    physical = physical_evidence(folder, epoch, issues)
    contact = any(course[t][1] for t in stamps)
    detached = loaded is not None and any(not course[t][0] for t in stamps)
    if physical:
        contact |= physical['contact_samples'] > 0
        detached |= physical['detached_samples'] > 0
    planning = final.get('planning')
    if not planning:
        issues.add('missing_planning_totals')
    elif planning['calls']:
        try:
            summarize_planning(folder)
        except (OSError, ValueError, TypeError, KeyError):
            issues.add('planning_log_mismatch')
        if (smoothing and len(smoothing) == planning['calls']
                and not math.isclose(sum(smoothing.values()), planning.get('smoothing_seconds', -1),
                                     abs_tol=1e-8)):
            issues.add('smoothing_mismatch')
    result = folder / 'result.txt'
    recorder = result.read_text().strip() if result.exists() else None
    if not recorder or final.get('state') not in ('ARRIVED', 'FAILED'):
        issues.add('missing_terminal_evidence')
    if physical and motion and math.dist(physical['end'], samples[-1]['position']) > .05:
        issues.add('final_position_mismatch')
    if physical and motion and math.dist(physical['start'], motion['start']) > .05:
        issues.add('initial_position_mismatch')
    outcome, reason = classify(final, physical, contact, detached, issues, recorder)
    efficiency = None
    if outcome == 'accepted' and motion.get('distance_m', 0.) > 0:
        efficiency = math.dist(motion['start'], goal) / motion['distance_m']
    if motion:
        events.insert(0, dict(kind='movement_started', t_s=motion['start_s']))
        if motion['verification_dwell_s'] is not None:
            events.append(dict(kind='confirmed_stop', t_s=motion['end_s']))
    events.append(dict(kind='terminal', outcome=outcome, reason=reason))
    return dict(
        schema_version=1, run_id=str(uuid.UUID(config['run_id'])), session=epoch[0], reset_sequence=epoch[1],
        algorithm=config['algorithm'], requested_speed_m_s=config['speed'], goal=goal,
        units=dict(position='ROS warehouse XYZ metres, Z up', time='seconds', angle='degrees'),
        clocks=dict(motion='Unity simulation_time', planning='monotonic', alignment='UTC'),
        coverage=dict(partial=bool(issues), issues=sorted(issues), trajectory_samples=len(samples),
                      course_samples=len(stamps), grid_calls_observed=len(smoothing),
                      gap_threshold_s=MAX_GAP),
        outcome=outcome, failure_reason=reason, counts=dict(attempts=1, **{k: int(k == outcome) for k in OUTCOMES}),
        contact=contact if physical or stamps else None, detached=detached if physical or loaded is not None else None,
        motion=motion, efficiency=efficiency, planning=planning,
        clearance_m=None, clearance_status='physical_box_distance_unavailable',
        samples=graph, events=events,
    )


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    print(json.dumps(build_record(parser.parse_args().folder), allow_nan=False, indent=2))
