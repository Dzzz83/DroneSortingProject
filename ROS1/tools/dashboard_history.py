"""Offline dashboard for the host history environment. No ROS dependencies."""
import asyncio
from collections import defaultdict
from datetime import date
import json
import math
from pathlib import Path
import tempfile
from uuid import UUID

from aiohttp import web
import psycopg

from analyze_benchmark import aggregate, measurements, METRICS
from drone_sorting.dashboard.server import add_workspace, package_root
from history import connect, export, import_batch
from history_format import require, unique_object

PAGE_SIZE = 20
PORT = 10003


def search(db, filters):
    conditions, args = [], []
    for name in ('algorithm', 'scenario', 'head', 'outcome', 'speed', 'date', 'query'):
        value = filters.get(name)
        if not value:
            continue
        require(isinstance(value, str) and len(value) <= 256, name)
        if name == 'date':
            conditions.append("((configuration->>'started_at')::timestamptz AT TIME ZONE 'UTC')::date = %s")
            args.append(date.fromisoformat(value))
        elif name == 'speed':
            conditions.append("(configuration->>'speed')::numeric = %s")
            args.append(float(value))
        elif name == 'query':
            conditions.append("""strpos(lower(concat_ws(' ', note, run_id, experiment_id,
                configuration->>'developer')), lower(%s)) > 0""")
            args.append(value)
        elif name == 'outcome':
            conditions.append("summary->>'outcome' = %s")
            args.append(value)
        else:
            conditions.append("strpos(lower(configuration->>%s), lower(%s)) = 1")
            args.extend([name, value])
    page = filters.get('page', 0)
    require(type(page) is int and 0 <= page <= 100000, 'page')
    where = ' WHERE ' + ' AND '.join(conditions) if conditions else ''
    rows = db.execute("""
        SELECT configuration, summary->>'outcome', pinned, note, samples IS NULL
        FROM runs JOIN annotations USING (run_id)""" + where + """
        ORDER BY pinned DESC, (configuration->>'started_at')::timestamptz DESC, run_id
        LIMIT %s OFFSET %s""", [*args, PAGE_SIZE + 1, page * PAGE_SIZE]).fetchall()
    return dict(more=len(rows) > PAGE_SIZE, rows=[
        dict(configuration=c, outcome=o, pinned=p, note=n, expired=e)
        for c, o, p, n, e in rows[:PAGE_SIZE]])


def compare_history(rows):
    """Separate physical outcomes from the stricter coupled benchmark verdict."""
    buckets = defaultdict(list)
    for config, record, expired in rows:
        conditions = {key: config[key] for key in (
            'scenario', 'scene_sha256', 'load', 'motion_profile', 'speed', 'head', 'dirty',
            'model_sha256', 'unity', 'ros', 'hardware', 'os', 'tuning')}
        conditions.update(start=record['motion'].get('start'), goal=record['goal'])
        status = 'success' if record['outcome'] == 'accepted' else record['outcome']
        buckets[json.dumps(conditions)].append(dict(
            run_id=config['run_id'], algorithm=config['algorithm'], speed=config['speed'],
            status=status, reason=record['failure_reason'], expired=expired,
            partial=record['coverage']['partial'],
            metrics=measurements(record) if status == 'success' else {}))
    return [dict(conditions=json.loads(key), attempts=attempts, groups=aggregate(attempts)['groups'])
            for key, attempts in buckets.items()]


def compare_report(report, algorithm, speed):
    require(type(report['version']) is int and report['version'] == 1
            and isinstance(report['conditions'], dict) and isinstance(report['source'], str)
            and report['source'] and isinstance(report['attempts'], list)
            and 0 < len(report['attempts']) <= 5000, 'benchmark report')
    rows = []
    hardware = set()
    sessions = set()
    for row in report['attempts']:
        require(row['algorithm'] in ('astar', 'heuristic', 'dstar_lite', 'ppo', 'transformer')
                and type(row['speed']) in (int, float) and 0 < row['speed'] <= 2
                and row['status'] in ('success', 'failed', 'incomplete', 'pending', 'timeout')
                and isinstance(row['metrics'], dict)
                and (row['reason'] is None or isinstance(row['reason'], str)), 'attempt')
        if row['status'] == 'success':
            if row.get('hardware'):
                hardware.add(row['hardware'])
                require(len(hardware) == 1, 'mixed successful benchmark hardware')
            if row.get('session'):
                require(row['session'] not in sessions, 'duplicate successful session')
                sessions.add(row['session'])
        for key in METRICS:
            value = row['metrics'].get(key)
            require(value is None or type(value) in (int, float) and math.isfinite(value), key)
        if (not algorithm or row['algorithm'] == algorithm) and (not speed or row['speed'] == float(speed)):
            rows.append(row)
    if not rows:
        return []
    return [dict(conditions=report['conditions'], source=report['source'],
                 experiment_id=report['experiment_id'], attempts=rows, **aggregate(rows))]


def database_action(db, action, data):
    if action == 'search':
        return search(db, data)
    if action == 'import':
        files = data['files']
        require(isinstance(files, list) and 1 <= len(files) <= 20, 'file count')
        with tempfile.TemporaryDirectory() as directory:
            paths = []
            for i, content in enumerate(files):
                require(isinstance(content, str), 'file')
                path = Path(directory) / f'{i}.json'
                path.write_text(content)
                paths.append(path)
            return [result for _, result in import_batch(db, paths)]
    if action == 'compare':
        if data.get('experiment'):
            predicate = 'experiment_id=%s'
            parameter = UUID(data['experiment'])
        else:
            ids = data['ids']
            require(isinstance(ids, list) and 1 <= len(ids) <= 500, 'selection')
            predicate = 'run_id=ANY(%s)'
            parameter = [UUID(run) for run in ids]
        rows = db.execute('SELECT configuration, summary, samples IS NULL FROM runs WHERE '
                          + predicate + ' ORDER BY run_id LIMIT 501', (parameter,)).fetchall()
        require(len(rows) <= 500, 'experiment exceeds 500 runs')
        if not data.get('experiment'):
            require(len(rows) == len(parameter), 'missing or duplicate selection')
        return compare_history([(c, r, expired) for c, r, expired in rows
                                if (not data.get('algorithm') or c['algorithm'] == data['algorithm'])
                                and (not data.get('speed') or c['speed'] == float(data['speed']))])

    run = UUID(data['id'])
    if action == 'get':
        row = db.execute("""SELECT configuration, summary, samples, events, pinned, note
                            FROM runs JOIN annotations USING (run_id) WHERE run_id=%s""", (run,)).fetchone()
        require(row, 'unknown run')
        config, summary, samples, events, pinned, note = row
        return dict(configuration=config, record=dict(summary, samples=samples, events=events),
                    pinned=pinned, note=note)
    if action == 'export':
        with tempfile.TemporaryDirectory() as directory:
            return json.loads(export(db, run, Path(directory)).read_text())
    if action == 'annotate':
        require(type(data['pinned']) is bool and isinstance(data['note'], str)
                and len(data['note']) <= 2000, 'annotation')
        updated = db.execute('UPDATE annotations SET note=%s, pinned=%s WHERE run_id=%s',
                             (data['note'], data['pinned'], run))
        require(updated.rowcount == 1, 'unknown run')
        return True
    if action == 'delete':
        require(data['confirm'] == str(run), 'confirmation')
        with db.transaction():
            removed = db.execute('DELETE FROM annotations WHERE run_id=%s AND NOT pinned RETURNING run_id',
                                 (run,)).fetchone()
            require(removed, 'pinned or unknown run')
            db.execute('DELETE FROM runs WHERE run_id=%s', (run,))
        return True
    raise ValueError('Unknown operation')


def dispatch(action, body):
    data = json.loads(body, object_pairs_hook=unique_object)
    require(isinstance(data, dict), 'request')
    if action == 'report':
        return compare_report(data['report'], data.get('algorithm'), data.get('speed'))
    with connect() as db:
        return database_action(db, action, data)


async def handle(request):
    if (request.host not in (f'127.0.0.1:{PORT}', f'localhost:{PORT}')
            or request.headers.get('Origin') != 'http://' + request.host
            or request.content_type != 'application/json'):
        raise web.HTTPForbidden()
    try:
        result = await asyncio.to_thread(dispatch, request.match_info['action'], await request.read())
        return web.json_response(result, headers={'Cache-Control': 'no-store'},
                                 dumps=lambda obj: json.dumps(obj, allow_nan=False))
    except (KeyError, TypeError, AttributeError, OverflowError, RecursionError, ValueError,
            psycopg.DataError, psycopg.IntegrityError) as error:
        return web.json_response(dict(error=str(error) if type(error) is ValueError else
                                      'Invalid request or file. Check the format and try again.'), status=400)
    except (psycopg.Error, OSError):
        return web.json_response(dict(error='History unavailable. Check PostgreSQL and migrations, then retry.'),
                                 status=503)


def application():
    async def home(request):
        raise web.HTTPFound('/history')

    app = web.Application(client_max_size=16 * 1024**2)
    app.router.add_get('/', home)
    add_workspace(app, package_root() / 'web/dashboard')
    app.router.add_post('/api/history/{action}', handle)
    return app


if __name__ == '__main__':
    web.run_app(application(), host='127.0.0.1', port=PORT)
