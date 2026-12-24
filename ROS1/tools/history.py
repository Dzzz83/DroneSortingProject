"""Local PostgreSQL history for closed warehouse trials."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
from uuid import UUID

import psycopg
from psycopg.types.json import Json

from history_queue import PENDING, enqueue
from history_format import read_document

MIGRATIONS = Path(__file__).resolve().parents[1] / 'history/migrations'


def connect():
    return psycopg.connect(host='127.0.0.1', hostaddr='127.0.0.1', user='warehouse',
                           dbname=os.getenv('PGDATABASE', 'warehouse'),
                           port=os.getenv('PGPORT', '55432'), connect_timeout=3,
                           options='-c statement_timeout=10000', autocommit=True)


def migrate(db, directory=MIGRATIONS):
    with db.transaction():
        db.execute('SELECT pg_advisory_xact_lock(721907)')
        db.execute('CREATE TABLE IF NOT EXISTS migrations (version text PRIMARY KEY)')
        applied = [row[0] for row in db.execute('SELECT version FROM migrations ORDER BY version')]
        files = sorted(directory.glob('*.sql'))
        if applied != [p.name for p in files[:len(applied)]]:
            raise ValueError('Unexpected migration history')
        for path in files[len(applied):]:
            db.execute(path.read_text())
            db.execute('INSERT INTO migrations VALUES (%s)', (path.name,))


def store(db, path):
    document = read_document(path)
    canonical = json.dumps(document, sort_keys=True, allow_nan=False)
    digest = hashlib.sha256(canonical.encode()).hexdigest()
    config = document['configuration']
    record = document['record']
    run = record['run_id']
    group = config['experiment_id']
    samples = record.pop('samples')
    events = record.pop('events')
    with db.transaction():
        db.execute('INSERT INTO experiments VALUES (%s) ON CONFLICT DO NOTHING', (group,))
        inserted = db.execute("""
            INSERT INTO runs (run_id, experiment_id, digest, configuration, summary, samples, events)
            VALUES (%s,%s,%s,%s,%s,%s,%s) ON CONFLICT DO NOTHING RETURNING run_id
            """, (run, group, digest, Json(config), Json(record), Json(samples), Json(events)))
        if inserted.fetchone():
            db.execute('INSERT INTO annotations (run_id) VALUES (%s)', (run,))
            return 'inserted'
        existing = db.execute('SELECT digest FROM runs WHERE run_id=%s', (run,)).fetchone()
        if existing[0] != digest:
            raise ValueError(f'Conflicting content for {run}')
        return 'duplicate'


def import_batch(db, paths):
    with db.transaction():
        return [(path, store(db, path)) for path in paths]


def export(db, run, folder):
    row = db.execute('SELECT configuration, summary, samples, events FROM runs WHERE run_id=%s',
                     (run,)).fetchone()
    if not row or None in row:
        raise ValueError(f'Unknown run or expired detail: {run}')
    config, record, samples, events = row
    record.update(samples=samples, events=events)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f'{run}.json'
    with path.open('x') as stream:
        json.dump(dict(exchange_version=1, configuration=config, record=record), stream)
    return path


def retain(db, graphs=90, events=30, abandoned=3, apply=False):
    if min(graphs, events, abandoned) < 1:
        raise ValueError('Retention days must be positive')
    with db.transaction():
        rows = db.execute("""
            WITH deadlines AS (
                SELECT run_id, now() - stored_at AS age,
                       summary->>'outcome' = 'incomplete' AND summary->>'motion' = '{}' AS abandoned
                FROM runs
            )
            SELECT run_id,
                samples IS NOT NULL AND age >= make_interval(days => CASE WHEN abandoned THEN %s ELSE %s END),
                events IS NOT NULL AND age >= make_interval(days => CASE WHEN abandoned THEN %s ELSE %s END)
            FROM runs JOIN annotations USING (run_id) JOIN deadlines USING (run_id)
            WHERE NOT pinned AND (samples IS NOT NULL OR events IS NOT NULL)
            FOR UPDATE OF runs, annotations
        """, (abandoned, graphs, abandoned, events)).fetchall()
        for run, graph_due, events_due in rows:
            for field, due in [('samples', graph_due), ('events', events_due)]:
                if due:
                    print('expire' if apply else 'eligible', run, field)
                    if apply:
                        db.execute(f'UPDATE runs SET {field}=NULL, {field}_expired_at=now() WHERE run_id=%s',
                                   (run,))


def drain(pending=PENDING):
    ok = True
    with connect() as db:
        for path in sorted(pending.glob('*.json')):
            try:
                result = store(db, path)
                path.unlink(missing_ok=True)
                print(result, path.stem, flush=True)
            except (OSError, ValueError, psycopg.DataError) as error:
                print(path, error, file=sys.stderr)
                ok = False
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='action', required=True)
    commands.add_parser('migrate')
    commands.add_parser('retry').add_argument('--watch', action='store_true')
    commands.add_parser('queue').add_argument('trial', type=Path)
    commands.add_parser('import').add_argument('files', nargs='+', type=Path)
    output = commands.add_parser('export')
    output.add_argument('folder', type=Path)
    output.add_argument('runs', nargs='+', type=UUID)
    cleanup = commands.add_parser('retain')
    cleanup.add_argument('--graphs', type=int, default=90)
    cleanup.add_argument('--events', type=int, default=30)
    cleanup.add_argument('--abandoned', type=int, default=3)
    cleanup.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    if args.action == 'queue':
        print(enqueue(args.trial))
        return
    if args.action == 'retry':
        while True:
            try:
                ok = drain()
                if not args.watch:
                    return 0 if ok else 1
            except psycopg.Error as error:
                if not args.watch:
                    raise
                print('History unavailable. Retrying in 5 s.', error, file=sys.stderr)
            time.sleep(5)
    with connect() as db:
        if args.action == 'migrate':
            migrate(db)
        elif args.action == 'export':
            for run in args.runs:
                print(export(db, run, args.folder))
        elif args.action == 'import':
            for path, result in import_batch(db, args.files):
                print(path, result)
        elif args.action == 'retain':
            retain(db, args.graphs, args.events, args.abandoned, args.apply)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, psycopg.Error) as error:
        sys.exit(str(error))
