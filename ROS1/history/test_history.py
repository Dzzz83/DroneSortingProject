"""Integration checks confined to a fresh schema in warehouse_test."""
import json
from pathlib import Path
import tempfile
import unittest
from uuid import uuid4

import psycopg

from analyze_run import build_record
from history import connect, export, import_batch, migrate, retain, store
from history_queue import enqueue


class HistoryFixture(unittest.TestCase):
    def setUp(self):
        self.db = connect()
        self.addCleanup(self.db.close)
        self.assertEqual(self.db.info.dbname, 'warehouse_test')
        self.db.execute('BEGIN')
        self.addCleanup(self.db.execute, 'ROLLBACK')
        schema = 'test_' + uuid4().hex
        self.db.execute(f'CREATE SCHEMA {schema}')
        self.db.execute(f'SET LOCAL search_path TO {schema}')
        migrate(self.db)
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.run = str(uuid4())
        config = dict(run_id=self.run, algorithm='astar', speed=.6, experiment_id=str(uuid4()),
                      developer='test', started_at='2026-12-20T00:00:00+00:00',
                      scenario='TwoWarehouseDelivery', load='fixture-attached', ros='noetic',
                      os='Linux', hardware='test', unity='6000.6.0f1', model_sha256='a'*64,
                      scene_sha256='b'*64, dirty=False, observer_report=True, head='c'*40,
                      tuning='astar: {}', motion_profile='constant')
        (self.folder / 'configuration.json').write_text(json.dumps(config))
        record = build_record(self.folder)
        self.assertIn('observer_shutdown_unconfirmed', record['coverage']['issues'])
        (self.folder / 'run-record.json').write_text(json.dumps(record))
        self.pending = self.folder / 'pending'
        self.path = enqueue(self.folder, self.pending)


class HistoryTests(HistoryFixture):
    def test_repeat_setup_and_rollback(self):
        migrate(self.db)
        (self.folder / '001_history.sql').touch()
        (self.folder / '002_bad.sql').write_text('CREATE TABLE interrupted (id uuid); SELECT 1/0')
        with self.assertRaises(psycopg.errors.DivisionByZero):
            migrate(self.db, self.folder)
        self.assertIsNone(self.db.execute("SELECT to_regclass('interrupted')").fetchone()[0])
        migrate(self.db)

    def test_queue_limit_duplicate_conflict_and_private_notes(self):
        with self.assertRaises(OSError):
            enqueue(self.folder, self.folder / 'full', limit=1)
        self.assertEqual(store(self.db, self.path), 'inserted')
        self.assertEqual(store(self.db, self.path), 'duplicate')
        self.db.execute("UPDATE annotations SET note='private', pinned=true")
        doc = json.loads(self.path.read_text())
        doc['configuration']['experiment_id'] = str(uuid4())
        self.path.write_text(json.dumps(doc))
        with self.assertRaisesRegex(ValueError, 'Conflicting'):
            store(self.db, self.path)
        self.assertEqual(self.db.execute('SELECT count(*) FROM experiments').fetchone()[0], 1)
        copy = export(self.db, self.run, self.folder)
        self.assertNotIn('private', copy.read_text())
        self.assertEqual(store(self.db, copy), 'duplicate')

    def test_invalid_exchange_and_metric_versions(self):
        for key in ('exchange_version', 'schema_version'):
            doc = json.loads(self.path.read_text())
            target = doc if key == 'exchange_version' else doc['record']
            target[key] = 2
            bad = self.folder / 'bad.json'
            bad.write_text(json.dumps(doc))
            with self.assertRaises(ValueError):
                import_batch(self.db, [self.path, bad])
        self.assertEqual(self.db.execute('SELECT count(*) FROM runs').fetchone()[0], 0)

    def test_retention_preview_pin_and_inclusive_boundaries(self):
        store(self.db, self.path)

        def check(days, samples, events, apply=True):
            self.db.execute('UPDATE runs SET stored_at=now()-make_interval(days => %s)', (days,))
            retain(self.db, apply=apply)
            row = self.db.execute("""SELECT samples_expired_at IS NOT NULL, events_expired_at IS NOT NULL,
                                     summary->>'failure_reason' FROM runs""").fetchone()
            self.assertEqual(row[:2], (samples, events))
            self.assertTrue(row[2])

        check(2, False, False)
        check(3, False, False, apply=False)
        self.db.execute('UPDATE annotations SET pinned=true')
        check(100, False, False)
        self.db.execute('UPDATE annotations SET pinned=false')
        check(3, True, True)
        self.assertEqual(store(self.db, self.path), 'duplicate')
        with self.assertRaises(ValueError):
            export(self.db, self.run, self.folder)
        # Model a closed failure with diagnostic detail instead of an abandoned startup.
        self.db.execute("""UPDATE runs SET summary=jsonb_set(summary::jsonb,'{outcome}','"failed"'),
                        samples='[]', events='[]', samples_expired_at=NULL, events_expired_at=NULL""")
        check(29, False, False)
        check(30, False, True)
        check(89, False, True)
        check(90, True, True)
