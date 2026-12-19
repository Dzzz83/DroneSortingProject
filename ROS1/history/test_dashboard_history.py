"""Host-only dashboard contracts. Database cases share the isolated history fixture."""
import asyncio
import json
from unittest import TestCase
from unittest.mock import patch
from uuid import uuid4

from aiohttp import web
from aiohttp.test_utils import make_mocked_request
import psycopg

from dashboard_history import compare_history, compare_report, database_action, handle, PORT
import test_history


class DashboardHistoryTests(test_history.HistoryFixture):
    def test_filters_paging_and_scope(self):
        doc = json.loads(self.path.read_text())
        files = [self.path.read_text()]
        for i in range(20):
            doc['record']['run_id'] = doc['configuration']['run_id'] = str(uuid4())
            files.append(json.dumps(doc))
        with self.assertRaises(ValueError):
            database_action(self.db, 'import', dict(files=[files[0], '{}']))
        self.assertFalse(database_action(self.db, 'search', {})['rows'])
        for batch in [files[:20], files[20:]]:
            database_action(self.db, 'import', dict(files=batch))
        filters = dict(algorithm='astar', scenario='two', outcome='incomplete', date='2026-12-20',
                       speed='0.6', query='test', head='ccc')
        first = database_action(self.db, 'search', filters)
        self.assertTrue(first['more'])
        self.assertEqual(len(first['rows']), 20)
        second = database_action(self.db, 'search', dict(filters, page=1))
        self.assertFalse(second['more'])
        self.assertEqual(len(second['rows']), 1)
        for key in filters:
            value = dict(date='2026-12-21', speed='1.2').get(key, "x' OR '1'='1")
            self.assertFalse(database_action(self.db, 'search', {key:value})['rows'])
        group = dict(experiment=doc['configuration']['experiment_id'])
        result = database_action(self.db, 'compare', group)
        self.assertEqual(result[0]['groups'][0]['attempts'], 21)
        self.assertFalse(database_action(self.db, 'compare', dict(group, speed='1.2')))
        with self.assertRaises(ValueError):
            database_action(self.db, 'compare', dict(ids=[self.run, str(uuid4())]))

    def test_pin_confirmation_export_and_expired_summary(self):
        data = dict(id=self.run)
        database_action(self.db, 'import', dict(files=[self.path.read_text()]))
        database_action(self.db, 'annotate', dict(data, note='private', pinned=True))
        self.assertEqual(database_action(self.db, 'get', data)['note'], 'private')
        self.assertEqual(database_action(self.db, 'export', data), json.loads(self.path.read_text()))
        with self.assertRaises(ValueError):
            database_action(self.db, 'delete', dict(data, confirm=self.run))
        database_action(self.db, 'annotate', dict(data, note='', pinned=False))
        with self.assertRaises(ValueError):
            database_action(self.db, 'delete', dict(data, confirm=str(uuid4())))
        self.db.execute('UPDATE runs SET samples=NULL, samples_expired_at=now()')
        self.assertIsNone(database_action(self.db, 'get', data)['record']['samples'])
        with self.assertRaises(ValueError):
            database_action(self.db, 'export', data)
        database_action(self.db, 'delete', dict(data, confirm=self.run))
        self.assertFalse(database_action(self.db, 'search', {})['rows'])

    def test_conditions_and_all_failures(self):
        doc = json.loads(self.path.read_text())
        config, record = doc['configuration'], doc['record']
        rows = [(config, record, True)]
        for key in ('hardware', 'load', 'scenario', 'head', 'speed', 'scene_sha256'):
            rows.append(({**config, key:'different'}, record, False))
        rows.append((config, dict(record, goal=[1,2,3]), False))
        rows.append((config, dict(record, motion=dict(start=[4,5,6])), False))
        result = compare_history(rows)
        self.assertEqual(len(result), len(rows))
        for group in result:
            stats = group['groups'][0]
            self.assertEqual(stats['successes'], 0)
            self.assertIsNone(stats['metrics']['elapsed_s']['mean'])


class DashboardBoundaryTests(TestCase):
    def test_origin_and_outage(self):
        async def exercise():
            host = f'127.0.0.1:{PORT}'
            for origin, authority in [('https://foreign.invalid', host),
                                      ('http://foreign.invalid', 'foreign.invalid')]:
                request = make_mocked_request('POST', '/', headers={
                    'Host':authority, 'Origin':origin, 'Content-Type':'application/json'})
                with self.assertRaises(web.HTTPForbidden):
                    await handle(request)
            request = make_mocked_request('POST', '/', match_info=dict(action='search'),
                headers={'Host':host, 'Origin':'http://' + host, 'Content-Type':'application/json'})
            with patch.object(type(request), 'read', return_value=b'{}'), patch(
                    'dashboard_history.connect', side_effect=psycopg.OperationalError('secret')):
                response = await handle(request)
            self.assertEqual(response.status, 503)
            self.assertNotIn('secret', response.text)
            self.assertIn('retry', response.text)
        asyncio.run(exercise())

    def test_pilot_style_speed_verdict_and_denominators(self):
        row = dict(algorithm='dstar_lite', speed=1.2, outcome='accepted', status='success',
                   reason=None, metrics=dict(elapsed_s=72))
        report = dict(version=1, source='coupled_ros_unity', experiment_id=str(uuid4()),
                      conditions={}, attempts=[row,dict(row, status='failed', reason='starvation'),
                                              dict(row, speed=.6, status='pending')])
        group = compare_report(report, 'dstar_lite', '1.2')[0]['groups'][0]
        self.assertEqual((group['successes'], group['attempts']), (1, 2))
        self.assertEqual(group['metrics']['elapsed_s']['n'], 1)
        self.assertFalse(compare_report(report, 'ppo', None))
        for key in ('hardware', 'session'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                first = dict(row, hardware='machine1', session='session1')
                second = dict(first, hardware='machine2' if key == 'hardware' else 'machine1',
                              session='session1' if key == 'session' else 'session2')
                compare_report(dict(report, attempts=[first, second]), None, None)
