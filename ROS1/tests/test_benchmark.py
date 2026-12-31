"""Synthetic matrix, resume and benchmark reporting checks without launching ROS."""
from argparse import Namespace
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import uuid

from analyze_benchmark import aggregate, report, write_report
from run_benchmark import run, schedule


class BenchmarkTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name) / 'matrix'
        self.experiment = uuid.uuid4()

    def test_profiles_are_paired_rotated_and_reported_separately(self):
        slots = schedule(self.experiment, ['astar', 'ppo'], [2.], 2, ['constant', 'dynamic'])
        self.assertEqual(len({s['run_id'] for s in slots}), 8)
        astar = [s for s in slots if s['algorithm'] == 'astar']
        self.assertEqual([s['motion_profile'] for s in astar],
                         ['constant', 'dynamic', 'dynamic', 'constant'])
        rows = [dict(s, status='success' if s['motion_profile'] == 'constant' else 'failed',
                     reason=None, metrics={}) for s in astar]
        summary = aggregate(rows)
        self.assertEqual([g['successes'] for g in summary['groups']], [2, 0])
        self.assertIsNone(summary['highest_common_m_s'])

    def test_resume_preserves_incomplete_slot_and_rejects_drift(self):
        args = Namespace(output=self.folder, project=Path('Unity'), developer='test',
                         profiles=['constant'], repetitions=2, algorithms=['astar', 'ppo'], speeds=[.6],
                         experiment=self.experiment, timeout=60, resume=False, record=False,
                         dry_run=True)
        slots = schedule(self.experiment, args.algorithms, args.speeds, args.repetitions)
        self.assertEqual([s['algorithm'] for s in slots], ['astar', 'ppo', 'ppo', 'astar'])
        self.assertEqual(len({s['run_id'] for s in slots}), 4)
        launched = []

        def fake_trial(command, log):
            trial = Path(command[3])
            trial.mkdir()
            launched.append(trial.name)
            if len(launched) == 1:
                raise KeyboardInterrupt
            (trial / 'results.json').write_text('{"timeout": true}')
            return 1

        with patch('run_benchmark.conditions', return_value={'host': 'test'}), \
                patch('run_benchmark.launch', side_effect=fake_trial):
            run(args)
            self.assertFalse(self.folder.exists())
            args.dry_run = False
            with self.assertRaises(KeyboardInterrupt):
                run(args)
            args.resume = True
            run(args)
            run(args)
            self.assertEqual(launched, [s['name'] for s in slots])
            args.timeout = 120
            with self.assertRaises(ValueError):
                run(args)

    def test_concurrent_editor_is_incomplete_even_if_the_drone_arrives(self):
        slot = schedule(self.experiment, ['astar'], [2.], 1)[0]
        trial = self.folder / slot['name']
        trial.mkdir(parents=True)
        plan = dict(version=1, experiment_id=str(self.experiment), source='synthetic',
                    conditions=dict(host='test'), slots=[slot])
        (self.folder / 'manifest.json').write_text(json.dumps(plan))
        (trial / 'results.json').write_text(json.dumps(dict(other_editors=[123], accepted=True)))
        row = report(self.folder)['attempts'][0]
        self.assertEqual((row['status'], row['reason']), ('incomplete', 'concurrent_unity_editor'))

    def test_timeout_crash_missing_evidence_and_unstarted_slot(self):
        slots = schedule(self.experiment, ['astar'], [.6], 4)
        self.folder.mkdir()
        plan = dict(version=1, experiment_id=str(self.experiment), source='synthetic',
                    conditions=dict(host='test'), slots=slots)
        (self.folder / 'manifest.json').write_text(json.dumps(plan))
        for slot, result in zip(slots, [dict(timeout=True), dict(unity_exit=-11), dict(unity_exit=0)]):
            trial = self.folder / slot['name']
            trial.mkdir()
            (trial / 'results.json').write_text(json.dumps(result))
        data = report(self.folder)
        self.assertEqual([r['status'] for r in data['attempts']],
                         ['timeout', 'failed', 'incomplete', 'pending'])
        group = data['groups'][0]
        self.assertEqual((group['planned'], group['attempts'], group['successes']), (4, 3, 0))
        self.assertEqual(group['reasons']['missing run-record.json'], 1)
        self.assertIsNone(group['metrics']['distance_m']['mean'])
        self.assertIsNone(data['highest_common_m_s'])
        write_report(self.folder, data)
        with (self.folder / 'attempts.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 4)
        self.assertEqual(rows[0]['source'], 'synthetic')
        self.assertEqual(rows[0]['distance_m'], '')

    def test_only_successes_contribute_and_common_speed_requires_all_repetitions(self):
        def row(algorithm, speed, distance):
            return dict(algorithm=algorithm, speed=speed, metrics={'distance_m': distance},
                        status='success' if distance else 'failed', reason=None if distance else 'contact')

        data = aggregate([row('astar', .6, 1), row('astar', .6, 2), row('astar', .6, 6),
                          row('astar', 1.2, 5), row('ppo', .6, 4), row('ppo', 1.2, 3),
                          row('ppo', 1.2, 0)])
        stats = data['groups'][0]['metrics']['distance_m']
        self.assertEqual((stats['n'], stats['mean'], stats['median']), (3, 3, 2))
        self.assertAlmostEqual(stats['stdev'], 7 ** .5)
        ppo = data['groups'][-1]
        self.assertEqual((ppo['attempts'], ppo['successes']), (2, 1))
        self.assertEqual(ppo['metrics']['distance_m']['mean'], 3)
        self.assertIsNone(ppo['metrics']['distance_m']['stdev'])
        self.assertEqual(data['highest_common_m_s'], .6)
        self.assertEqual(data['highest_by_algorithm_m_s'], {'astar': 1.2, 'ppo': .6})
