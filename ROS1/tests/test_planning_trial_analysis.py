"""Planning summaries must count actual calls, not repeated status samples."""
import json
from pathlib import Path
import tempfile
import unittest

from analyze_planning_trial import summarize_planning


class PlanningTrialAnalysisTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)
        self.calls = [dict(call=1, algorithm='astar', seconds=.01, state='READY'),
                      dict(call=2, algorithm='astar', seconds=.03, state='HOLD')]
        self.status = dict(algorithm='astar', state='ARRIVED', planning_metrics=dict(
            calls=2, total_seconds=.04, average_seconds=.02, maximum_seconds=.03,
            results=dict(READY=1, HOLD=1, FAILED=0)))

    def write_records(self):
        (self.folder / 'ros.log').write_text('\n'.join(
            '[INFO] Planning call: ' + json.dumps(call) for call in self.calls))
        row = json.dumps(dict(kind='navigation', data=self.status)) + '\n'
        (self.folder / 'observations.jsonl').write_text(row * 3)

    def test_repeated_status_does_not_multiply_time_and_hold_is_counted(self):
        self.write_records()
        result = summarize_planning(self.folder)
        self.assertEqual(result['calls'], 2)
        self.assertAlmostEqual(result['total_seconds'], .04)
        self.assertAlmostEqual(result['average_seconds'], .02)
        self.assertEqual(result['results']['HOLD'], 1)

    def test_missing_call_is_rejected(self):
        self.calls.pop(0)
        self.write_records()
        with self.assertRaisesRegex(ValueError, 'Missing'):
            summarize_planning(self.folder)

    def test_unobserved_final_totals_are_rejected(self):
        self.status['planning_metrics']['calls'] = 1
        self.write_records()
        with self.assertRaisesRegex(ValueError, 'final controller totals'):
            summarize_planning(self.folder)

    def test_invalid_duration_is_rejected(self):
        self.calls[0]['seconds'] = float('nan')
        self.write_records()
        with self.assertRaisesRegex(ValueError, 'Invalid planning duration'):
            summarize_planning(self.folder)
