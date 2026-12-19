"""Physical acceptance rejects contact, loss of load and unconfirmed stopping."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from verify_warehouse import analyze


class WarehouseTraceTests(unittest.TestCase):
    def report(self, **changes):
        sample=dict(stamp=1.,position=dict(x=34.,y=119.5,z=2.8),attached=True,contact=False,
            trajectory=json.dumps(dict(stopped=True,queued_segments=0)))
        sample.update(changes)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'trace.jsonl'
            path.write_text(json.dumps(sample)+'\n')
            return analyze(path)

    def test_confirmed_goal_requires_clear_contact_and_queue(self):
        self.assertTrue(self.report()['accepted'])
        self.assertFalse(self.report(contact=True)['accepted'])
        self.assertFalse(self.report(trajectory=json.dumps(dict(stopped=False,queued_segments=1)))['accepted'])
        self.assertFalse(self.report(position=dict(x=34.,y=118.,z=2.8))['accepted'])

    def test_level_diagonals_need_the_steering_option_and_climbing_ones_always_fail(self):
        def run(start, **options):
            samples = [dict(stamp=float(i), position=dict(zip('xyz', p)), attached=True, contact=False,
                            trajectory=json.dumps(dict(stopped=True, queued_segments=0)))
                       for i, p in enumerate((start, (34., 119.5, 2.8)))]
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder)/'trace.jsonl'
                path.write_text('\n'.join(map(json.dumps, samples)))
                return analyze(path, **options)['accepted']
        self.assertFalse(run((33.9, 119.4, 2.8)))
        self.assertTrue(run((33.9, 119.4, 2.8), steering=True))
        self.assertFalse(run((33.9, 119.5, 2.7), steering=True))
        self.assertTrue(run((34., 119.5, 2.7), steering=True))

    def test_trace_without_attachment_is_not_a_loaded_run(self):
        with self.assertRaisesRegex(ValueError,'No physical attachment'):
            self.report(attached=False)
