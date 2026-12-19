"""Physical acceptance requires a loaded, clear path and stationary STOP dwell."""
import json
from pathlib import Path
import tempfile
import unittest
from verify_warehouse import analyze


class WarehouseTraceTests(unittest.TestCase):
    goal = (34., 119.5, 2.8)

    def report(self, route=(), *, stop_at=(), dwell=2., **changes):
        samples = []
        for i, point in enumerate((*route, self.goal, self.goal)):
            stopped = i >= len(route) or i in stop_at
            status = dict(stopped=stopped, queued_segments=0 if stopped else 1,
                          stop_reason='requested_stop' if stopped else '')
            sample = dict(stamp=float(i), position=dict(zip('xyz', point)), attached=True,
                          contact=False, trajectory=json.dumps(status))
            samples.append(sample)
        samples[-1].update(stamp=samples[-2]['stamp'] + dwell, **changes)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'trace.jsonl'
            path.write_text('\n'.join(map(json.dumps, samples)))
            return analyze(path)['accepted']

    def test_confirmed_goal_requires_clear_contact_load_and_queue(self):
        self.assertTrue(self.report())
        self.assertFalse(self.report(contact=True))
        self.assertFalse(self.report(attached=False))
        self.assertFalse(self.report(dwell=.1))
        self.assertFalse(self.report(trajectory=json.dumps(dict(stopped=False, queued_segments=1))))
        self.assertFalse(self.report(position=dict(x=34., y=118., z=2.8)))

    def test_stop_dwell_cannot_span_a_reset(self):
        with self.assertRaisesRegex(ValueError, 'multiple runs'):
            self.report(trajectory=json.dumps(dict(reset_sequence=1, stopped=True, queued_segments=0)))

    def test_level_turn_and_vertical_transition(self):
        self.assertTrue(self.report([(33.9, 119.4, 2.8), (34.1, 119.3, 2.8)]))
        self.assertFalse(self.report([(33.9, 119.5, 2.7)]))
        route = [(33.9, 119.5, 2.7), (33.9, 119.5, 2.8)]
        self.assertFalse(self.report(route))
        self.assertTrue(self.report(route, stop_at=(1,)))

    def test_trace_without_attachment_is_not_a_loaded_run(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'trace.jsonl'
            path.write_text(json.dumps(dict(attached=False)))
            with self.assertRaisesRegex(ValueError, 'No physical attachment'):
                analyze(path)
