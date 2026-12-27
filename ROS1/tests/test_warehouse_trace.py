"""Physical acceptance requires a loaded, clear path and stationary STOP dwell."""
import json
from pathlib import Path
import tempfile
import unittest
from verify_warehouse import analyze, recorded_destination


class WarehouseTraceTests(unittest.TestCase):
    goal = (34., 119.5, 2.8)

    def report(self, route=(), *, stop_at=(), dwell=2., observations=(), **changes):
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
            if observations:
                path.with_name('observations.jsonl').write_text(
                    '\n'.join(json.dumps(dict(kind='navigation', data=dict(goal=goal)))
                              for goal in observations))
            return analyze(path)['accepted']

    def test_recorded_destination_supports_extended_yard_and_rejects_wrong_arrival(self):
        self.goal = (34., 143.5, 2.8)
        self.assertTrue(self.report(observations=[self.goal]))
        self.assertFalse(self.report(observations=[self.goal], position=dict(x=34., y=119.5, z=2.8)))
        with self.assertRaisesRegex(ValueError, 'changed'):
            self.report(observations=[self.goal, (34., 119.5, 2.8)])
        for goal in ([34., float('nan'), 2.8], [34., 143.5], [34., True, 2.8]):
            with self.subTest(goal=goal), self.assertRaisesRegex(ValueError, 'Invalid recorded'):
                self.report(observations=[goal])

    def test_destination_must_match_the_physical_session_and_reset(self):
        initial = dict(session='current', reset_sequence=2)
        goal = [34., 143.5, 2.8]
        rows = [dict(kind='navigation', data=dict(goal=goal, run=dict(
            unity_session_id='other', reset_sequence=2)))]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'physical.jsonl'
            observations = path.with_name('observations.jsonl')
            observations.write_text('\n'.join(map(json.dumps, rows)))
            with self.assertRaisesRegex(ValueError, 'another run'):
                recorded_destination(path, initial)
            rows.append(dict(kind='navigation', data=dict(goal=goal, run=dict(
                unity_session_id='current', reset_sequence=2))))
            observations.write_text('\n'.join(map(json.dumps, rows)))
            self.assertEqual(recorded_destination(path, initial), tuple(goal))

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

    def test_diagonal_escape_requires_matching_command_and_epoch(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'physical.jsonl'
            rows = []
            for index, position in enumerate([(33.9, 119.5, 2.7), self.goal, self.goal]):
                status = dict(session='live', reset_sequence=0, sequence=1 + min(index, 1),
                              stopped=index > 0, queued_segments=int(index == 0),
                              stop_reason='requested_stop' if index else '')
                rows.append(dict(stamp=index * 2., position=dict(zip('xyz', position)),
                                 attached=True, contact=False, trajectory=json.dumps(status)))
            path.write_text('\n'.join(map(json.dumps, rows)))
            for session, accepted in [('live', True), ('previous', False)]:
                packet = dict(session=session, reset_sequence=0, sequence=1, emergency=True)
                path.with_name('observations.jsonl').write_text(json.dumps(dict(kind='command', data=packet)))
                self.assertEqual(analyze(path)['accepted'], accepted)

    def test_trace_without_attachment_is_not_a_loaded_run(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'trace.jsonl'
            path.write_text(json.dumps(dict(attached=False)))
            with self.assertRaisesRegex(ValueError, 'No physical attachment'):
                analyze(path)
