"""A physical arrival must not hide profile discontinuities or buffer gaps."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from analyze_speed_trial import analyze_speed_trial


class SpeedTrialAnalysisTests(unittest.TestCase):
    def setUp(self):
        self.status = dict(actual_speed=0., starvation_count=0, stop_reason='requested_stop')
        self.command = dict(sequence=2, start_speed=0., end_speed=.02, duration=.02,
                            profile='linear_speed_v1', start=dict(x=34., y=119.4998, z=2.8),
                            end=dict(x=34., y=119.5, z=2.8))

    def analyze(self, status=None, commands=None):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            sample = dict(stamp=1., attached=True, contact=False,
                          position=dict(x=34., y=119.5, z=2.8),
                          trajectory=json.dumps(dict(stopped=True, stop_reason='requested_stop', queued_segments=0, simulation_time=1.)))
            folder.joinpath('physical.jsonl').write_text(json.dumps(sample) + '\n' + json.dumps(dict(sample, stamp=3.)) + '\n')
            folder.joinpath('result.txt').write_text('ARRIVED')
            rows = [dict(kind='trajectory', data=status or self.status)]
            rows.extend(dict(kind='command', data=packet) for packet in
                        (commands or [dict(sequence=1, stop=True), self.command]))
            folder.joinpath('observations.jsonl').write_text(
                ''.join(json.dumps(row) + '\n' for row in rows))
            return analyze_speed_trial(folder)

    def test_arrival_with_continuous_bounded_profile_is_accepted(self):
        self.assertTrue(self.analyze()['accepted'])

    def test_underrun_or_executor_rejection_fails_even_at_goal(self):
        for changes in (dict(starvation_count=1), dict(stop_reason='invalid_speed_profile')):
            with self.subTest(changes=changes):
                self.assertFalse(self.analyze(status=dict(self.status, **changes))['accepted'])

    def test_missing_command_or_axis_change_without_stop_is_rejected(self):
        for changes in (dict(sequence=4),
                        dict(start=dict(x=34., y=119.4998, z=2.79))):
            with self.subTest(changes=changes):
                packet = copy.deepcopy(self.command)
                packet.update(changes)
                result = self.analyze(commands=[dict(sequence=1, stop=True), packet])
                self.assertFalse(result['accepted'])
                self.assertTrue(result['profile_violations'])
