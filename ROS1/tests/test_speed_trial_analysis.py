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

    def test_constant_speed_uses_simulation_time_and_rejects_wrong_commands_or_drains(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            (folder / 'configuration.json').write_text(json.dumps(dict(speed=.6, motion_profile='constant')))
            (folder / 'result.txt').write_text('ARRIVED')
            navigation = dict(position=[34., 119., 2.8], state='NAVIGATING', speed_ceiling=.6,
                              reason='waiting_for_queue', planning_metrics=dict(calls=1))
            command = dict(sequence=2, speed=.6, start=dict(x=34., y=119.476, z=2.8),
                           end=dict(x=34., y=119.5, z=2.8))
            for speed, drains, elapsed, accepted in ((.6, 0, .04, True), (.5, 0, .04, False),
                                                      (.6, 1, .04, False), (.6, 0, .02, False)):
                with self.subTest(speed=speed, drains=drains, elapsed=elapsed):
                    rows = [dict(kind='navigation', data=navigation),
                            dict(kind='command', data=dict(sequence=1, stop=True)),
                            dict(kind='command', data=dict(command, speed=speed))]
                    (folder / 'observations.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
                    trace = []
                    for stamp, sim, distance, moving in ((0., 0., 0., True), (.2, elapsed, .024, False),
                                                         (2.2, elapsed + 2., .024, False)):
                        status = dict(stopped=not moving, queued_segments=int(moving),
                                      stop_reason='' if moving else 'requested_stop',
                                      actual_speed=.6 if moving else 0., starvation_count=drains,
                                      simulation_time=sim, applied_distance=distance)
                        trace.append(dict(stamp=stamp, attached=True, contact=False,
                                          position=command['start' if moving else 'end'],
                                          trajectory=json.dumps(status)))
                    (folder / 'physical.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in trace))
                    result = analyze_speed_trial(folder)
                    self.assertEqual(result['accepted'], accepted)
                    self.assertEqual(result['status_samples'], {'waiting_for_queue': 1})

            navigation['motion_profile'] = 'dynamic'
            (folder / 'configuration.json').write_text(json.dumps(dict(speed=.6, motion_profile='dynamic')))
            for speed, dynamic, elapsed, accepted in ((.4, True, .06, True), (.7, True, .06, False),
                                                       (.4, False, .06, False), (.4, True, .02, False)):
                rows[-1]['data'] = dict(command, speed=speed, dynamic=dynamic)
                (folder / 'observations.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
                for index, item in enumerate(trace):
                    sample = json.loads(item['trajectory'])
                    sample.update(simulation_time=(0., elapsed, elapsed + 2.)[index],
                                  actual_speed=.4 if index == 0 else 0., starvation_count=0)
                    item['trajectory'] = json.dumps(sample)
                (folder / 'physical.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in trace))
                self.assertEqual(analyze_speed_trial(folder)['accepted'], accepted)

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
