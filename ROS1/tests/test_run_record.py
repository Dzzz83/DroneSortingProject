"""Checkpoint 6 scalar run measurements, independent of ROS and Unity."""
import json
import math
from pathlib import Path
import tempfile
import unittest
import uuid

from analyze_run import build_record, classify, measure_motion


def sample(t, x, y=0., *, stopped=False, starvation=0):
    return dict(t=t, utc=100+t, position=(x, y, 0.), speed=0. if stopped else 1.,
                reason='requested_stop' if stopped else '', confirmed=stopped,
                starvation=starvation)


class MotionTests(unittest.TestCase):
    def test_excludes_startup_and_dwell_includes_one_stop_with_two_causes(self):
        samples = [sample(0, 0, stopped=True), sample(.1, 0, stopped=True), sample(.3, .2),
                   sample(.4, .2), sample(.5, .2), sample(.7, .2, .2, stopped=True),
                   sample(.9, .2, .2, stopped=True)]
        statuses = {100.3: dict(reason='occupancy_unavailable'), 100.5: dict(reason='waiting_for_queue')}
        issues = set()
        motion, graph, events = measure_motion(samples, (.2, .2, 0), statuses, issues)
        self.assertFalse(issues)
        self.assertAlmostEqual(motion['startup_s'], .1)
        self.assertAlmostEqual(motion['verification_dwell_s'], .2)
        self.assertAlmostEqual(motion['distance_m'], .4)
        self.assertAlmostEqual(motion['average_speed_m_s'], .4/.6)
        self.assertEqual(motion['heading_change_deg'], 90)
        self.assertEqual(motion['significant_turns'], 1)
        self.assertEqual(motion['stops'], 1)
        self.assertAlmostEqual(motion['stationary_s'], .2)
        self.assertEqual([e['reason'] for e in events], ['sensing', 'unknown'])
        self.assertNotIn('position', graph[-1])

    def test_wraps_across_negative_180_and_counts_starvation_once(self):
        y = math.tan(math.radians(1)) * .1
        samples = [sample(0, 0), sample(.1, -.1, y, starvation=1),
                   sample(.2, -.2, stopped=True, starvation=1)]
        motion, _, events = measure_motion(samples, (-.2, 0, 0), {}, set())
        self.assertAlmostEqual(motion['heading_change_deg'], 2.)
        self.assertEqual(motion['significant_turns'], 0)
        self.assertEqual(len(events), 1)

    def test_missing_and_zero_duration_never_infer_speed(self):
        for samples in ([], [sample(0, 0)], [sample(0, 0), sample(0, .1)],
                        [sample(0, 0), sample(1, .4, stopped=True)]):
            issues = set()
            motion, _, _ = measure_motion(samples, (1, 0, 0), {}, issues)
            self.assertTrue(issues)
            self.assertIsNone(motion.get('average_speed_m_s'))
            self.assertFalse(motion.get('distance_m'))


class RecordTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.run_id = str(uuid.uuid4())
        (self.folder / 'configuration.json').write_text(json.dumps(
            dict(run_id=self.run_id, algorithm='astar', speed=1.)))

    def test_missing_and_mixed_epoch_attempts_stay_incomplete(self):
        record = build_record(self.folder)
        self.assertEqual(record['run_id'], self.run_id)
        self.assertEqual(record['counts']['incomplete'], 1)
        self.assertIsNone(record['detached'])
        self.assertIsNone(record['clearance_m'])
        rows = [dict(kind='course', data=dict(unity_session_id='one', reset_sequence=i,
                     stamp_utc_s=100., package_attached=True, collision_observed=False)) for i in (0, 0, 1)]
        (self.folder / 'observations.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        record = build_record(self.folder)
        self.assertIn('session_or_reset_changed', record['coverage']['issues'])
        self.assertEqual(record['coverage']['course_samples'], 1)
        self.assertEqual(record['outcome'], 'incomplete')
        self.assertIsNone(record['efficiency'])

    def test_verified_arrival_uses_observed_motion_and_ignores_duplicates(self):
        goal = [34., 119.5, 2.8]
        identity = dict(unity_session_id='one', reset_sequence=1)
        rows, physical = [], []
        for i in range(24):
            t = i / 10
            position = [34., 119.3 + min(i, 2) / 10, 2.8]
            trajectory = dict(session='one', reset_sequence=1, simulation_time=t, stamp_ms=100000+i*100,
                              stopped=i != 1, queued_segments=int(i == 1), actual_speed=float(i == 1),
                              stop_reason='' if i == 1 else 'requested_stop', starvation_count=0,
                              position=position)
            rows.append(dict(kind='trajectory', data=trajectory))
            rows.append(dict(kind='course', data=dict(identity, stamp_utc_s=100+t,
                                                       package_attached=True, collision_observed=False)))
            physical.append(dict(stamp=100+t, attached=True, contact=False, trajectory=json.dumps(trajectory),
                                 position=dict(zip('xyz', position))))
        rows.append(dict(kind='navigation', data=dict(
            run=dict(identity, producer_session_id='controller'), stamp=102., goal=goal,
            state='ARRIVED', reason='ARRIVED', planning_metrics=dict(calls=0))))
        (self.folder / 'observations.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows * 2))
        (self.folder / 'physical.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in physical))
        (self.folder / 'result.txt').write_text('ARRIVED')
        record = build_record(self.folder)
        self.assertEqual(record['outcome'], 'accepted')
        self.assertAlmostEqual(record['efficiency'], 1.)
        self.assertAlmostEqual(record['motion']['average_speed_m_s'], 1.)
        self.assertEqual(record['coverage']['trajectory_samples'], 24)
        self.assertEqual(len(record['events']), 3)

    def test_terminal_causes_and_incomplete_arrivals_are_exclusive(self):
        arrived = dict(state='ARRIVED')
        physical = dict(accepted=True)
        self.assertEqual(classify(arrived, physical, False, False, set(), 'ARRIVED')[0], 'accepted')
        self.assertEqual(classify(arrived, physical, False, False, {'gap'}, 'ARRIVED')[0], 'incomplete')
        self.assertEqual(classify(arrived, physical, True, False, set(), 'ARRIVED'), ('failed', 'contact'))
        self.assertEqual(classify({}, None, False, True, set(), ''), ('failed', 'detachment'))
        self.assertEqual(classify({}, None, False, False, set(), 'TIMEOUT'), ('timeout', 'timeout'))
        failed = dict(state='FAILED', reason='ppo_no_progress')
        self.assertEqual(classify(failed, None, False, False, set(), ''), ('failed', 'ppo_no_progress'))
