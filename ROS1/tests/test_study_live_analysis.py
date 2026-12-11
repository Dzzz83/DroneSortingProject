"""Live timing reports must retain failed, missing and never-ready observations."""
import copy
import unittest

from analyze_study_live import summarize


class StudyLiveAnalysisTests(unittest.TestCase):
    def fixture(self):
        config = dict(id='test', sources=[dict(id='camera', required=True), dict(id='range', required=True)])
        records = [dict(source=name, sequence=index, acquired_utc_s=10.+index, session='run',
                        reset_sequence=0, loaded=True, configuration='test')
                   for index in range(11) for name in ('camera', 'range')]
        samples = [self.sample(10.1+index, index) for index in range(11)]
        return config, records, samples

    def sample(self, published, sequence, ready=True):
        acquired = 10.+sequence
        return dict(received_utc_s=published+.001, status=dict(
            schema_version=1, session='run', published_utc_s=published, capture_ready=ready,
            setup_fault=False, rejected=0, motion_admitted=False, processing_sweep_ms=50.,
            metadata_received=2*(sequence+1), images_received=2*(sequence+1),
            oldest_required_acquired_utc_s=acquired if ready else None,
            maximum_required_age_s=published-acquired if ready else None,
            integrated={name: dict(sequence=sequence, acquired_utc_s=acquired) for name in ('camera', 'range')}))

    def test_fresh_window_and_observed_shutdown_are_separate(self):
        config, records, samples = self.fixture()
        samples.append(self.sample(21., 10, ready=False))
        result = summarize(config, records, samples)
        self.assertTrue(result['observed_publication_freshness_passed'])
        self.assertEqual(result['publication_samples'], 5)
        self.assertAlmostEqual(result['maximum_publication_age_s'], .1)
        self.assertTrue(result['source_loss_all_unready'])
        self.assertEqual(result['source_loss_samples'], 1)
        self.assertEqual(result['metadata_received'], 22)
        self.assertEqual(result['images_received'], 22)
        self.assertEqual(result['observed_integrated_sequences'], dict(camera=11, range=11))

    def test_never_ready_still_reports_failed_ages(self):
        config, records, _ = self.fixture()
        samples = [self.sample(10.8+i, i, ready=False) for i in range(11)]
        result = summarize(config, records, samples)
        self.assertFalse(result['ever_ready'])
        self.assertFalse(result['observed_publication_freshness_passed'])
        self.assertEqual(result['publication_samples'], 5)
        self.assertEqual(result['unready_samples'], 5)
        self.assertAlmostEqual(result['maximum_publication_age_s'], .8)

    def test_missing_required_head_and_short_window_cannot_pass(self):
        config, records, samples = self.fixture()
        samples[7]['status']['capture_ready'] = False
        del samples[7]['status']['integrated']['range']
        result = summarize(config, records, samples)
        self.assertEqual(result['missing_required_samples'], 1)
        self.assertFalse(result['observed_publication_freshness_passed'])
        self.assertFalse(summarize(config, records[:4], samples[:2])['observed_publication_freshness_passed'])

    def test_wrong_session_does_not_supply_readiness(self):
        config, records, samples = self.fixture()
        for sample in samples:
            sample['status']['session'] = 'other'
        with self.assertRaisesRegex(ValueError, 'No statuses'):
            summarize(config, records, samples)

    def test_rejects_forged_readiness_capture_stamp_and_bad_clocks(self):
        config, records, samples = self.fixture()
        changes = [lambda s: s['status'].update(maximum_required_age_s=0),
                   lambda s: s['status']['integrated']['camera'].update(acquired_utc_s=14.9),
                   lambda s: s.update(received_utc_s=14.),
                   lambda s: s['status'].update(processing_sweep_ms=float('nan')),
                   lambda s: s['status'].update(motion_admitted=True)]
        for change in changes:
            altered = copy.deepcopy(samples)
            change(altered[5])
            with self.subTest(change=change), self.assertRaises(ValueError):
                summarize(config, records, altered)

    def test_rejections_fail_report_even_with_fresh_ready_ages(self):
        config, records, samples = self.fixture()
        samples[-1]['status']['rejected'] = 1
        self.assertFalse(summarize(config, records, samples)['observed_publication_freshness_passed'])

    def test_mixed_reset_and_duplicate_capture_cannot_supply_stamp_identity(self):
        config, records, samples = self.fixture()
        changed = copy.deepcopy(records)
        changed[4]['reset_sequence'] = 1
        for captures in (changed, records[:4]+[records[2]]+records[4:]):
            with self.subTest(captures=captures), self.assertRaises(ValueError):
                summarize(config, captures, samples)

    def test_declared_window_is_retained_and_cannot_change_mid_run(self):
        config, records, samples = self.fixture()
        settings = dict(resolution_m=.1, radius_m=4., vertical_radius_m=3.)
        for sample in samples:
            sample['status']['map_settings'] = settings
        self.assertEqual(summarize(config, records, samples)['map_settings'], settings)
        changed = copy.deepcopy(samples)
        changed[-1]['status']['map_settings'] = dict(settings, radius_m=8.)
        with self.assertRaisesRegex(ValueError, 'settings changed'):
            summarize(config, records, changed)
        for value in (0, float('nan')):
            settings['radius_m'] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                summarize(config, records, samples)
        settings.update(radius_m=4., ray_traversal='unverified')
        with self.assertRaisesRegex(ValueError, 'backend'):
            summarize(config, records, samples)

    def test_truncated_healthy_prefix_cannot_pass(self):
        configuration, records, samples = self.fixture()
        result = summarize(configuration, records, samples[:-2])
        self.assertGreater(result["publication_samples"], 0)
        self.assertFalse(result["observer_window_covered"])
        self.assertFalse(result["observed_publication_freshness_passed"])
