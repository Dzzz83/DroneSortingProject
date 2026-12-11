"""Timing summaries retain health holds and never confuse boxes with recognition."""
import copy
import unittest

from analyze_study_detection import summarize


class StudyDetectionAnalysisTests(unittest.TestCase):
    def fixture(self):
        configuration = dict(id='test', sources=[dict(id='camera', width=8, height=4)])
        records = [dict(source='camera', sequence=index, rgb_encoding='rgb8', acquired_utc_s=10.+index,
                        session='run', reset_sequence=0, loaded=False) for index in range(11)]
        samples = []
        for record in records:
            published = record['acquired_utc_s']+.1
            samples.append(dict(received_utc_s=published+.001, detection=dict(
                schema_version=1, configuration='test', source='camera', session='run', reset_sequence=0, loaded=False,
                motion_admitted=False, state='PROCESSED', rejected=0, setup_fault=False, rgb_received=record['sequence']+1,
                published_utc_s=published, acquired_utc_s=record['acquired_utc_s'], sequence=record['sequence'],
                observation_age_s=.1, processing_ms=50., detections=[])))
        return configuration, records, samples

    def test_fresh_inference_and_source_shutdown_are_separate_from_recognition(self):
        configuration, records, samples = self.fixture()
        loss = dict(samples[-1]['detection'], state='UNAVAILABLE', published_utc_s=21., observation_age_s=1.)
        samples.append(dict(received_utc_s=21.001, detection=loss))
        result = summarize(configuration, records, samples)
        self.assertTrue(result['observed_inference_freshness_passed'])
        self.assertEqual(result['processed_frames_with_boxes'], 0)
        self.assertTrue(result['source_loss_all_unready'])
        self.assertEqual(result['publication_samples'], 5)

    def test_brief_health_hold_fails_even_when_every_completed_inference_is_fresh(self):
        configuration, records, samples = self.fixture()
        held = dict(samples[6]['detection'], state='UNAVAILABLE', published_utc_s=16.2, observation_age_s=.2)
        samples.insert(7, dict(received_utc_s=16.201, detection=held))
        result = summarize(configuration, records, samples)
        self.assertEqual(result['unready_samples'], 1)
        self.assertFalse(result['observed_inference_freshness_passed'])
        self.assertLess(result['maximum_publication_age_s'], .5)

    def test_never_processed_empty_window_and_wrong_capture_cannot_pass(self):
        configuration, records, samples = self.fixture()
        for sample in samples:
            sample['detection']['state'] = 'UNAVAILABLE'
        result = summarize(configuration, records, samples)
        self.assertFalse(result['ever_processed'])
        self.assertFalse(result['observed_inference_freshness_passed'])
        self.assertFalse(summarize(configuration, records[:2], samples[:2])['observed_inference_freshness_passed'])
        samples[7]['detection']['acquired_utc_s'] = 16.9
        with self.assertRaisesRegex(ValueError, 'retained acquisition'):
            summarize(configuration, records, samples)

    def test_false_processed_age_and_stale_retained_boxes_are_rejected(self):
        configuration, records, samples = self.fixture()
        for change in (dict(observation_age_s=0), dict(state='UNAVAILABLE', detections=[dict(xyxy=[0, 0, 1, 1], confidence=.5)]),
                       dict(setup_fault=True), dict(motion_admitted=True)):
            altered = copy.deepcopy(samples)
            altered[7]['detection'].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                summarize(configuration, records, altered)

    def test_truncated_healthy_prefix_cannot_pass(self):
        configuration, records, samples = self.fixture()
        result = summarize(configuration, records, samples[:-2])
        self.assertGreater(result["publication_samples"], 0)
        self.assertFalse(result["observer_window_covered"])
        self.assertFalse(result["observed_inference_freshness_passed"])
