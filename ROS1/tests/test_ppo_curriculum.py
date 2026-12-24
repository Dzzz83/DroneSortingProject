"""Curriculum advancement must reject incomplete or unsafe evaluation evidence."""
import copy
import importlib.util
from pathlib import Path
import unittest

MODULE = Path(__file__).resolve().parents[2] / 'Training/ppo_avoidance/curriculum.py'
SPEC = importlib.util.spec_from_file_location('curriculum', MODULE)
curriculum = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(curriculum)


def evaluation(stage=1, seed=101, goals=98):
    return dict(stage=stage, seed=seed, model_sha256='model-a', episodes=[
        dict(episode=i, stage=stage, outcome='goal' if i < goals else 'timeout',
             seconds=40., waiting_seconds=1., rejections=0) for i in range(100)])


class CurriculumGateTests(unittest.TestCase):
    def test_all_six_threshold_boundaries(self):
        for stage, (_, target, cap) in enumerate(curriculum.STAGES, 1):
            self.assertGreater(cap, 0)
            goals = round(target * 100)
            self.assertTrue(curriculum.evaluation_passes(evaluation(stage, goals=goals), stage, 101))
            self.assertFalse(curriculum.evaluation_passes(evaluation(stage, goals=goals - 1), stage, 101))

    def test_contact_is_failure_even_above_success_target(self):
        report = evaluation(goals=99)
        report['episodes'][-1]['outcome'] = 'contact'
        self.assertFalse(curriculum.evaluation_passes(report, 1, 101))

    def test_complete_unique_stage_and_seed_are_required(self):
        report = evaluation()
        for mutation in ('missing', 'duplicate', 'stage', 'seed', 'episode_stage'):
            changed = copy.deepcopy(report)
            if mutation == 'missing':
                changed['episodes'].pop()
            elif mutation == 'duplicate':
                changed['episodes'][-1]['episode'] = 0
            elif mutation == 'stage':
                changed['stage'] = 2
            elif mutation == 'seed':
                changed['seed'] = 102
            else:
                changed['episodes'][-1]['stage'] = 2
            self.assertFalse(curriculum.evaluation_passes(changed, 1, 101), mutation)

    def test_metrics_must_be_present_finite_and_nonnegative(self):
        for key in ('seconds', 'waiting_seconds', 'rejections'):
            for invalid in (None, float('nan'), float('inf'), -1):
                report = evaluation()
                report['episodes'][0][key] = invalid
                self.assertFalse(curriculum.evaluation_passes(report, 1, 101))

    def test_both_seed_sets_must_pass_on_identical_weights(self):
        pair = [evaluation(seed=101), evaluation(seed=102)]
        self.assertTrue(curriculum.paired_evaluations_pass(pair, 1, [101, 102]))
        self.assertFalse(curriculum.paired_evaluations_pass(pair[:1], 1, [101, 102]))
        self.assertFalse(curriculum.paired_evaluations_pass(pair, 1, [101, 101]))
        pair[1]['model_sha256'] = 'model-b'
        self.assertFalse(curriculum.paired_evaluations_pass(pair, 1, [101, 102]))
        pair[1] = evaluation(seed=102, goals=97)
        self.assertFalse(curriculum.paired_evaluations_pass(pair, 1, [101, 102]))


if __name__ == '__main__':
    unittest.main()
