"""Independent report gates must not trust a controller's success flag alone."""
import json
from pathlib import Path
import tempfile
import unittest

from analyze_front_trial_results import analyze_trial


class FrontTrialResultTests(unittest.TestCase):
    def make_trial(self, root, expected_loaded=True, observed_loaded=True, survey_clear=True):
        directory=root/'trial'
        directory.mkdir()
        (directory/'summary.json').write_text(json.dumps(dict(passed=True,reason='destination_reached',
            distance=22,elapsed=10,destination=[1000,1022,3])))
        (directory/'configuration.txt').write_text('layout=nose loaded='+str(expected_loaded))
        (directory/'controller-progress.jsonl').write_text('{"mode":"move"}\n{"mode":"finish"}\n')
        (directory/'executor-complete').write_text('Observer contact: False')
        for index,y in enumerate((1000,1022)):
            folder=directory/str(index).zfill(5)
            folder.mkdir()
            (folder/'observation.json').write_text(json.dumps(dict(root=dict(x=1000,y=y,z=3),
                loaded=observed_loaded,initial_survey_clear=survey_clear,contact=False)))
        return directory/'summary.json'

    def test_valid_loaded_arrival_passes_independent_checks(self):
        with tempfile.TemporaryDirectory() as folder:
            result=analyze_trial(self.make_trial(Path(folder)))
            self.assertTrue(result['passed'])
            self.assertTrue(result['attachment_retained'])

    def test_configured_load_cannot_be_inferred_from_incorrect_observations(self):
        for expected,observed in ((True,False),(False,True)):
            with self.subTest(expected=expected), tempfile.TemporaryDirectory() as folder:
                result=analyze_trial(self.make_trial(Path(folder),expected,observed))
                self.assertFalse(result['passed'])
                self.assertFalse(result['load_matches_configuration'])

    def test_arrival_without_valid_starting_survey_does_not_pass(self):
        with tempfile.TemporaryDirectory() as folder:
            result=analyze_trial(self.make_trial(Path(folder),survey_clear=False))
            self.assertFalse(result['passed'])

    def test_collision_veto_invalidates_arrival_even_without_applied_contact(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            path=self.make_trial(root)
            (root/'trial-unity.log').write_text('Observer detected contact: wall')
            result=analyze_trial(path)
            self.assertFalse(result['passed'])
            self.assertTrue(result['contact_veto'])

    def test_missing_observations_cannot_establish_retained_attachment(self):
        with tempfile.TemporaryDirectory() as folder:
            path=self.make_trial(Path(folder))
            for observation in path.parent.glob('[0-9]*/observation.json'):
                observation.unlink()
            result=analyze_trial(path)
            self.assertFalse(result['passed'])
            self.assertFalse(result['attachment_retained'])
            self.assertFalse(result['physical_contact_free'])
