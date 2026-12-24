"""Completed evaluation rows are distinct from unscored shutdown tails."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

from check_evaluation import check


class EvaluationTests(unittest.TestCase):
    def test_tail_is_retained_but_missing_or_reordered_scored_rows_fail(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            report = dict(stage=1, episodes=[dict(episode=0, decisions=2, outcome='goal', rejections=1,
                reward_components=dict(Time=-.002, Progress=.1, Rejection=-.001, Loop=0., Terminal=2.))])
            (root / 'evaluation.json').write_text(json.dumps(report))
            row = dict(arena=0, stage=1, episode=0, decision=0, outcome='', rejected=1,
                time=-.001, progress=.1, rejection=-.001, loop=0., terminal=0.,
                start_x=0., start_z=0., goal_x=10., goal_z=0., speed=1.,
                x=.1, z=0., route=9.9, elapsed=.1, displacement=.1, move=1)
            final = dict(row, decision=1, outcome='Goal', rejected=0, progress=0., rejection=0., terminal=2.)
            tail = dict(row, episode=1)
            def write(rows):
                with (root / 'decisions.csv').open('w') as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                    writer.writerows(rows)
            write([row, final, tail])
            self.assertEqual(check(root, root)['trailing_unscored_rows'], 1)
            write([final, row, tail])
            with self.assertRaisesRegex(ValueError, 'order'):
                check(root, root)
            write([row, tail])
            with self.assertRaisesRegex(ValueError, 'Missing'):
                check(root, root)


if __name__ == '__main__':
    unittest.main()
