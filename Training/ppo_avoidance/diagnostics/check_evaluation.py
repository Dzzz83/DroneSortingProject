"""Validate completed one-arena evaluation CSV rows; retain unscored shutdown tail."""
import argparse
import csv
import json
import math
from pathlib import Path


def check(evaluation, launch, reference=None):
    report = json.loads((evaluation / 'evaluation.json').read_text())
    rows = list(csv.DictReader((launch / 'decisions.csv').open()))
    expected = {e['episode']: e for e in report['episodes']}
    scored = [r for r in rows if int(r['episode']) in expected]
    if not expected or len(scored) != sum(e['decisions'] for e in expected.values()):
        raise ValueError('Missing or duplicate scored decision rows')
    for number, episode in expected.items():
        group = [r for r in scored if int(r['episode']) == number]
        if [int(r['decision']) for r in group] != list(range(episode['decisions'])):
            raise ValueError('Decision order mismatch')
        if any(int(r['arena']) != 0 or int(r['stage']) != report['stage'] for r in group):
            raise ValueError('Wrong arena/stage identity')
        if group[-1]['outcome'].lower() != episode['outcome'] or any(r['outcome'] for r in group[:-1]):
            raise ValueError('Terminal outcome mismatch')
        if sum(int(r['rejected']) for r in group) != episode['rejections']:
            raise ValueError('Rejected tick mismatch')
        for key in ('Time', 'Progress', 'Rejection', 'Loop', 'Terminal'):
            if abs(sum(float(r[key.lower()]) for r in group) - episode['reward_components'][key]) > 1e-5:
                raise ValueError('Reward component mismatch')
        for row in group:
            if not all(math.isfinite(float(row[key])) for key in ('start_x', 'start_z', 'goal_x', 'goal_z', 'speed', 'x', 'z', 'route', 'elapsed', 'displacement')):
                raise ValueError('Nonfinite physical record')
            if not .3 - 1e-6 <= float(row['speed']) <= 2. + 1e-6:
                raise ValueError('Invalid measured episode speed')
            if float(row['displacement']) < 0 or (int(row['move']) == 0 and float(row['displacement']) > 1e-6):
                raise ValueError('Displacement inconsistent with Move/Wait')
    if reference:
        previous = {e['episode']: e for e in json.loads(reference.read_text())['episodes']}
        for number, episode in expected.items():
            if episode['action_observation_sha256'] != previous[number]['action_observation_sha256']:
                raise ValueError('Historical action/observation digest differs')
    return dict(evaluator_records=True, episodes=len(expected), decisions=len(scored),
                trailing_unscored_rows=len(rows) - len(scored), historical_match=bool(reference))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evaluation', type=Path)
    parser.add_argument('launch', type=Path)
    parser.add_argument('--reference', type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.evaluation, args.launch, args.reference)))
