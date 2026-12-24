"""Audit transferred parent and reserved panels; CPU checks only, no learning."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import run_curriculum as runner
from transfer import verify

STATIC_HOLDOUT = [6101, 6102]
FINAL_HOLDOUT = [7101, 7102]


def audit(bundle):
    proof = verify(bundle)
    seen = set()
    for path in (bundle / 'experiment').rglob('evaluation.json'):
        seen.add(json.loads(path.read_text())['seed'])
    panels = STATIC_HOLDOUT + FINAL_HOLDOUT
    if seen.intersection(panels):
        raise ValueError('Reserved seed was already evaluated')
    # Conservative bound: an episode consumes at least one decision. Cover up
    # to one million episodes per seed for all historical seeds 17..22, both
    # benchmark arena indices. This is a seed-space audit, not a holdout trial.
    for panel in panels:
        for episode in range(100):
            selected = (panel * 1000003 + episode) % 2**32
            for training in range(17, 23):
                for arena in (0, 1):
                    base = (training * 1000003 + arena * 10007) % 2**32
                    if (selected - base) % 2**32 < 1000000:
                        raise ValueError('Reserved panel overlaps bounded training seed space')
    parent = bundle / 'experiment/attempt-001-stage-1'
    if runner.checkpoint_step(parent / 'checkpoint.pt') != 200019:
        raise ValueError('Parent has wrong global step')
    return dict(parent_step=200019, holdout_audit=True, static_holdout=STATIC_HOLDOUT,
                final_holdout=FINAL_HOLDOUT, prior_evaluation_seeds=sorted(seen),
                training_seed_bound='17..22, arenas 0/1, first 1000000 episodes',
                holdout_results_exposed=False, transfer_verified=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.bundle.resolve())
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
