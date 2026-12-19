"""Summarize an independent physical warehouse trace; no movement authority."""
import argparse
import json
import math
from pathlib import Path

def analyze(path, steering=False):
    """steering: accept level diagonals (PPO); climbing or sinking diagonals still fail."""
    samples = [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    if not samples:
        raise ValueError('Empty physical trace')
    loaded = [s for s in samples if s['attached']]
    if not loaded:
        raise ValueError('No physical attachment observed')
    first = next((i for i, s in enumerate(samples) if s['attached']))
    active = samples[first:]
    positions = [tuple((s['position'][a] for a in 'xyz')) for s in active]
    segments = list(zip(positions, positions[1:]))
    final = json.loads(active[-1]['trajectory'])
    result = dict(samples=len(samples), duration_s=active[-1]['stamp'] - active[0]['stamp'], start=positions[0], end=positions[-1], distance_m=sum((math.dist(a, b) for a, b in segments)), contact_samples=sum((s['contact'] for s in active)), detached_samples=sum((not s['attached'] for s in active)), multi_axis_samples=sum((sum((abs(y - x) > 1e-05 for x, y in zip(a, b))) > 1 for a, b in segments)), climbing_diagonal_samples=sum(abs(b[2] - a[2]) > 1e-05 and math.dist(a[:2], b[:2]) > 1e-05 for a, b in segments), goal_error_m=math.dist(positions[-1], (34.0, 119.5, 2.8)), stopped=final['stopped'], queued_segments=final['queued_segments'])
    result['accepted'] = (
        result['contact_samples'] == 0 and result['detached_samples'] == 0
        and result['climbing_diagonal_samples' if steering else 'multi_axis_samples'] == 0
        and result['goal_error_m'] < .05
        and result['stopped'] and result['queued_segments'] == 0
    )
    return result

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--steering', action='store_true', help='allow level diagonals (algorithm:=ppo)')
    args = parser.parse_args()
    result = analyze(args.trace, args.steering)
    print(json.dumps(result, indent=2))
    return 0 if result['accepted'] else 1
if __name__ == '__main__':
    raise SystemExit(main())
