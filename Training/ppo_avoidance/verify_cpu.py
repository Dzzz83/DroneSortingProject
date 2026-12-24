"""Replay evaluator/Unity fixtures in ROS's CPU ONNX environment, without a trainer."""
import argparse
import json
from pathlib import Path
import sys
import time
import numpy as np
import onnxruntime

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ROS1/package/python'))
from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    policy = PilotPolicy(args.model)
    samples = json.loads(args.fixtures.read_text())['samples']
    if not samples:
        raise ValueError('No parity fixtures')
    for sample in samples:
        observations = [np.asarray(sample['vector'], dtype=np.float32)[None]]
        if sample['grid']:
            grid = np.asarray(sample['grid'], dtype=np.float32).reshape(1, 5, policy.side, policy.side)
            observations.append(grid)
            if policy.side == 64:
                assert grid[0, 2, 0, 0] == -.5 and grid[0, 3, 0, 0] == .75
        turn, move = policy(observations)
        np.testing.assert_allclose(turn[0, 0], sample['turn'], rtol=0, atol=1e-6)
        assert move[0, 0] == sample['move']
    for _ in range(20):
        policy(observations)
    timings = []
    for _ in range(200):
        start = time.perf_counter()
        policy(observations)
        timings.append((time.perf_counter() - start) * 1000)
    result = dict(samples=len(samples), actions_match=True, onnxruntime=onnxruntime.__version__,
        numpy=np.__version__, move_choices=sorted({sample['move'] for sample in samples}),
        inputs=[dict(name=value.name, shape=value.shape, dtype=value.type) for value in policy.inputs],
        median_inference_ms=float(np.median(timings)), p99_inference_ms=float(np.percentile(timings, 99)))
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
