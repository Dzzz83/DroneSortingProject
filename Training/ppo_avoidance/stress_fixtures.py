"""Add seeded numerical fixtures covering both Move/Wait outcomes to captured inputs."""
import argparse
import json
from pathlib import Path
import numpy as np
from evaluate import onnx_policy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model')
    parser.add_argument('captured', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    captured = json.loads(args.captured.read_text())['samples']
    cnn = bool(captured[0]['grid'])
    rng = np.random.RandomState(17)
    # These are numerical interoperability cases, deliberately not physical scenes.
    # They exercise both logits even when a short-trained policy always waits/moves
    # on the captured layouts. Do not use them to assess policy quality or safety.
    vectors = rng.uniform(-1, 1, (128, 28 if cnn else 76)).astype(np.float32)
    observations = [vectors]
    if cnn:
        grid = rng.uniform(-1, 1, (128, 5, 64, 64)).astype(np.float32)
        grid[:, 2, 0, 0], grid[:, 3, 0, 0] = -.5, .75
        observations.append(grid)
    actions = onnx_policy(args.model, pilot=True)(observations)
    synthetic = []
    for choice in (0, 1):
        indices = np.flatnonzero(actions.discrete[:, 0] == choice)[:4]
        if not len(indices):
            raise ValueError('Seeded stress set did not exercise Move/Wait choice ' + str(choice))
        for index in indices:
            synthetic.append(dict(vector=vectors[index].tolist(),
                grid=[] if not cnn else grid[index].reshape(-1).tolist(),
                turn=float(actions.continuous[index, 0]), move=int(choice), source='synthetic'))
    result = dict(captured_samples=len(captured), synthetic_samples=len(synthetic), seed=17,
                  samples=captured + synthetic)
    args.output.write_text(json.dumps(result, separators=(',', ':'))+'\n')
    print('Saved',len(result['samples']),'fixtures including both branch outcomes')


if __name__ == '__main__':
    main()
