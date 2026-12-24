"""Compare Unity collider fixtures with ROS decoding/projection and record CPU cost.

Run in sourced Noetic with the repository package on PYTHONPATH. Unity fixtures
come from SharedSensingVerification.Run; this tool never publishes movement.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from drone_sorting.mapping.local_planner import VehicleEnvelope
from drone_sorting.mapping.occupancy import OccupancyMap
from drone_sorting.mapping.occupancy_projection import project_loaded_grid


def verify(fixtures, model=None, actions=None):
    policy = None
    if model is not None:
        from drone_sorting.mapping.ppo_pilot_policy import PilotPolicy
        policy = PilotPolicy(model)
        if not policy.cnn:
            raise ValueError('Shared sensing CPU checks require a CNN model')
    results = []
    for fixture in fixtures['fixtures']:
        data = fixture['snapshot']
        side = data['shape'][0]
        expected = np.array(fixture['channels'], dtype=np.float32).reshape(5, side, side)
        envelope = VehicleEnvelope(*fixture['envelope'])
        decode_times, projection_times = [], []
        for _ in range(20):
            local = OccupancyMap()
            started = time.perf_counter()
            local.ingest(data, data['stamp'])
            decoded = time.perf_counter()
            actual = project_loaded_grid(local.current, fixture['altitude'], envelope)
            finished = time.perf_counter()
            decode_times.append((decoded - started) * 1000)
            projection_times.append((finished - decoded) * 1000)
        if not np.array_equal(expected, actual):
            mismatch = np.argwhere(expected != actual)
            raise ValueError('{}: {} mismatches, first {}'.format(fixture['name'], len(mismatch), mismatch[:5]))
        result = dict(name=fixture['name'], side=side, matched=True,
                            unity_capture_ms=fixture['capture_ms'], unity_serialize_ms=fixture['serialize_ms'],
                            unity_reference_capture_ms=fixture.get('reference_capture_ms'),
                            json_bytes=fixture['json_bytes'],
                            ros_decode_p99_ms=float(np.percentile(decode_times, 99)),
                            ros_projection_p99_ms=float(np.percentile(projection_times, 99)))
        if policy is not None and side == policy.side:
            vector = np.zeros((1, 28), dtype=np.float32)
            vector[0, 1:4] = (1., .5, 1.)  # goal cos, scaled distance, ROS heading X
            vector[0, 5] = (.6 - .3) / 1.7
            observations = [vector, actual[None]]
            for _ in range(20):
                policy(observations)
            times = []
            for _ in range(200):
                started = time.perf_counter()
                policy(observations)
                times.append((time.perf_counter() - started) * 1000)
            result['cpu_inference_p99_ms'] = float(np.percentile(times, 99))
            if actions is not None:
                turn, move = policy(observations)
                actions.append(dict(vector=vector[0].tolist(), grid=actual.reshape(-1).tolist(),
                                    turn=float(turn[0, 0]), move=int(move[0, 0]),
                                    source=fixture['name'] + '; synthetic navigation vector'))
        results.append(result)
    return dict(fixtures=results,
                model_sha256=None if model is None else hashlib.sha256(model.read_bytes()).hexdigest(),
                limitations='Fixed-scene CPU samples; inference excludes sensing/planning. No physical acceptance.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--model', type=Path, help='Optionally time the matching 48/64-cell hybrid CPU adapter')
    parser.add_argument('--actions-output', type=Path, help='Optional fixtures for Unity PilotParity.Run')
    args = parser.parse_args()
    if args.actions_output and not args.model:
        parser.error('--actions-output requires --model')
    actions = []
    report = verify(json.loads(args.fixtures.read_text()), args.model, actions)
    if args.actions_output:
        args.actions_output.write_text(json.dumps(dict(samples=actions)) + '\n')
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print('Shared sensing parity passed: {} fixtures'.format(len(report['fixtures'])))


if __name__ == '__main__':
    main()
