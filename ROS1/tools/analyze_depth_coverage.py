#!/usr/bin/env python3
"""Replay the loaded Unity sensing fixture offline; never commands movement."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import time

import numpy as np
import yaml

from drone_sorting.mapping.depth_map import DepthObservation, LocalDepthMap, MapSettings
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.mapping.clearance import ObservedClearance


def vector(data, fields):
    return tuple(data[key] for key in fields)


def analyze(folder, config, pose_index=None, sparse_evidence=False):
    settings = MapSettings(**{key: config[key] for key in MapSettings.__dataclass_fields__ if key in config})
    # The autonomous launch enables declared no-hit rays.
    settings = MapSettings(**{**vars(settings), 'clear_range_evidence': True})
    groups = defaultdict(list)
    for path in sorted(folder.glob('frame-*.json')):
        metadata = json.loads(path.read_text())
        if pose_index is not None and metadata['pose_index'] != pose_index:
            continue
        groups[(metadata['pose_index'], metadata['mode'])].append((path, metadata))
    summaries = []
    for (pose_index, mode), frames in sorted(groups.items()):
        local = LocalDepthMap(settings)
        planner = LocalPlanner(local, VehicleEnvelope(*config['planner_carried_envelope']))
        integration, evidence_times, clearance_times = [], [], []
        coverage = []
        for number, (path, data) in enumerate(frames):
            stamp = data['seconds']+data['nanoseconds']/1e9
            depth = np.fromfile(path.with_suffix('.depth.f32'), dtype='<f4').reshape(240, 320)
            root = vector(data['root_position_ros'], 'xyz')
            observation = DepthObservation(stamp, depth, tuple(data['intrinsics']),
                vector(data['camera_position_ros'], 'xyz'), vector(data['optical_rotation_ros'], 'xyzw'), root)
            if not data['package_attached']:
                raise ValueError('Fixture did not retain the real package')
            attached = tuple(value+root[index//2] for index, value in enumerate(config['carried_package_box']))
            started = time.perf_counter()
            local.integrate(observation, stamp, attached_bounds=attached)
            integration.append((time.perf_counter()-started)*1000)
            started = time.perf_counter()
            evidence = local.evidence(stamp) if sparse_evidence else local.grid_evidence(stamp)
            evidence_times.append((time.perf_counter()-started)*1000)
            started = time.perf_counter()
            clearance = ObservedClearance(local, planner.envelope, evidence)
            is_free = clearance.volume_free(root)
            clearance_times.append((time.perf_counter()-started)*1000)
            if number%24 == 23:
                diagnostics = planner.clearance_diagnostics(root, stamp, evidence=evidence)
                coverage.append(dict(frames=number+1, is_free=is_free, unknown=diagnostics['unknown'],
                    occupied=diagnostics['occupied'], failed_samples=diagnostics['failed_samples']))
        summaries.append(dict(pose_index=pose_index, mode=mode, frames=len(frames), coverage=coverage,
            evidence_format='sparse' if sparse_evidence else 'grid',
            integration_mean_ms=float(np.mean(integration)), integration_p95_ms=float(np.percentile(integration,95)),
            evidence_mean_ms=float(np.mean(evidence_times)), clearance_mean_ms=float(np.mean(clearance_times))))
    if not summaries:
        raise ValueError('No loaded sensing fixture frames')
    return summaries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--pose-index', type=int)
    parser.add_argument('--sparse-evidence', action='store_true', help='Compare the previous dictionary snapshot path')
    args = parser.parse_args()
    summary = analyze(args.input, yaml.safe_load(args.config.read_text()), args.pose_index, args.sparse_evidence)
    args.output.write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps([{**{key: value for key, value in item.items() if key != 'coverage'},
        'coverage': [{key: value for key, value in cycle.items() if key != 'failed_samples'}
                      for cycle in item['coverage']]} for item in summary], indent=2))


if __name__ == '__main__':
    main()
