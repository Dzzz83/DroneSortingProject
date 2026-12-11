#!/usr/bin/env python3
"""Evaluator-only phase regions: sampled visibility and unknown space, never intent."""
import argparse
import bisect
import itertools
import json
import math
from pathlib import Path

import numpy as np

from analyze_study_capture import read_completed_capture, verify_physical_trace
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.observations import vector
from drone_sorting.mapping.study_capture import CaptureReadiness


def target_bounds(target):
    low, high = np.array(vector(target['minimum_ros'])), np.array(vector(target['maximum_ros']))
    if (not np.isfinite(low).all() or not np.isfinite(high).all() or (low >= high).any()
            or target['kind'] not in ('volume', 'self_surface', 'external_surface')):
        raise ValueError('Invalid evaluator target bounds/kind')
    return low, high


def sampled_visibility(observation, target):
    """Count only actual rays/endpoints. A box hit is not object recognition/coverage."""
    low, high = target_bounds(target)
    # Collider/renderer surfaces can differ slightly. Use the same declared
    # 2 cm diagnostic tolerance for endpoint and segment counts.
    low, high = low-.02, high+.02
    inside = ((observation.points >= low) & (observation.points <= high)).all(axis=1)
    surface = inside & ~observation.clear_range
    direction = observation.points-observation.position
    entry, exit = np.zeros(len(direction)), np.ones(len(direction))
    for axis in range(3):
        parallel = np.abs(direction[:, axis]) < 1e-12
        near, far = np.full(len(direction), -np.inf), np.full(len(direction), np.inf)
        np.divide(low[axis]-observation.position[axis], direction[:, axis], out=near, where=~parallel)
        np.divide(high[axis]-observation.position[axis], direction[:, axis], out=far, where=~parallel)
        entry = np.maximum(entry, np.minimum(near, far))
        exit = np.minimum(exit, np.maximum(near, far))
        if not low[axis] <= observation.position[axis] <= high[axis]:
            exit[parallel] = -np.inf
    return dict(sampled_segments_crossing=int(np.count_nonzero(entry <= exit)),
                external_surface_endpoints=int(np.count_nonzero(surface & observation.hits)),
                self_surface_endpoints=int(np.count_nonzero(surface & ~observation.hits)))


def region_evidence(target, evidence, resolution):
    low, high = target_bounds(target)
    minimum, maximum = np.floor(low/resolution).astype(int), np.floor(high/resolution).astype(int)
    if math.prod(int(b-a+1) for a, b in zip(minimum, maximum)) > 250000:
        raise ValueError('Evaluator region exceeds bounded cell count')
    counts = dict(free=0, occupied=0, unknown=0)
    for cell in itertools.product(*(range(int(a), int(b)+1) for a, b in zip(minimum, maximum))):
        counts[evidence.get(cell, 'unknown')] += 1
    return counts


def targets_for_capture(physical, wall_stamps, record, required_target=None):
    index = bisect.bisect_right(wall_stamps, record['acquired_utc_s'])-1
    if index < 0:
        raise ValueError('Missing preceding physical frame')
    sample = physical[index]
    simulation_time = sample['flight']['simulation_time_s']
    if (not math.isfinite(simulation_time) or not math.isfinite(record['simulation_time_s'])
            or abs(simulation_time-record['simulation_time_s']) > 1e-6):
        raise ValueError('Visibility targets do not belong to capture frame')
    targets = sample['visibility_targets']
    if not isinstance(targets, list) or not 1 <= len(targets) <= 16:
        raise ValueError('Missing evaluator visibility targets')
    names = [target['name'] for target in targets]
    if len(set(names)) != len(names):
        raise ValueError('Duplicate evaluator target names')
    if required_target is not None and required_target not in names:
        raise ValueError('Missing evaluator challenge obstacle')
    return targets


def analyze(folder, map_radius=8., map_resolution=.25):
    setup = json.loads((folder/'visibility-fixture.json').read_text())
    if setup.get('schema_version') != 1 or setup.get('phase') not in (
            'PickupApproach', 'GripperAlignment', 'LoadedLift', 'DropSupport', 'ReleasedWithdrawal'):
        raise ValueError('Invalid visibility fixture')
    challenge = setup.get('challenge', 'None')
    if challenge not in ('None', 'LowPost', 'BodyHeightBar', 'Overhang', 'ThinPost'):
        raise ValueError('Invalid visibility challenge')
    if challenge != 'None' and setup['phase'] != 'LoadedLift':
        raise ValueError('Challenge requires initialized loaded hover')
    lateral_offset = setup.get('challenge_lateral_offset_m', 0.)
    # Unity serializes float32 offsets; allow round-off at the +/-0.2 m boundary.
    if type(lateral_offset) not in (int, float) or not math.isfinite(lateral_offset) or abs(lateral_offset) > .2+1e-6:
        raise ValueError('Invalid challenge lateral offset')
    required_target = 'challenge_obstacle' if challenge != 'None' else None
    configuration, heads, records = read_completed_capture(folder)
    first, final = records[0][1], records[-1][1]
    expected_loaded = setup['phase'] in ('LoadedLift', 'DropSupport')
    if first['loaded'] is not expected_loaded:
        raise ValueError('Visibility phase attachment mismatch')
    completed = final['acquired_utc_s']+final['capture_ms']/1000
    physical = [json.loads(line) for line in (folder/'physical.jsonl').read_text().splitlines()]
    verify_physical_trace(physical, first, completed)
    stamps = [sample['flight']['stamp_utc_s'] for sample in physical]
    if not all(math.isfinite(stamp) for stamp in stamps) or any(a > b for a, b in zip(stamps, stamps[1:])):
        raise ValueError('Physical wall stamps must be finite and ordered')
    readiness = CaptureReadiness(configuration, first['session'], first['reset_sequence'])
    local = LocalDepthMap(MapSettings(resolution=map_resolution, radius=map_radius,
                                    pixel_stride=4, maximum_age=6, clear_range_evidence=True))
    sources = {name: dict(captures=0, targets={}) for name in heads}
    required = [name for name, head in heads.items() if head['required']]
    maximum_required_age, unready_after_startup = 0., 0
    for path, record in records:
        if record.get('phase') != setup['phase'] or record['loaded'] != first['loaded']:
            raise ValueError('Mixed phase or attachment state')
        samples = np.frombuffer(path.with_suffix('.f32').read_bytes(), dtype='<f4')
        states = None if record['kind'] == 'camera' else np.frombuffer(path.with_suffix('.states').read_bytes(), dtype='u1')
        observation = readiness.accept(record, samples, states, record['acquired_utc_s'], .5)
        capture_completed = observation.stamp+record['capture_ms']/1000
        if all(name in readiness.latest for name in required):
            age = capture_completed-min(readiness.latest[name].stamp for name in required)
            maximum_required_age = max(maximum_required_age, age)
            if readiness.oldest_required_stamp(capture_completed, .5, record['loaded']) is None:
                unready_after_startup += 1
        local.integrate(observation, observation.stamp, source=record['source'])
        source = sources[record['source']]
        source['captures'] += 1
        for target in targets_for_capture(physical, stamps, record, required_target):
            counts = sampled_visibility(observation, target)
            summary = source['targets'].setdefault(target['name'], dict(kind=target['kind'],
                captures_with_surface_endpoints=0, maximum_sampled_segments_crossing=0,
                maximum_external_surface_endpoints=0, maximum_self_surface_endpoints=0))
            summary['captures_with_surface_endpoints'] += int(counts['external_surface_endpoints']+counts['self_surface_endpoints'] > 0)
            for name, value in counts.items():
                summary['maximum_'+name] = max(summary['maximum_'+name], value)
    if any(source['captures'] < 5 for source in sources.values()):
        raise ValueError('Insufficient phase captures per declared source')
    evidence = local.grid_evidence(completed)
    targets = targets_for_capture(physical, stamps, final, required_target)
    return dict(configuration=configuration['id'], phase=setup['phase'], challenge=challenge, loaded=first['loaded'],
                challenge_lateral_offset_m=lateral_offset,
                nominal_approach_distance_m=setup.get('approach_distance_m'),
                captures=len(records), physical_samples=len(physical), sources=sources,
                required_capture_sources_ready_at_end=readiness.oldest_required_stamp(completed, .5, first['loaded']) is not None,
                maximum_required_capture_age_s=maximum_required_age,
                unready_capture_samples_after_startup=unready_after_startup,
                map_resolution_m=local.settings.resolution,
                map_radius_m=local.settings.radius,
                diagnostic_surface_tolerance_m=.02,
                self_volume_prior_applied=False,
                final_regions={target['name']: region_evidence(target, evidence, local.settings.resolution) for target in targets},
                scope='Initialized pose diagnostics; ROI endpoints do not prove object identity, surface area coverage, '
                      'sensor-guided manipulation, live workload readiness or motion clearance')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--map-radius', type=float, default=8., help='Declared horizontal replay window radius in metres')
    parser.add_argument('--map-resolution', type=float, default=.25, help='Declared replay voxel size in metres; live study uses 0.1')
    args = parser.parse_args()
    result = analyze(args.folder, args.map_radius, args.map_resolution)
    text = json.dumps(result, indent=2)+'\n'
    if args.output:
        args.output.write_text(text)
    print(text)


if __name__ == '__main__':
    main()
