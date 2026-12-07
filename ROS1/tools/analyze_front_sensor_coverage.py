#!/usr/bin/env python3
"""Offline front-camera feasibility with labeled assumed priors; no motion authority."""
import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from drone_sorting.mapping.depth_map import DepthObservation, LocalDepthMap, MapSettings
from drone_sorting.mapping.fixed_sensors import RayObservation, rotate, vector
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import VehicleEnvelope


def box_cells(local, low, high):
    resolution = local.settings.resolution
    first = np.floor((low+resolution*1e-8)/resolution).astype(int)
    last = np.floor((high-resolution*1e-8)/resolution).astype(int)
    return itertools.product(*(range(a,b+1) for a,b in zip(first,last)))


def assumed_start_evidence(local, evidence, boxes):
    """Conditional test prior for supplied current boxes, never sensor evidence.

    This assumption has NOT been surveyed in Unity. It cannot authorize flight.
    Existing occupied returns always override it.
    """
    result = dict(evidence.items())
    for low, high in boxes:
        for cell in box_cells(local, low, high):
            result.setdefault(cell, 'free')
    return result


def compare_translation(local, evidence, boxes, shift):
    """Compare conservative static component sweeps; never authorizes live motion."""
    if not boxes:
        raise ValueError('No vehicle geometry')
    low = np.min([a for a, _ in boxes], axis=0)
    high = np.max([b for _, b in boxes], axis=0)

    def free_sweep(bounds):
        a, b = bounds
        center = tuple((a+b)/2)
        half = (b-a)/2
        clearance = ObservedClearance(local, VehicleEnvelope(half[0], half[1], half[2], half[2]), evidence)
        return clearance.sweep_free(center, tuple(np.asarray(center)+shift))

    current = set().union(*(set(box_cells(local, a, b)) for a,b in boxes))
    endpoint = set().union(*(set(box_cells(local, a+shift, b+shift)) for a,b in boxes))
    newly_entered = endpoint-current
    unknown = sorted(cell for cell in newly_entered if evidence.get(cell) is None)
    # Endpoint diagnostics explain failures but do not replace continuous sweeps.
    return {'enclosing_box_forward_clear': free_sweep((low, high)),
            'component_boxes_forward_clear': all(free_sweep(box) for box in boxes),
            'current_unknown': sum(evidence.get(cell) is None for cell in current),
            'new_endpoint_unknown': len(unknown),
            'new_endpoint_occupied': sum(evidence.get(cell) == 'occupied' for cell in newly_entered),
            'new_endpoint_unknown_samples': [list(cell) for cell in unknown[:6]]}


def self_bounds(data):
    """Reject incomplete geometry instead of silently omitting body components."""
    geometry = data['self_geometry']
    if (geometry['seconds'], geometry['nanoseconds']) != (data['seconds'], data['nanoseconds']):
        raise ValueError('Self geometry does not match capture timestamp')
    minimum, maximum = geometry['self_min'], geometry['self_max']
    if not minimum or len(minimum) != len(maximum):
        raise ValueError('Incomplete self geometry')
    boxes = [(np.asarray(vector(low)), np.asarray(vector(high)))
             for low, high in zip(minimum, maximum)]
    if any(not np.isfinite(low).all() or not np.isfinite(high).all() or (low > high).any()
           for low, high in boxes):
        raise ValueError('Invalid self geometry bounds')
    return boxes


def read_observation(folder, source):
    data = json.loads((folder / (source + '.json')).read_text())
    depth = np.frombuffer((folder / (source + '.depth.f32')).read_bytes(), dtype='<f4')
    if depth.size != data['width'] * data['height']:
        raise ValueError('Depth dimensions do not match capture')
    if source == 'front':
        finite = depth[np.isfinite(depth)]
        if np.isinf(depth).any() or (finite < .6).any() or (finite > 6).any():
            raise ValueError('Invalid front-camera range')
    stamp = data['seconds'] + data['nanoseconds'] / 1e9
    observation = DepthObservation(stamp, depth.reshape(data['height'], data['width']),
        tuple(data['intrinsics']), vector(data['position']), vector(data['rotation'], 'xyzw'),
        vector(data['root']))
    points, _, hits = observation.sampled_rays(4)
    for low, high in self_bounds(data):
        hits &= ~((points >= low - .002) & (points <= high + .002)).all(axis=1)
    # Suppressed self endpoints still terminate their measured ray.
    rays = RayObservation(stamp, observation.position, observation.quaternion,
        observation.drone_position, points, np.linalg.norm(points-observation.position, axis=1),
        hits, np.zeros(len(points), dtype=bool))
    return rays, data


def analyze(folder):
    results = []
    histories = {}
    for case in sorted(folder.glob('loaded-*-y-*-heading-*')):
        records = [read_observation(case, source) for source in ('front', 'package')]
        output = {'case': case.name, 'loaded': records[0][1]['loaded'], 'prior': 'none', 'modes': {}}
        for mode in ('front', 'combined'):
            selected = records[:1] if mode == 'front' else records
            local = LocalDepthMap(MapSettings(pixel_stride=4, maximum_age=6))
            for observation, _ in sorted(selected, key=lambda item: item[0].stamp):
                local.integrate(observation, observation.stamp)
            now = max(observation.stamp for observation, _ in selected)
            evidence = local.grid_evidence(now)
            root = tuple(vector(records[0][1]['root']))
            # Per-renderer boxes are only a static conservative geometry candidate.
            # They are NOT free-space evidence or a validated rotating-rotor model.
            boxes = [(low-.25, high+.25) for low, high in self_bounds(records[0][1])]
            # Movement bearing is the calibrated optical Z axis, not a visible mesh axis.
            forward = rotate([(0, 0, 1)], vector(records[0][1]['rotation'], 'xyzw'))[0]
            # Fixture cardinal headings are exact; serialized float quaternions
            # otherwise introduce nanometre lateral moves across voxel faces.
            forward[np.abs(forward) < 1e-6] = 0
            forward /= np.linalg.norm(forward)
            shift = forward * .25
            output['modes'][mode] = {
                'measured_free_cells': evidence.counts()['free'],
                **compare_translation(local, evidence, boxes, shift),
                'component_count': len(boxes),
                'root': root,
            }
            key = (output['loaded'], root, mode)
            history = histories.setdefault(key, LocalDepthMap(MapSettings(pixel_stride=4, maximum_age=6)))
            for observation, _ in sorted(selected, key=lambda item: item[0].stamp):
                history.integrate(observation, observation.stamp)
            retained = history.grid_evidence(now)
            output['modes'][mode]['retained_headings'] = compare_translation(
                history, retained, boxes, shift)
            output['modes'][mode]['conditional_current_voxel_prior'] = compare_translation(
                history, assumed_start_evidence(history, retained, boxes), boxes, shift)
            enclosing = [(np.min([a for a, _ in boxes], axis=0),
                          np.max([b for _, b in boxes], axis=0))]
            output['modes'][mode]['conditional_enclosing_start_prior'] = compare_translation(
                history, assumed_start_evidence(history, retained, enclosing), boxes, shift)
        results.append(output)
    if not results:
        raise ValueError('No front-sensor captures')
    return {'scope': 'single and six-second-aged heading captures; no startup prior; '
                     'conditional assumed-current-voxel prior is not surveyed; '
                     'static renderer bounds only; no yaw approval',
            'cases': results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.input)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({'cases': len(result['cases']), 'scope': result['scope']}))


if __name__ == '__main__':
    main()
