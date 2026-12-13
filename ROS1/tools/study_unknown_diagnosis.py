#!/usr/bin/env python3
"""Forensic loaded-clearance inventory. Counterfactual rays never update the map."""
import argparse
from collections import Counter
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

from analyze_study_capture import analyze, read_completed_capture, read_records, replay_settings, verify_physical_trace
from drone_sorting.mapping.depth_map import LocalDepthMap
from drone_sorting.mapping.observations import rotate, vector
from drone_sorting.mapping.study_capture import beam_directions, CaptureReadiness, validate_configuration
from drone_sorting.mapping.study_geometry import AssemblyShape
from study_clearance_export import export_clearance


def ray_cell_visits(origin, directions, lengths, cells, resolution):
    """Yield (unknown row, ray index, entry distance) for positive ray/voxel intervals.

    Clip to the inventory bounding box first. Simultaneous boundary crossings
    advance together; merely touching a voxel face does not traverse its interior.
    This evaluator is independent of the production map traversal.
    """
    cells = np.asarray(cells, dtype=int)
    if not len(cells):
        return
    lower, upper = cells.min(axis=0), cells.max(axis=0)
    shape = upper-lower+1
    lookup = np.full(tuple(shape), -1, dtype=int)
    lookup[tuple((cells-lower).T)] = np.arange(len(cells))
    with np.errstate(divide='ignore', invalid='ignore'):
        a = (lower*resolution-origin)/directions
        b = ((upper+1)*resolution-origin)/directions
    parallel = np.abs(directions) < 1e-14
    outside = parallel & ((origin < lower*resolution) | (origin > (upper+1)*resolution))
    near = np.where(parallel, -np.inf, np.minimum(a, b))
    far = np.where(parallel, np.inf, np.maximum(a, b))
    enter = np.maximum(0., near.max(axis=1))
    leave = np.minimum(lengths, far.min(axis=1))
    selected = (leave > enter+1e-10) & ~outside.any(axis=1)
    indices = np.flatnonzero(selected)
    directions, enter, leave = directions[selected], enter[selected], leave[selected]
    current = np.floor((origin+directions*(enter+1e-9)[:, None])/resolution).astype(int)
    step = np.sign(directions).astype(int)
    with np.errstate(divide='ignore', invalid='ignore'):
        crossing = np.where(step != 0, ((current+(step > 0))*resolution-origin)/directions, np.inf)
        increment = np.where(step != 0, resolution/np.abs(directions), np.inf)
    while len(indices):
        exit_distance = np.minimum(crossing.min(axis=1), leave)
        inside = ((current >= lower) & (current <= upper)).all(axis=1)
        offsets = current[inside]-lower
        rows = lookup[tuple(offsets.T)]
        positive = (rows >= 0) & (exit_distance[inside] > enter[inside]+1e-10)
        yield rows[positive], indices[inside][positive], enter[inside][positive]
        active = exit_distance < leave-1e-10
        tied = np.abs(crossing-exit_distance[:, None]) < 1e-10
        current += tied*step
        crossing = np.where(tied, crossing+increment, crossing)
        enter = exit_distance
        indices, current, step = indices[active], current[active], step[active]
        crossing, increment = crossing[active], increment[active]
        enter, leave = enter[active], leave[active]


def sampled_record(path, record, head, stride=4):
    """Keep invalid samples and exact sampled pixel/beam identities for diagnosis."""
    origin = np.array(vector(record['position']))
    values = np.frombuffer(path.with_suffix('.f32').read_bytes(), dtype='<f4')
    if head['kind'] == 'camera':
        # Offline decoder uses the declared replay pixel stride, not the legacy
        # metadata sample_stride (zero in older complete warehouse captures).
        rows, columns = np.mgrid[0:head['height']:stride, 0:head['width']:stride]
        k = record['intrinsics']
        optical = np.column_stack(((columns.ravel()-k[2])/k[0],
                                   (rows.ravel()-k[5])/k[4], np.ones(rows.size)))
        values = values.reshape(head['height'], head['width'])[::stride, ::stride].ravel()
        factors = np.linalg.norm(optical, axis=1)
        optical /= factors[:, None]
        lengths = factors*head['maximum_range']
        distances = np.nan_to_num(values, nan=0.)*factors
        states = np.where(np.isfinite(values), 1, 0)
        directions = rotate(optical, vector(record['rotation'], 'xyzw'))
        points = origin+directions*distances[:, None]
        for low, high in zip(record['self_geometry']['self_min'], record['self_geometry']['self_max']):
            contained = ((points >= np.array(vector(low))-.002) &
                         (points <= np.array(vector(high))+.002)).all(axis=1)
            states[(states == 1) & contained] = 3
        pixels = np.column_stack((rows.ravel(), columns.ravel()))
    else:
        states = np.frombuffer(path.with_suffix('.states').read_bytes(), dtype='u1')
        directions = rotate(beam_directions(head), vector(record['rotation'], 'xyzw'))
        distances = values.astype(float)
        lengths = np.full(len(values), head['maximum_range'])
        pixels = np.column_stack(np.unravel_index(np.arange(len(values)), (head['height'], head['width'])))
    return origin, directions, lengths, distances, states, pixels


def view_masks(points, record, head):
    inverse = np.array(vector(record['rotation'], 'xyzw'))
    inverse[:3] *= -1
    optical = rotate(points-np.array(vector(record['position'])), inverse)
    if head['kind'] == 'camera':
        x, y, z = optical.T
        angular = ((z > 0) & (np.abs(x) <= z*np.tan(np.radians(head['horizontal_fov_degrees']/2))) &
                   (np.abs(y) <= z*np.tan(np.radians(head['vertical_fov_degrees']/2))))
        distance = z
    else:
        elevation = np.degrees(np.arctan2(optical[:, 1], np.hypot(optical[:, 0], optical[:, 2])))
        azimuth = np.degrees(np.arctan2(optical[:, 0], optical[:, 2]))
        angular = ((np.abs(elevation) <= head['vertical_fov_degrees']/2) &
                   (np.abs(azimuth) <= head['horizontal_fov_degrees']/2))
        distance = np.linalg.norm(optical, axis=1)
    return angular, angular & (distance >= head['minimum_range']) & (distance <= head['maximum_range'])


def termination_causes(states, distances, entries, camera, surface_margin=.1):
    """Classify measured termination separately from counterfactual visibility."""
    reasons = np.where(distances-surface_margin <= entries+1e-7,
                       'endpoint_reserve', 'integration_trace_required').astype(object)
    reasons[distances <= .2+surface_margin] = 'too_short_for_free_evidence'
    reasons[(states == 1) & (distances < entries-1e-7)] = 'external_return_before_cell'
    reasons[(states == 3) & (distances < entries-1e-7)] = 'self_return_before_cell'
    reasons[states == 0] = 'invalid_camera_depth' if camera else 'invalid_lidar_return'
    return reasons


def trace_records(records, heads, cells, resolution, cutoff, probes=None,
                  history_s=6., pixel_stride=4, surface_margin=.1):
    if not cells:
        return [], {name: np.zeros((0, 4), dtype=bool) for name in heads}
    centers = (np.asarray(cells)+.5)*resolution
    witnesses = [dict() for _ in cells]
    offsets = np.array(list(itertools.product((-.5, .5), repeat=3)))*resolution
    corners = (centers[:, None, :]+offsets).reshape(-1, 3)
    views = {name: np.zeros((len(cells), 4), dtype=bool) for name in heads}
    for frame, (path, record) in enumerate(records):
        if not 0 <= cutoff-record['acquired_utc_s'] <= history_s:
            continue
        head = heads[record['source']]
        angular, usable = view_masks(centers, record, head)
        views[record['source']][:, 0] |= angular
        views[record['source']][:, 1] |= usable
        _, corner_view = view_masks(corners, record, head)
        corner_view = corner_view.reshape(-1, 8)
        views[record['source']][:, 2] |= corner_view.any(axis=1)
        views[record['source']][:, 3] |= corner_view.all(axis=1)
        origin, directions, lengths, distances, states, pixels = sampled_record(path, record, head, pixel_stride)
        for rows, rays, entries in ray_cell_visits(origin, directions, lengths, cells, resolution):
            # Select a witness for each observed mechanism, rather than replacing
            # all alternatives with the first sensor that happened to see a cell.
            # Use the mapper's exact 0.1 m surface reserve. The full measured
            # segment is diagnostic only; it must never replace the shortened ray.
            reasons = termination_causes(states[rays], distances[rays], entries,
                                         head['kind'] == 'camera', surface_margin)
            details = np.full(len(rows), '', dtype=object)
            audit = probes.get(path.name) if probes else None
            if audit:
                details = np.array([audit['rays'][int(ray)]['mechanism']+':'+
                                    str(audit['rays'][int(ray)]['first_hit']) for ray in rays])
            combinations = np.array([reason+'|'+detail for reason, detail in zip(reasons, details)])
            for combination in np.unique(combinations):
                selected = np.flatnonzero(combinations == combination)
                _, first = np.unique(rows[selected], return_index=True)
                for item in selected[first]:
                    row, ray = int(rows[item]), int(rays[item])
                    reason = str(reasons[item])
                    key = record['source']+':'+combination
                    if key in witnesses[row]:
                        continue
                    valid = int(states[ray]) != 0
                    witnesses[row][key] = dict(source=record['source'], record=path.name,
                        sequence=record['sequence'], acquired_utc_s=record['acquired_utc_s'],
                        pixel_or_beam_rc=pixels[ray].tolist(), state=int(states[ray]),
                        distance_m=float(distances[ray]) if valid else None,
                        cell_entry_m=float(entries[item]), origin_ros=origin.tolist(),
                        direction_ros=directions[ray].tolist(),
                        endpoint_ros=(origin+directions[ray]*distances[ray]).tolist() if valid else None,
                        cause=reason, collider_identity='not recorded',
                        evidence='recorded sample and counterfactual continuation; continuation is never free evidence')
                    if audit:
                        witnesses[row][key]['same_acquisition_probe'] = audit['rays'][ray]
        print('traced', frame+1, '/', len(records), record['source'], flush=True)
    return witnesses, views


def inventory(snapshot, assembly):
    membership = {}
    for query in snapshot['queries']:
        for x, y, z, state, current in query['cells']:
            if state == 'unknown':
                membership.setdefault((x, y, z), dict(queries=[], current_envelope=current))['queries'].append(query['name'])
    cells = sorted(membership)
    if not cells:
        return [], []
    resolution = snapshot['resolution_m']
    shape = AssemblyShape.from_capture(assembly, snapshot['session'], snapshot['reset_sequence'], True)
    rotation, position = snapshot['body_rotation'], np.array(snapshot['root'])
    components = []
    for index, box in enumerate(shape.boxes):
        part = AssemblyShape([box], True)
        components.append((str(index)+':'+box.name,
                           part.swept_cells(position, rotation, position, rotation, resolution, margin=0)))
    swept = {q['name']: shape.swept_cells(position, rotation, q['end'], q['orientation'], resolution, margin=0)
             for q in snapshot['queries']}
    inverse = np.array(rotation)
    inverse[:3] *= -1
    centers = (np.array(cells)+.5)*resolution
    body = rotate(centers-position, inverse)
    offsets = np.array(list(itertools.product((-.5, .5), repeat=3)))*resolution
    corners_body = rotate((centers[:, None, :]+offsets-position).reshape(-1, 3), inverse).reshape(-1, 8, 3)
    payload = next(part for part in snapshot['components'] if part['name'] == 'Package')
    package_low, package_high = np.min(payload['world_corners'], axis=0), np.max(payload['world_corners'], axis=0)
    rows = []
    for index, cell in enumerate(cells):
        center = centers[index]
        low, high = np.array(cell)*resolution, (np.array(cell)+1)*resolution
        distance = np.maximum(np.maximum(package_low-high, low-package_high), 0)
        fully_inside = [str(part_index)+':'+box.name for part_index, box in enumerate(shape.boxes)
                        if ((corners_body[index] >= box.corners.min(axis=0)-1e-8) &
                            (corners_body[index] <= box.corners.max(axis=0)+1e-8)).all()]
        rows.append(dict(cell=list(cell), minimum_ros=low.tolist(), maximum_ros=high.tolist(),
            center_ros=center.tolist(), center_body_flu_m=body[index].tolist(), **membership[cell],
            conservative_components=[name for name, required in components if cell in required],
            fully_inside_conservative_components=fully_inside,
            zero_margin_sweep_queries=[name for name, required in swept.items() if cell in required],
            query_margin_only=[name for name in membership[cell]['queries'] if cell not in swept[name]],
            package_aabb_distance_m=float(np.linalg.norm(distance)),
            center_height_from_package_bottom_m=float(center[2]-package_low[2]),
            below_root=bool(center[2] < position[2]),
            wholly_below_package=bool(high[2] < package_low[2]),
            package_vicinity=bool(np.linalg.norm(distance) <= .25),
            geometry_status='exported conservative boxes; intersections do not prove actual solid or occlusion'))
    return cells, rows


def explain_probe(witness):
    """Interpret only same-acquisition audit facts; never relabel historical rays."""
    probe = witness.get('same_acquisition_probe')
    if probe is None:
        return None
    mechanism = probe['mechanism']
    explanation = dict(mechanism=mechanism, first_hit=probe['first_hit'],
                       attached_package=probe['payload'], status='confirmed same-acquisition producer mechanism')
    if mechanism == 'render_no_surface' and probe['first_hit']:
        mesh = probe.get('mesh_status', 'not_checked')
        explanation['mesh_check'] = mesh
        if mesh == 'misses_child_mesh':
            explanation['detail'] = 'Physical proxy hit; tested child meshes do not intersect this ray.'
        else:
            explanation['status'] = 'unresolved render/geometry disagreement'
            explanation['detail'] = 'Raw shader output is zero despite a geometric hit; no shader cause established.'
    return explanation


def unresolved_checks(mechanisms, explanations, audited):
    checks = []
    if not audited:
        for cause, check in (
                ('invalid_camera_depth', 'camera NaN subtype requires raw depth reproduction'),
                ('invalid_lidar_return', 'invalid LiDAR first-hit identity requires physical probe'),
                ('self_return_before_cell', 'self component identity not recorded')):
            if cause in mechanisms:
                checks.append(check)
    if 'integration_trace_required' in mechanisms:
        checks.append('inspect exact endpoint voxel/reserve/filter/history')
    checks.extend(explanation['detail'] for explanation in explanations
                  if explanation['status'].startswith('unresolved'))
    return checks


def export_diagnosis_view(result, path):
    """Bounded 0.25 m viewer; full-precision witnesses remain in diagnosis.json."""
    geometry = result['geometry']
    cells = []
    ids = {}
    for index, row in enumerate(result['cells']):
        ids[tuple(row['cell'])] = index
        cells.append(dict(id=index, index=row['cell'], center=row['center_ros'],
            body=row['center_body_flu_m'], current=row['current_envelope'],
            q=[next(i for i, q in enumerate(geometry['queries']) if q['name'] == name) for name in row['queries']],
            outside=row['center_outside_all_views'], unresolved=row['unresolved'],
            w=[dict(source=w['source'], cause=w['cause'], record=w['record'],
                    rc=w['pixel_or_beam_rc'], origin=w['origin_ros'], endpoint=w['endpoint_ros'],
                    distance=w['distance_m']) for w in row['witnesses']]))
    inverse = np.array(geometry['body_rotation'])
    inverse[:3] *= -1
    queries = []
    for query in geometry['queries']:
        entries = []
        for x, y, z, state, current in query['cells']:
            center = (np.array((x, y, z))+.5)*result['resolution_m']
            body = rotate([center-np.array(geometry['root'])], inverse)[0]
            entries.append(dict(index=[x, y, z], state=state, current=current,
                                body=body.tolist(), id=ids.get((x, y, z))))
        queries.append(dict(counts=query['counts'], end=query['end'], cells=entries))
    data = dict(root=geometry['root'], rotation=geometry['body_rotation'],
        cells=cells, queries=queries,
        sources=[dict(name=s['source'], position=list(vector(s['position']))) for s in geometry['sources']],
        parts=[dict(name=p['name'], corners=p['world_corners']) for p in geometry['components']])
    template = Path(__file__).with_name('study_unknown_view.html').read_text()
    def display_precision(value):
        if isinstance(value, float):
            return round(value, 4)
        if isinstance(value, list):
            return [display_precision(item) for item in value]
        if isinstance(value, dict):
            return {key: display_precision(item) for key, item in value.items()}
        return value
    encoded = json.dumps(display_precision(data), separators=(',', ':')).replace('<', '\\u003c')
    run_label = ('same-call snapshot' if result['snapshot_only'] else 'complete retained window')
    run_label += ' · '+Path(result['capture']).name+' · session '+result['session'][:8]
    path.write_text(template.replace('__UNKNOWN_DATA__', encoded).replace('__RUN_LABEL__', run_label))


def diagnose(folder, output, resolution=.25, snapshot_only=False):
    output.mkdir(parents=True, exist_ok=True)
    if snapshot_only:
        capture = json.loads((folder/'configuration.json').read_text())
        heads = validate_configuration(capture)
        records = read_records(folder, heads)
    else:
        capture, heads, records = read_completed_capture(folder)
    if not records or not all(record['loaded'] is True for _, record in records):
        raise ValueError('Loaded diagnosis requires attachment throughout the capture')
    assembly = json.loads((folder/'assembly-geometry.json').read_text())
    if snapshot_only:
        first = records[0][1]
        audit_heads = json.loads((folder/'first-hits.json').read_text())
        if (any(not head['loaded'] or head['aperture_overlaps'] for head in audit_heads)
                or {head['record'] for head in audit_heads} != {path.name for path, _ in records}):
            raise ValueError('Probe does not match attached, unobstructed-aperture acquisitions')
        # The supplemental same-call snapshot is not a full capture window. Its
        # containing fixture must nevertheless complete and retain physical checks.
        _, _, fixture_records = read_completed_capture(folder.parent)
        physical = [json.loads(line) for line in (folder.parent/'physical.jsonl').read_text().splitlines()]
        last = fixture_records[-1][1]
        verify_physical_trace(physical, fixture_records[0][1], last['acquired_utc_s']+last['capture_ms']/1000)
        readiness = CaptureReadiness(capture, first['session'], first['reset_sequence'])
        local = LocalDepthMap(replay_settings(4, resolution))
        for path, record in records:
            samples = np.frombuffer(path.with_suffix('.f32').read_bytes(), dtype='<f4')
            states = None if record['kind'] == 'camera' else np.frombuffer(path.with_suffix('.states').read_bytes(), dtype='u1')
            observation = readiness.accept(record, samples, states, record['acquired_utc_s'], .5)
            local.integrate(observation, observation.stamp)
        shape = AssemblyShape.from_capture(assembly, first['session'], first['reset_sequence'], True)
        final = records[-1][1]
        cutoff = final['acquired_utc_s']+final['capture_ms']/1000
        export_clearance(output/'clearance.json', capture, records, shape, local, cutoff)
        replay = dict(map_settings=vars(local.settings), physical_samples=len(physical),
                      maximum_joint_error_m=max(sample['joint_error_m'] for sample in physical),
                      scope='same-call attached snapshot; not a complete capture window')
    else:
        replay = analyze(folder, 4, resolution, output/'clearance.json')
    (output/'replay.json').write_text(json.dumps(replay, indent=2)+'\n')
    snapshot = json.loads((output/'clearance.json').read_text())
    cells, rows = inventory(snapshot, assembly)
    probe_path = folder/'first-hits.json'
    probes = {h['record']: h for h in json.loads(probe_path.read_text())} if probe_path.exists() else None
    settings = replay['map_settings']
    witnesses, views = trace_records(records, heads, cells, resolution, snapshot['evaluated_utc_s'], probes,
                                     settings['maximum_age'], settings['pixel_stride'], settings['surface_margin'])
    for index, row in enumerate(rows):
        row['views'] = {name: dict(center_in_angular_view=bool(value[index, 0]),
                                   center_in_usable_view=bool(value[index, 1]),
                                   any_corner_in_usable_view=bool(value[index, 2]),
                                   all_corners_in_one_frame_usable_view=bool(value[index, 3])) for name, value in views.items()}
        row['voxel_view_boundary_ambiguous'] = not any(v['all_corners_in_one_frame_usable_view'] for v in row['views'].values())
        row['witnesses'] = list(witnesses[index].values())
        row['recorded_mechanisms'] = sorted({w['cause'] for w in row['witnesses']})
        row['same_acquisition_explanations'] = [explanation for w in row['witnesses']
                                               for explanation in [explain_probe(w)] if explanation is not None]
        row['center_outside_all_views'] = not any(v['center_in_angular_view'] for v in row['views'].values())
        row['no_sample_crosses_voxel'] = not row['witnesses']
        row['center_visible_but_unsampled'] = row['no_sample_crosses_voxel'] and any(
            v['center_in_usable_view'] for v in row['views'].values())
        row['unresolved'] = unresolved_checks(row['recorded_mechanisms'], row['same_acquisition_explanations'],
                                               probes is not None)
    summaries = []
    for query in snapshot['queries']:
        selected = [row for row in rows if query['name'] in row['queries']]
        summaries.append(dict(query=query['name'], unknown=len(selected),
            volume_m3=len(selected)*resolution**3,
            current_envelope=sum(row['current_envelope'] for row in selected),
            external=sum(not row['current_envelope'] for row in selected),
            below_root=sum(row['below_root'] for row in selected),
            wholly_below_package=sum(row['wholly_below_package'] for row in selected),
            center_outside_all_views=sum(row['center_outside_all_views'] for row in selected),
            no_sample_crosses_voxel=sum(row['no_sample_crosses_voxel'] for row in selected),
            center_visible_but_unsampled=sum(row['center_visible_but_unsampled'] for row in selected),
            unresolved_cells=sum(bool(row['unresolved']) for row in selected),
            package_vicinity=sum(row['package_vicinity'] for row in selected),
            fully_inside_conservative_component=sum(bool(row['fully_inside_conservative_components']) for row in selected),
            overlapping_mechanisms=dict(Counter(cause for row in selected for cause in row['recorded_mechanisms'])),
            exclusive_combinations=dict(Counter('+'.join(row['recorded_mechanisms']) or 'no_sample_crosses_voxel' for row in selected))))
    hashes = {}
    inputs = [folder/'configuration.json', folder/'assembly-geometry.json']
    for path, record in records:
        inputs.extend((path, path.with_suffix('.f32')))
        if record['kind'] != 'camera':
            inputs.append(path.with_suffix('.states'))
    if not snapshot_only:
        inputs.extend((folder/'physical.jsonl', folder/'capture-result.txt'))
    else:
        inputs.extend((folder/'first-hits.json', folder.parent/'physical.jsonl',
                       folder.parent/'capture-result.txt', folder.parent/'configuration.json'))
        inputs.extend(folder.glob('*-raw.f32'))
    for path in inputs:
        hashes[str(path.resolve())] = hashlib.sha256(path.read_bytes()).hexdigest()
    source_paths = [Path(__file__), Path(__file__).with_name('analyze_study_capture.py'),
                    Path(__file__).with_name('study_clearance_export.py'),
                    Path(__file__).with_name('study_unknown_view.html'),
                    Path('Unity/Assets/Scenes/TwoWarehouseDelivery.unity')]
    source_paths.extend(Path('ROS1/package/python/drone_sorting/mapping')/name
                        for name in ('study_capture.py', 'study_geometry.py', 'depth_map.py'))
    code_hashes = {str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest() for path in source_paths}
    (output/'input-hashes.json').write_text(json.dumps(hashes, indent=2)+'\n')
    retained = folder/('clearance-'+str(resolution)+'.json')
    if not snapshot_only and retained.exists():
        previous = json.loads(retained.read_text())
        if any(a['cells'] != b['cells'] for a, b in zip(snapshot['queries'], previous['queries'])):
            raise ValueError('Retained clearance cells do not reproduce')
    result = dict(schema_version=1, loaded=True, snapshot_only=snapshot_only,
        capture=str(folder.resolve()), configuration=capture,
        configuration_sha256=hashlib.sha256((folder/'configuration.json').read_bytes()).hexdigest(),
        evaluator_code_and_scene_sha256=code_hashes,
        historical_code_scene_identity='not embedded in original capture; current evaluator files hashed separately',
        session=snapshot['session'], reset_sequence=snapshot['reset_sequence'],
        cutoff_utc_s=snapshot['evaluated_utc_s'], resolution_m=resolution,
        unique_unknown=len(rows), unique_volume_m3=len(rows)*resolution**3,
        map_settings=replay['map_settings'], summaries=summaries, cells=rows,
        geometry=snapshot, physical_trace=dict(samples=replay['physical_samples'],
            maximum_joint_error_m=replay['maximum_joint_error_m']),
        limitations=['Recorded invalid samples lose first-hit/raw-depth subtype; probe separately.',
                     'FOV labels test centers; sampled rays test positive voxel interiors, not complete volume coverage.',
                     'Corner view diagnostics expose boundary ambiguity; LiDAR cone inclusion is not a whole-volume proof.',
                     'Component bounds are conservative, not mesh surfaces. Causes overlap.',
                     'No motion, sensor change, free prior or flight permission.'])
    (output/'diagnosis.json').write_text(json.dumps(result, indent=2)+'\n')
    if resolution == .25:
        export_diagnosis_view(result, output/'loaded-unknown.html')
    print(json.dumps(dict(unique_unknown=len(rows), summaries=summaries), indent=2))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--resolution', type=float, default=.25)
    parser.add_argument('--snapshot-only', action='store_true', help='Explicit evaluator snapshot, without a complete-window claim')
    arguments = parser.parse_args()
    diagnose(arguments.capture, arguments.output, arguments.resolution, arguments.snapshot_only)
