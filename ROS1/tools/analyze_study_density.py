#!/usr/bin/env python3
"""Compare controlled density evidence and passive costs; never authorize movement."""
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path

import numpy as np

from analyze_study_capture import read_completed_capture, read_records, replay_settings
from analyze_study_detection import analyze as analyze_detection
from analyze_study_live import analyze as analyze_live
from drone_sorting.mapping.depth_map import LocalDepthMap
from drone_sorting.mapping.study_capture import decode_capture, validate_configuration
from drone_sorting.mapping.study_geometry import AssemblyShape
from study_clearance_export import export_clearance
from study_unknown_diagnosis import ray_cell_visits, sampled_record, trace_records


def compare_queries(baseline, candidate):
    """Require identical query definitions, retaining every gained and lost cell."""
    for key in ('root', 'body_rotation', 'resolution_m', 'session', 'reset_sequence'):
        if baseline[key] != candidate[key]:
            raise ValueError('Different comparison pose/grid/run: '+key)
    if len(baseline['queries']) != len(candidate['queries']):
        raise ValueError('Different query count')
    results = []
    for old, new in zip(baseline['queries'], candidate['queries']):
        if any(old[key] != new[key] for key in ('name', 'end', 'orientation')):
            raise ValueError('Different query definition')
        before = {tuple(row[:3]): row[3] for row in old['cells']}
        after = {tuple(row[:3]): row[3] for row in new['cells']}
        if before.keys() != after.keys():
            raise ValueError('Different query cells')
        transitions = {}
        for cell, state in before.items():
            if state != after[cell]:
                transitions.setdefault(state+'_to_'+after[cell], []).append(cell)
        results.append(dict(query=old['name'], baseline=old['counts'], candidate=new['counts'],
                            transitions=transitions))
    return results


def valid_witnesses(records, heads, cells, resolution):
    """Independently require positive traversal before the measured endpoint reserve."""
    witnesses = {}
    for path, record in records:
        audit_path = path.parent/'first-hits.json'
        first_hits = json.loads(audit_path.read_text()) if audit_path.exists() else None
        origin, directions, _, distances, states, pixels = sampled_record(path, record, heads[record['source']])
        if first_hits is not None:
            if len(first_hits) != len(states):
                raise ValueError('Independent audit dimensions differ from measured samples')
            for index, hit in enumerate(first_hits):
                if ([hit['row'], hit['column']] != pixels[index].tolist()
                        or hit['state'] != int(states[index])
                        or states[index] in (1, 3) and
                        abs(hit['first_hit_distance_m']-distances[index]) > .0001):
                    raise ValueError('Independent first hit differs from measured sample')
        lengths = np.where((states != 0) & (distances > .3), distances-.1, 0.)
        for rows, rays, entries in ray_cell_visits(origin, directions, lengths, cells, resolution):
            for row, ray, entry in zip(rows, rays, entries):
                cell = tuple(cells[int(row)])
                if cell not in witnesses:
                    ray = int(ray)
                    witnesses[cell] = dict(source=record['source'], record=path.name,
                        sequence=record['sequence'], pixel_or_beam_rc=pixels[ray].tolist(),
                        state=int(states[ray]), cell_entry_m=float(entry),
                        measured_distance_m=float(distances[ray]), free_endpoint_m=float(lengths[ray]),
                        origin_ros=origin.tolist(), direction_ros=directions[ray].tolist(),
                        independent_first_hit=None if first_hits is None else first_hits[ray])
    return witnesses


def compare_pair(folder, output):
    manifest = json.loads((folder/'pair.json').read_text())
    if not manifest['passed'] or manifest['physics_step_between_variants']:
        raise ValueError('Pair physics equivalence not established')
    assembly = json.loads((folder/'assembly-geometry.json').read_text())
    camera_folder = folder/'cameras'
    camera_configuration = json.loads((camera_folder/'configuration.json').read_text()) if camera_folder.exists() else None
    cameras = read_records(camera_folder, validate_configuration(camera_configuration)) if camera_configuration else []
    camera_hashes = {path.name: hashlib.sha256(path.with_suffix('.f32').read_bytes()).hexdigest() for path, _ in cameras}
    output.mkdir(exist_ok=False, parents=True)
    variants = []
    for layers in (manifest['original_layers'], manifest['candidate_layers']):
        source = folder/('layers-'+str(layers))
        configuration = json.loads((source/'configuration.json').read_text())
        heads = validate_configuration(configuration)
        ranges = read_records(source, heads)
        if len(ranges) != 1:
            raise ValueError('Each pair variant requires one range acquisition')
        variants.append((layers, configuration, heads, ranges))
    a, b = variants[0][3][0][1], variants[1][3][0][1]
    for key in ('root', 'body_rotation', 'position', 'rotation', 'loaded', 'session', 'reset_sequence', 'simulation_time_s'):
        if a[key] != b[key]:
            raise ValueError('Different range acquisition physics: '+key)
    for key in ('self_min', 'self_max'):
        if a['self_geometry'][key] != b['self_geometry'][key]:
            raise ValueError('Different aircraft/payload self geometry: '+key)
    old_config, new_config = [json.loads(json.dumps(v[1])) for v in variants]
    old_config['id'] = new_config['id'] = 'comparison'
    for config in (old_config, new_config):
        next(h for h in config['sources'] if h['kind'] == 'lidar')['height'] = 1
    if old_config != new_config:
        raise ValueError('Density comparison changed another sensor property')
    result = dict(scope=manifest['scope'], loaded=a['loaded'], camera_depth_sha256=camera_hashes, grids={})
    for resolution in (.25, .1):
        snapshots, inputs = [], []
        for layers, configuration, heads, ranges in variants:
            local = LocalDepthMap(replace(replay_settings(4, resolution), accelerated_rays=True))
            records = cameras+ranges
            for path, record in records:
                own_config = camera_configuration if record['kind'] == 'camera' else configuration
                samples = np.fromfile(path.with_suffix('.f32'), dtype='<f4')
                states = None if record['kind'] == 'camera' else np.fromfile(path.with_suffix('.states'), dtype='u1')
                observation = decode_capture(own_config, record, samples, states,
                    record['acquired_utc_s'], .5, record['session'], record['reset_sequence'])
                local.integrate(observation, observation.stamp, source=record['source'])
            now = max(r['acquired_utc_s']+r['capture_ms']/1000 for _, r in records)
            shape = AssemblyShape.from_capture(assembly, a['session'], a['reset_sequence'], a['loaded'])
            destination = output/('layers-'+str(layers)+'-grid-'+str(resolution)+'.json')
            export_clearance(destination, configuration, records, shape, local, now)
            snapshot = json.loads(destination.read_text())
            snapshot['scope'] = manifest['scope']
            snapshot['composite_inputs'] = [str(path) for path, _ in records]
            destination.write_text(json.dumps(snapshot, indent=2)+'\n')
            # The generic viewer embeds its original data; this task uses JSON reports only.
            destination.with_suffix('.html').unlink()
            snapshots.append(snapshot); inputs.append(records)
        queries = compare_queries(*snapshots)
        old_states = {tuple(row[:3]): row[3] for q in snapshots[0]['queries'] for row in q['cells']}
        new_states = {tuple(row[:3]): row[3] for q in snapshots[1]['queries'] for row in q['cells']}
        unknown = sorted(cell for cell, state in old_states.items() if state == 'unknown')
        cutoff = snapshots[0]['evaluated_utc_s']
        witnesses, views = trace_records(inputs[0], variants[0][2], unknown, resolution, cutoff)
        top = a['source']
        gaps = [cell for i, cell in enumerate(unknown) if not witnesses[i] and views[top][i, 1]]
        gains = sorted(cell for cell in unknown if new_states[cell] == 'free')
        losses = sorted(cell for cell in old_states if old_states[cell] == 'free' and new_states[cell] == 'unknown')
        valid = valid_witnesses(inputs[1], variants[1][2], gains, resolution)
        if set(valid) != set(gains):
            raise ValueError('New free cell lacks valid measured ray traversal')
        lost_witnesses = valid_witnesses(inputs[0], variants[0][2], losses, resolution)
        target_resolved = sorted(set(gaps) & set(gains))
        result['grids'][str(resolution)] = dict(queries=queries,
            baseline_unknown_union=len(unknown), candidate_unknown_union=sum(s == 'unknown' for s in new_states.values()),
            baseline_sampling_gap_cells=gaps, targeted_gaps_cleared=target_resolved,
            unknown_to_free=gains, free_to_unknown=losses,
            gain_witnesses=[dict(cell=cell, **valid[cell]) for cell in gains],
            loss_witnesses=[dict(cell=cell, **lost_witnesses[cell]) for cell in losses if cell in lost_witnesses],
            baseline_unknown_causes=[dict(cell=cell, witnesses=list(witnesses[i].values()),
                                         usable_top_center=bool(views[top][i, 1])) for i, cell in enumerate(unknown)])
        print(folder.name, resolution, 'target gaps', len(gaps), 'cleared', len(target_resolved),
              'gained', len(gains), 'lost', len(losses), flush=True)
    (output/'comparison.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def frame_metrics(frames, start, end):
    """Reject incomplete observation rather than accepting a healthy prefix."""
    if len(frames) < 2 or frames[0]['utc_s'] > start or frames[-1]['utc_s'] < end:
        raise ValueError('Frame observations do not bracket acquisition window')
    selected = [row for row in frames if start <= row['utc_s'] <= end]
    if len(selected) < 2:
        raise ValueError('Insufficient rendered frame samples')
    wall = np.diff([r['monotonic_s'] for r in selected])
    rendered = np.diff([r['rendered_frame'] for r in selected])
    if (wall <= 0).any() or (rendered <= 0).any():
        raise ValueError('Non-increasing frame observations')
    duration = selected[-1]['monotonic_s']-selected[0]['monotonic_s']
    return dict(observed_frames=len(selected), duration_s=duration,
        achieved_fps=float(rendered.sum()/duration),
        maximum_rendered_frame_step=int(rendered.max()),
        simulation_per_wall=(selected[-1]['simulation_s']-selected[0]['simulation_s'])/duration,
        fixed_per_wall=(selected[-1]['fixed_s']-selected[0]['fixed_s'])/duration,
        frame_interval_ms=percentiles(wall*1000))


def percentiles(values):
    return dict(zip(('p50', 'p95', 'max'), map(float, np.percentile(values, (50, 95, 100))))) if len(values) else None


def analyze_passive(folder, observer):
    """Report full-window health separately from sampled processing-cost distributions."""
    _, heads, records = read_completed_capture(folder)
    mapping = analyze_live(folder, observer/'status.jsonl')
    inference = analyze_detection(folder, observer/'detections.jsonl')
    frames = [json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
    first = min(r['acquired_utc_s'] for _, r in records)
    last = max(r['acquired_utc_s']+r['capture_ms']/1000 for _, r in records)
    performance = frame_metrics(frames, first, last)
    start = max(mapping['window_start'], inference['window_start'])
    end = min(mapping['window_end'], inference['window_end'])
    statuses = [json.loads(line)['status'] for line in (observer/'status.jsonl').read_text().splitlines()]
    statuses = [row for row in statuses if row.get('session') == mapping['session'] and start <= row['published_utc_s'] <= end]
    sources = {}
    for name, head in heads.items():
        captured = [r for _, r in records if r['source'] == name and start <= r['acquired_utc_s'] <= end]
        integrated = {row['integrated'][name]['sequence']: row['integrated'][name]
                      for row in statuses if name in row['integrated']
                      and start <= row['integrated'][name]['acquired_utc_s'] <= end}
        pixels = head['width']*head['height']
        sample_bytes = pixels//16*4 if head['kind'] == 'camera' else pixels*8
        rgb_bytes = pixels*3 if any(r.get('rgb_encoding') == 'rgb8' for r in captured) else 0
        sources[name] = dict(captures=len(captured), observed_integrations=len(integrated),
            capture_ms=percentiles([r['capture_ms'] for r in captured]),
            revisit_s=percentiles(np.diff([r['acquired_utc_s'] for r in captured])),
            achieved_hz=len(captured)/(end-start) if end > start else None,
            binary_bytes_per_acquisition=sample_bytes+rgb_bytes,
            binary_bytes_per_s=(sample_bytes+rgb_bytes)*len(captured)/(end-start) if end > start else None,
            decode_ms=percentiles([r['decode_ms'] for r in integrated.values()]),
            integration_ms=percentiles([r['integration_ms'] for r in integrated.values()]))
    detection_rows = [json.loads(line)['detection'] for line in (observer/'detections.jsonl').read_text().splitlines()]
    processed = {row['sequence']: row for row in detection_rows
                 if row.get('session') == mapping['session'] and row['state'] == 'PROCESSED'
                 and start <= row['published_utc_s'] <= end}
    ages = [row['published_utc_s']-min(item['acquired_utc_s'] for item in row['integrated'].values())
            for row in statuses if all(name in row['integrated'] for name in heads)]
    return dict(mapping=mapping, inference=inference, frames=performance, sources=sources,
        common_cost_window_utc_s=[start, end],
        inference_processing_ms=percentiles([row['processing_ms'] for row in processed.values()]),
        oldest_required_age_s=percentiles(ages),
        processing_sweep_ms=percentiles([row['processing_sweep_ms'] for row in statuses]),
        snapshot_ms=percentiles([row['snapshot_ms'] for row in statuses]),
        scope='Recorded passive workload. Integration identities are sampled, not exhaustive; '
              'binary payload excludes ROS headers/JSON/TCP overhead. No flight acceptance.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pair', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--passive-observer', type=Path)
    args = parser.parse_args()
    if args.passive_observer:
        result = analyze_passive(args.pair, args.passive_observer)
        args.output.write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result, indent=2))
    else:
        compare_pair(args.pair, args.output)


if __name__ == '__main__':
    main()
