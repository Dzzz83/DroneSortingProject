#!/usr/bin/env python3
"""Replay declared study captures and report calibration/coverage inputs; no flight."""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
import re
from pathlib import Path

import numpy as np

from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.study_capture import CaptureReadiness, validate_configuration
from drone_sorting.mapping.study_transport import transport_stride
from drone_sorting.mapping.observations import rotate, vector
from drone_sorting.mapping.study_geometry import AssemblyShape, StartupBay, check_sweep


def read_records(folder, heads):
    records = []
    for path in folder.glob('*.json'):
        if not re.fullmatch(r'[a-z0-9_-]+-[0-9]{6,}', path.stem):
            continue
        record = json.loads(path.read_text())
        source, sequence = record['source'], record['sequence']
        if source not in heads or path.stem != source+'-'+format(sequence, '06d'):
            raise ValueError('Capture filename and source/sequence disagree')
        records.append((path, record))
    return sorted(records, key=lambda item: item[1]['acquired_utc_s'])


def calibration_errors(observation):
    """Evaluator-only known wall/floor planes from StudySensorCaptureVerification.

    This geometry never enters the decoder or evidence map. Compare measured
    surface ranges against independent ray/plane intersections, away from edges.
    Self returns and invalid rays are deliberately not promoted to surface hits.
    """
    errors = {}
    directions = (observation.points-observation.position)/observation.ranges[:, None]
    # The known placement support can interrupt a floor ray. Exclude its slab
    # intersections rather than reporting its real surface as a floor error.
    support_entry = np.full(len(directions), -np.inf)
    support_exit = np.full(len(directions), np.inf)
    for axis, minimum, maximum in zip(range(3), (-195, -201, 0), (-193, -199, .5)):
        parallel = np.abs(directions[:, axis]) < 1e-9
        near = np.full(len(directions), -np.inf)
        far = np.full(len(directions), np.inf)
        np.divide(minimum-observation.position[axis], directions[:, axis], out=near, where=~parallel)
        np.divide(maximum-observation.position[axis], directions[:, axis], out=far, where=~parallel)
        support_entry = np.maximum(support_entry, np.minimum(near, far))
        support_exit = np.minimum(support_exit, np.maximum(near, far))
        if not minimum <= observation.position[axis] <= maximum:
            support_exit[parallel] = -np.inf
    support_blocks = (support_entry > 0) & (support_entry <= support_exit)
    # Axis, coordinate, rectangle in other two axes; ROS warehouse metres.
    planes = [('wall', 1, -204.9, (0, 2), (-205.9, .1), (-194.1, 5.9)),
              ('floor', 2, 0., (0, 1), (-239.9, -239.9), (-160.1, -160.1))]
    for name, axis, coordinate, others, low, high in planes:
        component = directions[:, axis]
        distance = np.full(len(component), np.inf)
        np.divide(coordinate-observation.position[axis], component, out=distance, where=np.abs(component) > 1e-6)
        endpoint = np.asarray(observation.position)+directions*np.where(np.isfinite(distance), distance, 0)[:, None]
        selected = (np.isfinite(distance) & (distance > 0) & observation.hits
                    & (endpoint[:, others] >= low).all(axis=1) & (endpoint[:, others] <= high).all(axis=1))
        selected &= ~(support_blocks & (support_entry < distance))
        # The other fixture plane can be closer. A floor ray crossing the wall
        # before reaching the floor belongs to the wall check instead.
        if name == 'floor':
            selected &= endpoint[:, 1] > -204.8
        else:
            selected &= endpoint[:, 2] > .1
        measured_error = np.abs(observation.ranges[selected]-distance[selected])
        errors[name] = dict(samples=len(measured_error), maximum_error_m=float(measured_error.max()) if len(measured_error) else None)
    return errors


def maneuver_screen(shape, record, evidence, resolution, bay):
    position = np.asarray(vector(record['root']))
    rotation = np.asarray(vector(record['body_rotation'], 'xyzw'))
    current_envelope = shape.swept_cells(position, rotation, position, rotation, resolution, margin=0)
    forward = rotate([(1, 0, 0)], rotation)[0]
    # Next +45 Unity yaw is -45 ROS world Z rotation (handedness reflection).
    angle = -np.pi/8
    delta_vector = np.array((0, 0, np.sin(angle)))
    body_vector = rotation[:3]
    turned = np.concatenate((np.cos(angle)*body_vector + rotation[3]*delta_vector + np.cross(delta_vector, body_vector),
                              [np.cos(angle)*rotation[3]-np.dot(delta_vector, body_vector)]))
    result = {}
    for name, endpoint, orientation in [('forward_025m', position+.25*forward, rotation),
                                         ('yaw_45deg', position, turned)]:
        cells = shape.swept_cells(position, rotation, endpoint, orientation, resolution)
        with_bay = check_sweep(cells, evidence, resolution, bay) if bay else None
        if with_bay is not None:
            contained = shape.fits_bay(position, endpoint, .25, bay)
            with_bay['continuous_sweep_inside_bay'] = contained
            if contained and not with_bay['occupied']:
                # Exact containment proves required solid clearance despite
                # coarse cells crossing the boundary. Do not export them as free.
                with_bay['unknown_voxels_resolved_by_containment'] = with_bay['unknown']
                with_bay['clear'] = True
                with_bay['unknown'] = 0
                with_bay['unknown_samples'] = []
        sensor_only = check_sweep(cells, evidence, resolution)
        # This only diagnoses unknown blockers. The conservative current envelope
        # includes boundary voxels/open component-box corners and is not a free prior.
        current_unknown = sum(evidence.get(cell) not in ('free', 'occupied') for cell in cells & current_envelope)
        sensor_only.update(unknown_in_current_envelope=int(current_unknown),
                           unknown_outside_current_envelope=sensor_only['unknown']-int(current_unknown))
        result[name] = dict(sensor_only=sensor_only, with_surveyed_startup_bay=with_bay)
    return result


def verify_response(response, physical):
    for key in ('requested_speed_m_s', 'actual_brake_speed_m_s', 'stop_displacement_m', 'stop_wall_s', 'stop_simulation_s'):
        if not math.isfinite(response[key]) or response[key] < 0:
            raise ValueError('Invalid response metric: '+key)
    requested = response['requested_speed_m_s']
    if (abs(requested-.5) > 1e-6 or response['actual_brake_speed_m_s'] < requested-.025-1e-5
            or response['actual_brake_speed_m_s'] > math.hypot(requested+.025, .05)+1e-5):
        raise ValueError('Response did not reach its frozen speed window')
    braking = [sample['flight'] for sample in physical if sample['flight']['reason'] == 'study_response']
    if not braking or not braking[-1]['stopped']:
        raise ValueError('Response has no independently observed settled brake')
    positions = np.array([vector(sample['position']) for sample in braking])
    start = np.asarray(vector(response['brake_start_ros']))
    velocities = np.array([vector(sample['linear_velocity']) for sample in braking])
    rates = np.array([vector(sample['angular_velocity']) for sample in braking])
    if not all(np.isfinite(values).all() for values in (positions, start, velocities, rates)):
        raise ValueError('Nonfinite physical braking trace')
    measured = float(np.linalg.norm(positions-start, axis=1).max())
    if abs(measured-response['stop_displacement_m']) > .002:
        raise ValueError('Reported braking distance disagrees with physical trace')
    if (np.linalg.norm(velocities[-1]) > .05001 or np.linalg.norm(rates[-1]) > math.radians(2)+1e-5
            or abs(np.linalg.norm(velocities[0])-response['actual_brake_speed_m_s']) > .005):
        raise ValueError('Physical braking speed does not match report/settled state')
    simulation_duration = braking[-1]['simulation_time_s']-braking[0]['simulation_time_s']
    wall_duration = braking[-1]['stamp_utc_s']-braking[0]['stamp_utc_s']
    if (not math.isfinite(simulation_duration) or not math.isfinite(wall_duration)
            or abs(simulation_duration-response['stop_simulation_s']) > .02
            or abs(wall_duration-response['stop_wall_s']) > .02):
        raise ValueError('Reported braking duration disagrees with physical trace')
    tilts = []
    for sample in braking:
        rotation = np.asarray(vector(sample['orientation'], 'xyzw'))
        if not np.isfinite(rotation).all() or abs(np.linalg.norm(rotation)-1) > .001:
            raise ValueError('Invalid physical braking orientation')
        rotation /= np.linalg.norm(rotation)
        up = rotate([(0, 0, 1)], rotation)[0]
        tilts.append(math.degrees(math.acos(float(np.clip(up[2], -1, 1)))))
    horizontal = velocities[0, :2]
    if np.linalg.norm(horizontal) < .1:
        raise ValueError('Braking probe lacks horizontal approach velocity')
    sideways = np.array((-horizontal[1], horizontal[0]))/np.linalg.norm(horizontal)
    displacement = positions-start
    return dict(response, independent_stop_displacement_m=measured,
                maximum_braking_tilt_degrees=max(tilts),
                maximum_braking_cross_track_m=float(np.abs(displacement[:, :2] @ sideways).max()),
                maximum_braking_height_deviation_m=float(np.abs(displacement[:, 2]).max()))


def read_completed_capture(folder):
    result = (folder/'capture-result.txt').read_text().splitlines()[0]
    if not result.startswith('exit=0 captures='):
        raise ValueError('Capture did not complete successfully')
    expected_count = int(result.split('captures=')[1])
    configuration = json.loads((folder/'configuration.json').read_text())
    heads = validate_configuration(configuration)
    records = read_records(folder, heads)
    if not records:
        raise ValueError('No study acquisitions')
    if len(records) != expected_count:
        raise ValueError('Incomplete capture record set')
    return configuration, heads, records


def verify_physical_trace(physical, first, completed):
    if not physical:
        raise ValueError('Missing independent physical trace')
    if (physical[0]['flight']['stamp_utc_s'] > first['acquired_utc_s']
            or physical[-1]['flight']['stamp_utc_s'] < completed):
        raise ValueError('Physical trace does not cover acquisition window')
    for sample in physical:
        flight = sample['flight']
        if (flight['unity_session_id'] != first['session'] or flight['reset_sequence'] != first['reset_sequence']
                or sample['attached'] != first['loaded'] or sample['collision'] or flight['state'] == 'FAULT'
                or not 0 <= sample['joint_error_m'] <= .01
                or not 0 <= sample.get('joint_angle_error_degrees', 0) <= .5):
            raise ValueError('Physical capture trace failed')


def replay_settings(map_radius=8., map_resolution=.25, *, camera_stride=4, history_s=6, accelerated=False):
    """Replay history is independent of the acquisition freshness check."""
    return MapSettings(resolution=map_resolution, radius=map_radius, pixel_stride=camera_stride,
                       maximum_age=history_s, clear_range_evidence=True, accelerated_rays=accelerated)


def analyze(folder, map_radius=8., map_resolution=.25, clearance_output=None, *,
            camera_stride=4, history_s=6, accelerated=False, transport_sampling=False, cylinder_survey=None):
    configuration, heads, records = read_completed_capture(folder)
    strides = {name: transport_stride(head) if transport_sampling else camera_stride
               for name, head in heads.items() if head['kind'] == 'camera'}
    first = records[0][1]
    readiness = CaptureReadiness(configuration, first['session'], first['reset_sequence'])
    local = LocalDepthMap(replay_settings(map_radius, map_resolution, camera_stride=camera_stride,
                                          history_s=history_s, accelerated=accelerated))
    geometry_path = folder/'assembly-geometry.json'
    shape = AssemblyShape.from_capture(json.loads(geometry_path.read_text()), first['session'],
                                       first['reset_sequence'], first['loaded']) if geometry_path.exists() else None
    bay_path = folder/'startup-bay.json'
    bay_record = json.loads(bay_path.read_text()) if bay_path.exists() else None
    phase_counts, maneuver_checks = {}, {}
    sources = {name: dict(captures=0, sampled_rays=0, surface_rays=0, clear_rays=0,
                          maximum_capture_ms=0., maximum_revisit_s=0., last_stamp=None,
                          calibration={})
               for name in heads}
    maximum_required_age = 0.
    maximum_ready_required_age = 0.
    unready_after_startup = 0
    ready_count = 0
    for path, record in records:
        samples = np.frombuffer(path.with_suffix('.f32').read_bytes(), dtype='<f4')
        states = None if record['kind'] == 'camera' else np.frombuffer(path.with_suffix('.states').read_bytes(), dtype='u1')
        # Offline replay validates acquisition; timing below includes capture cost only,
        # and does not pretend to measure live transport/planning/command latency.
        observation = readiness.accept(record, samples, states, record['acquired_utc_s'], .5,
                                       camera_stride=strides.get(record['source'], 1))
        if record['loaded'] != first['loaded']:
            raise ValueError('Mixed attachment states need separate capture runs')
        local.integrate(observation, observation.stamp)
        source = sources[record['source']]
        phase = record.get('phase', 'stationary')
        phase_counts[phase] = phase_counts.get(phase, 0)+1
        source['captures'] += 1
        source['sampled_rays'] += len(observation.points)
        source['surface_rays'] += int(observation.hits.sum())
        source['clear_rays'] += int(observation.clear_range.sum())
        source['maximum_capture_ms'] = max(source['maximum_capture_ms'], record['capture_ms'])
        for plane, check in calibration_errors(observation).items():
            total = source['calibration'].setdefault(plane, dict(samples=0, maximum_error_m=0.))
            total['samples'] += check['samples']
            if check['maximum_error_m'] is not None:
                total['maximum_error_m'] = max(total['maximum_error_m'], check['maximum_error_m'])
        if source['last_stamp'] is not None:
            source['maximum_revisit_s'] = max(source['maximum_revisit_s'], observation.stamp-source['last_stamp'])
        source['last_stamp'] = observation.stamp
        completed = observation.stamp+record['capture_ms']/1000
        oldest = readiness.oldest_required_stamp(completed, .5, record['loaded'])
        required = [name for name, head in heads.items() if head['required']]
        if all(name in readiness.latest for name in required):
            maximum_required_age = max(maximum_required_age, completed-min(readiness.latest[name].stamp for name in required))
            if oldest is None:
                unready_after_startup += 1
        if oldest is not None:
            ready_count += 1
            maximum_ready_required_age = max(maximum_ready_required_age, completed-oldest)
        if shape is not None and phase.startswith('yaw-settled-') and record['source'] == configuration['sources'][-1]['id']:
            bay = StartupBay.from_capture(bay_record, first['session'], first['reset_sequence'],
                                          configuration['id'], completed) if bay_record else None
            maneuver_checks[phase] = maneuver_screen(shape, record, local.grid_evidence(completed),
                                                     local.settings.resolution, bay)
    final = records[-1][1]
    now = final['acquired_utc_s']+final['capture_ms']/1000
    oldest = readiness.oldest_required_stamp(now, .5, final['loaded'])
    if shape is not None:
        maneuver_checks["final_pose"] = maneuver_screen(
            shape, final, local.grid_evidence(now), local.settings.resolution, None)
    physical = [json.loads(line) for line in (folder/'physical.jsonl').read_text().splitlines()]
    verify_physical_trace(physical, first, now)
    response_path = folder/'response.json'
    response = json.loads(response_path.read_text()) if response_path.exists() else None
    if response:
        response = verify_response(response, physical)
    calibration_passed = all(
        sum(check['samples'] for check in source['calibration'].values()) > 0
        and all(check['maximum_error_m'] <= .01 for check in source['calibration'].values())
        for source in sources.values())
    if clearance_output is not None:
        if shape is None:
            raise ValueError("Clearance export requires recorded assembly geometry")
        from study_clearance_export import export_clearance
        export_clearance(clearance_output, configuration, records, shape, local, now)
    configuration_hash = hashlib.sha256((folder/"configuration.json").read_bytes()).hexdigest()
    comparison = None
    if cylinder_survey is not None:
        if shape is None or not transport_sampling:
            raise ValueError('Cylinder comparison requires assembly geometry and transport sampling')
        from study_cylinder import compare
        comparison = compare(
            json.loads(cylinder_survey.read_text()), shape, final, local.grid_evidence(now),
            map_resolution, configuration_hash)
    report = dict(configuration=configuration['id'], session=first['session'],
                configuration_sha256=configuration_hash,
                map_settings=asdict(local.settings), camera_strides=strides,
                reset_sequence=first['reset_sequence'], loaded=first['loaded'],
                sources=sources, required_sources_ready_at_end=oldest is not None,
                readiness_samples=ready_count, maximum_ready_required_age_s=maximum_ready_required_age,
                maximum_required_age_s=maximum_required_age, unready_samples_after_startup=unready_after_startup,
                calibration_passed=calibration_passed, calibration_tolerance_m=.01,
                physical_samples=len(physical), maximum_joint_error_m=max(sample['joint_error_m'] for sample in physical),
                maximum_joint_angle_error_degrees=max(sample['joint_angle_error_degrees'] for sample in physical)
                if all('joint_angle_error_degrees' in sample for sample in physical) else None,
                response=response,
                map_radius_m=local.settings.radius, map_resolution_m=local.settings.resolution,
                final_evidence=local.grid_evidence(now).counts(),
                phase_counts=phase_counts, maneuver_screening=maneuver_checks,
                scope='ideal geometric capture/replay and conservative maneuver screening; '
                      'no dynamic stop/admission, sensor technology validation or whole-job acceptance')
    if comparison is not None:
        report['cylinder_comparison'] = comparison
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--map-radius', type=float, default=8., help='Declared horizontal replay window radius in metres')
    parser.add_argument('--map-resolution', type=float, default=.25, help='Replay voxel size in metres')
    sampling = parser.add_mutually_exclusive_group()
    sampling.add_argument('--transport-sampling', action='store_true', help='Use each configured camera depth stride')
    sampling.add_argument('--camera-stride', type=int, default=4, help='Pixel step on each axis of saved depth images')
    parser.add_argument('--history-s', type=float, default=6, help='Offline map evidence lifetime in seconds')
    parser.add_argument('--accelerated-rays', action='store_true', help='Require the Catkin native ray traversal kernel')
    parser.add_argument('--clearance-output', type=Path, help='Export actual required cells for measured-data inspection')
    parser.add_argument('--cylinder-survey', type=Path, help='Compare unloaded v10 shapes using Unity survey JSON')
    parser.add_argument('--summary', action='store_true', help='Print compact results; --output still saves the complete report')
    args = parser.parse_args()
    result = analyze(args.folder, args.map_radius, args.map_resolution, args.clearance_output,
                     camera_stride=args.camera_stride, transport_sampling=args.transport_sampling,
                     history_s=args.history_s, accelerated=args.accelerated_rays, cylinder_survey=args.cylinder_survey)
    report = json.dumps(result, indent=2)
    if args.output:
        args.output.write_text(report+'\n')
    if args.summary:
        print(json.dumps({key: result[key] for key in ('configuration', 'loaded', 'calibration_passed',
            'maximum_required_age_s', 'unready_samples_after_startup', 'physical_samples',
            'maximum_joint_error_m', 'maximum_joint_angle_error_degrees', 'response')}, indent=2))
        for phase, checks in result['maneuver_screening'].items():
            print(phase, {name: dict(sensor_clear=check['sensor_only']['clear'],
                                    bay_clear=check['with_surveyed_startup_bay']['clear']
                                    if check['with_surveyed_startup_bay'] else None)
                          for name, check in checks.items()})
    else:
        print(report)


if __name__ == '__main__':
    main()
