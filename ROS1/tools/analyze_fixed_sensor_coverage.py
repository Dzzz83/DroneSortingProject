#!/usr/bin/env python3
"""Replay fixed sensor captures through production decoders/map/planner, without ROS motion."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header

from drone_sorting.mapping.fixed_sensors import decode_lidar, decode_package_depth
from drone_sorting.mapping.observations import vector
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope


def pose(data, position_key, rotation_key, stamp):
    message = PoseStamped(header=Header(stamp=stamp, frame_id='warehouse'))
    for name in 'xyz':
        setattr(message.pose.position, name, data[position_key][name])
    for name in 'xyzw':
        setattr(message.pose.orientation, name, data[rotation_key][name])
    return message


def read_case(folder):
    observations = []
    statuses = []
    for index in range(4):
        metadata = json.loads((folder/f'lidar-{index}.json').read_text())
        stamp = rospy.Time(metadata['seconds'], metadata['nanoseconds'])
        cloud = PointCloud2(header=Header(stamp=stamp, frame_id='lidar_link'),
            height=32, width=128, point_step=16, row_step=2048,
            fields=[PointField(name=name, offset=offset, datatype=kind, count=1)
                    for name, offset, kind in [('x',0,7),('y',4,7),('z',8,7),('return_state',12,2)]],
            data=(folder/f'lidar-{index}.bin').read_bytes())
        observation = decode_lidar(cloud, metadata, stamp.to_sec(), .5,
                                   metadata['session'], metadata['reset_sequence'])
        observations.append(('lidar', observation))
        statuses.extend(np.frombuffer(bytes(cloud.data), dtype='u1')[12::16].tolist())
    data = json.loads((folder/'camera.json').read_text())
    stamp = rospy.Time(data['seconds'], data['nanoseconds'])
    header = Header(stamp=stamp, frame_id='package_camera_optical')
    depth = Image(header=header,width=800,height=600,step=3200,encoding='32FC1',
                  data=(folder/'camera.depth.f32').read_bytes())
    info = CameraInfo(header=header,width=800,height=600,distortion_model='plumb_bob',
                      D=[0.]*5,K=data['intrinsics'])
    observation = decode_package_depth(depth,info,pose(data,'position','rotation',stamp),
        pose(data,'root','body_rotation',stamp),stamp.to_sec(),.5,data.get('self_geometry'))
    observations.append(('package',observation))
    return sorted(observations,key=lambda item:item[1].stamp),statuses,data


def write_projection(path, observations, root):
    colors = {'lidar':'#1769aa','package':'#d16a00'}
    elements = ['<svg xmlns="http://www.w3.org/2000/svg" width="900" height="500" viewBox="0 0 900 500">',
                '<rect width="900" height="500" fill="white"/>',
                '<text x="20" y="25">Measured surfaces: blue LiDAR, orange camera. XY left; XZ right.</text>']
    for source, observation in observations:
        points, _, hits = observation.sampled_rays(8,False)
        for p in points[hits][::8]:
            for offset, vertical in ((225,1),(675,2)):
                x=offset+(p[0]-root[0])*18
                y=270-(p[vertical]-root[vertical])*18
                if offset-210<x<offset+210 and 45<y<480:
                    elements.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="1" fill="{colors[source]}"/>')
    for x in (225,675):
        elements.append(f'<circle cx="{x}" cy="270" r="5" fill="black"/>')
    elements.append('</svg>')
    path.write_text('\n'.join(elements))


def analyze(folder, config):
    settings=MapSettings(**{**{key:config[key] for key in MapSettings.__dataclass_fields__ if key in config},
                            'clear_range_evidence':True})
    summaries=[]
    for case in sorted(folder.glob('loaded-*-pose-*-step-*')):
        observations,states,camera=read_case(case)
        root=vector(camera['root'])
        loaded=case.name.startswith('loaded-1-')
        envelope=VehicleEnvelope(*config['planner_carried_envelope' if loaded else 'planner_envelope'])
        bounds=tuple(v+root[i//2] for i,v in enumerate(config['carried_package_box'])) if loaded else None
        output=dict(case=case.name,root=root,loaded=loaded,camera_capture_ms=camera['capture_ms'],
                    lidar_returns={name:states.count(index) for index,name in enumerate(('invalid','hit','clear','self'))},
                    modes={})
        for mode in ('lidar','package','combined'):
            local=LocalDepthMap(settings)
            started=time.perf_counter()
            selected=[(source,obs) for source,obs in observations if mode=='combined' or source==mode]
            now=max(obs.stamp for _,obs in selected)
            for source,observation in selected:
                local.integrate(observation,now,attached_bounds=bounds,source=source)
            planner=LocalPlanner(local,envelope,config['planner_max_expansions'],allow_vertical=True)
            evidence=local.grid_evidence(now)
            diagnostic=planner.clearance_diagnostics(root,now,evidence=evidence)
            plans={}
            for name,shift in (('forward',(0,.5,0)),('back',(0,-.5,0)),
                               ('left',(-.5,0,0)),('right',(.5,0,0)),('up',(0,0,.5))):
                goal=tuple(a+b for a,b in zip(root,shift))
                result=planner.plan(root,goal,now,evidence=evidence)
                plans[name]=dict(state=result.state,reason=result.reason)
            output['modes'][mode]=dict(clearance=diagnostic,plans=plans,
                probes={name:local.state_at(tuple(a+b for a,b in zip(root,shift)),now)
                    for name,shift in (('above',(0,0,1.25)),('low_front',(0,1.75,-1)),
                        ('low_rear',(0,-1.75,-1)),('low_left',(-1.75,0,-1)),('low_right',(1.75,0,-1)))},
                processing_ms=(time.perf_counter()-started)*1000,
                acquisition_span_seconds=now-min(obs.stamp for _,obs in selected))
        camera_observation=observations[-1][1]
        points,_,hits=camera_observation.sampled_rays(8,False)
        points=points[hits]
        output['camera_sampled_returns']=len(points)
        output['camera_floor_returns']=int((points[:,2]<.25).sum())
        if len(points):
            nearest=points[np.argmin(np.linalg.norm(points-np.asarray(vector(camera['gripper'])),axis=1))]
            output['nearest_visible_gripper_surface_distance']=float(np.linalg.norm(nearest-vector(camera['gripper'])))
        write_projection(case/'surfaces.svg',observations,root)
        summaries.append(output)
    if not summaries:
        raise ValueError('No fixed-sensor captures found')
    return summaries


def classify_unknown(local, planner, root, now, cells, evidence):
    """Offline evaluation labels, never evidence supplied to navigation.

    FOV/occlusion labels concern voxel-centre test rays, not proof about the
    entire cell. Only collider_interior checks all eight corners in one solid.
    Pruned history cannot distinguish expired cells from never observed cells.
    """
    labels = {(cell['x'], cell['y'], cell['z']): cell for cell in cells}
    counts = Counter()
    for cell in planner.envelope_cells(root):
        if evidence.get(cell) is not None:
            continue
        label = labels.get(cell)
        if label is None:
            counts['not_classified'] += 1
        elif label['collider_interior']:
            counts['whole_cell_in_collision_solid'] += 1
        elif cell in local.cells and now-max(local.cells[cell]) > local.settings.maximum_age:
            counts['retained_expired'] += 1
        else:
            sources = {label['lidar'], label['camera']}
            if sources == {'outside_fov_or_minimum_range'}:
                counts['outside_both_fov_or_minimum_range'] += 1
            elif 'unsampled_or_resolution' in sources:
                counts['sampling_or_missing_or_pruned'] += 1
            elif 'self_occlusion' in sources:
                counts['self_occlusion'] += 1
            else:
                counts['external_occlusion'] += 1
    return dict(counts)


def analyze_yaw(folder, config):
    settings = MapSettings(**{**{key:config[key] for key in MapSettings.__dataclass_fields__ if key in config},
                              'clear_range_evidence':True})
    groups = {}
    for case in sorted(folder.glob('loaded-*-pose-*-step-*')):
        observations, _states, camera = read_case(case)
        key = case.name.rsplit('-step-', 1)[0]
        groups.setdefault(key, []).append((observations, camera))
    results = []
    for name, captures in groups.items():
        local = LocalDepthMap(settings)
        loaded = name.startswith('loaded-1-')
        envelope = VehicleEnvelope(*config['planner_carried_envelope' if loaded else 'planner_envelope'])
        root = vector(captures[0][1]['root'])
        planner = LocalPlanner(local, envelope, allow_vertical=True)
        # A deliberately optimistic upper bound: union every measured free cell
        # across headings, without ageing, with every occupied return winning.
        # It is a diagnostic only; production uses the normally aged map below.
        ever_free, ever_occupied = set(), set()
        headings = []
        first_evidence = None
        for observations, camera in captures:
            for source, observation in observations:
                # Do not apply the world-axis carried box at arbitrary yaw.
                # Camera self endpoints already terminate at actual measured geometry.
                local.integrate(observation, observation.stamp, source=source)
                evidence = local.grid_evidence(observation.stamp)
                for cell, state in evidence.items():
                    (ever_free if state == 'free' else ever_occupied).add(cell)
            now = max(obs.stamp for _, obs in observations)
            evidence = local.grid_evidence(now)
            if first_evidence is None:
                first_evidence = dict(evidence.items())
            diagnostic = planner.clearance_diagnostics(root, now, evidence=evidence)
            headings.append(dict(unity_yaw_degrees=camera['unity_yaw_degrees'], stamp=now,
                clearance=diagnostic,
                unknown_categories=classify_unknown(local, planner, root, now,
                    camera['clearance_cells'], evidence)))
        optimistic = {cell:'free' for cell in ever_free}
        optimistic.update({cell:'occupied' for cell in ever_occupied})
        sweep_envelope = VehicleEnvelope(np.hypot(envelope.half_x, envelope.half_y),
            np.hypot(envelope.half_x, envelope.half_y), envelope.below, envelope.above)
        sweep_planner = LocalPlanner(local, sweep_envelope)
        optimistic_diagnostic = planner.clearance_diagnostics(root, now, evidence=optimistic)
        results.append(dict(case=name, loaded=loaded, root=root, headings=headings,
            acquisition_span_seconds=now-captures[0][0][0][1].stamp,
            optimistic_unaged_clearance=optimistic_diagnostic,
            optimistic_unaged_unknown_categories=classify_unknown(local, planner, root, now,
                camera['clearance_cells'], optimistic),
            first_turn_enclosing_clearance=sweep_planner.clearance_diagnostics(root,
                headings[0]['stamp'], evidence=first_evidence)))
    if not results:
        raise ValueError('No yaw captures found')
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--yaw-study',action='store_true')
    args=parser.parse_args()
    config=yaml.safe_load(args.config.read_text())
    result=(analyze_yaw if args.yaw_study else analyze)(args.input,config)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    if args.yaw_study:
        for case in result:
            print(case['case'], 'aged_unknown',case['headings'][-1]['clearance']['unknown'],
                  'optimistic_unaged_unknown',case['optimistic_unaged_clearance']['unknown'])
        return
    for case in result:
        print(case['case'],case['lidar_returns'],
              {mode:(value['clearance']['unknown'],value['clearance']['occupied'])
               for mode,value in case['modes'].items()},'floor_returns',case['camera_floor_returns'])


if __name__=='__main__':
    main()
