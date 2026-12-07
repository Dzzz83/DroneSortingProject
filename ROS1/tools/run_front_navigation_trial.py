#!/usr/bin/env python3
"""Closed-loop static-scene prototype over an isolated file-based test executor.

Python alone selects actions. This is not the shipping ROS command protocol.
Only initial surveyed bounds and previously certified volumes persist; new space
still requires measured range evidence. No scene obstacle layout is read.
"""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.depth_map import LocalDepthMap, MapSettings
from drone_sorting.mapping.fixed_sensors import RayObservation
from drone_sorting.mapping.local_planner import LocalPlanner, VehicleEnvelope
from drone_sorting.mapping.local_goals import LocalGoalPlanner
from analyze_front_sensor_coverage import box_cells


def vector(data):
    return np.array([data[key] for key in 'xyz'], dtype=float)


def route_supports_progress(position, destination, path):
    """Permit observed lateral bypasses as well as direct destination progress."""
    if len(path)<2:
        return False
    to_destination=destination-position
    remaining=float(np.linalg.norm(to_destination))
    if remaining<1e-6:
        return False
    displacement=np.asarray(path[-1])-position
    forward=float(np.dot(displacement,to_destination/remaining))
    lateral=float(np.linalg.norm(displacement-forward*to_destination/remaining))
    closer=remaining-np.linalg.norm(np.asarray(path[-1])-destination)>.1
    return bool(closer or (forward>=-.05 and lateral>=.5))


def forward_target(position, forward, waypoint_distance):
    if not math.isfinite(waypoint_distance) or waypoint_distance<=0:
        raise ValueError('Expected positive finite waypoint distance')
    return position+forward*min(.2,waypoint_distance)


def on_approved_segment(position, start, end):
    """An expiring action may stop partway along its approved sweep."""
    delta=end-start
    length_squared=float(np.dot(delta,delta))
    if length_squared<=1e-12 or not np.isfinite(position).all():
        return False
    fraction=float(np.dot(position-start,delta)/length_squared)
    projection=start+max(0,min(1,fraction))*delta
    return np.linalg.norm(position-projection)<.001


def trial_end_reason(failure, contact_name, arrived, elapsed, duration):
    """Arrival cannot override an execution failure, contact or exceeded bound."""
    if failure is not None:
        return failure
    if contact_name is not None:
        return 'contact:'+contact_name
    if elapsed>duration:
        return 'bounded_trial_timeout'
    if arrived:
        return 'destination_reached'
    return None


class ObservationScan:
    """Look down/up/forward at one heading, then turn the body 45 degrees."""
    def __init__(self):
        self.pitch_index=0
        self.yaw_target=None

    def next_action(self, bearing, pitch):
        for _ in range(5):
            if self.pitch_index<3:
                target=(45,-45,0)[self.pitch_index]
                if abs(target-pitch)>1:
                    return dict(mode='pitch',pitch=pitch+max(-30,min(30,target-pitch)))
                self.pitch_index+=1
            else:
                if self.yaw_target is None:
                    self.yaw_target=bearing+45
                change=(self.yaw_target-bearing+180)%360-180
                if abs(change)>1:
                    return dict(mode='yaw',yaw=(bearing+max(-15,min(15,change))+180)%360)
                self.pitch_index=0
                self.yaw_target=None
        return dict(mode='hold')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--warehouse', action='store_true')
    parser.add_argument('--static-memory', action='store_true',
                        help='Retain measured evidence for this static-scene trial; occupied wins')
    parser.add_argument('--fixed-head', action='store_true', help='Compare body yaw without sensor tilt')
    parser.add_argument('--duration',type=float,default=210,help='Bounded trial duration in seconds')
    args = parser.parse_args()
    if not 1<=args.duration<=570:
        parser.error('duration must be between 1 and 570 seconds')
    output = args.directory
    local = LocalDepthMap(MapSettings(pixel_stride=1, maximum_age=6, clear_range_evidence=True))
    envelope = VehicleEnvelope(2.1, 2.1, 1.51, 1.1)
    planner = LocalPlanner(local, envelope, max_expansions=2000)
    goals = LocalGoalPlanner(planner, radius=5, maximum_expansions=1000)
    certified = set()
    static_evidence = {}
    source_models = set()
    started = time.time()
    startup_deadline = started+90
    logs = []
    last_position = None
    distance = 0
    scans = 0
    observation_scan=ObservationScan()
    accepted_start = None
    reason = None
    pending = None
    destination = np.array([34,119.5,3] if args.warehouse else [1000,1022,3], dtype=float)
    for sequence in range(1500):
        folder = output / f'{sequence:05d}'
        deadline = startup_deadline if sequence == 0 else time.time()+30
        while not (folder/'ready').exists() and time.time()<deadline:
            if (output/'executor-complete').exists():
                break
            time.sleep(.01)
        if not (folder/'ready').exists():
            reason = 'executor_stopped_or_observation_timeout'
            break
        record = json.loads((folder/'observation.json').read_text())
        source_models.update(source['kind'] for source in record.get('sources',[]))
        now = time.time()
        position = vector(record['root'])
        forward = vector(record['forward'])
        forward[np.abs(forward)<1e-6] = 0
        forward /= np.linalg.norm(forward)
        if accepted_start is None:
            accepted_start = now
            if not record['initial_survey_clear']:
                reason = 'initial_survey_failed'
            else:
                # One declared starting region, independently surveyed by the fixture.
                # Static trial only: this prior is not re-timestamped sensor evidence.
                low=position+np.array([-3,-3,-1.75])
                high=position+np.array([3,5,1.75])
                certified.update(box_cells(local,low,high))
        if last_position is not None:
            distance += float(np.linalg.norm(position-last_position))
        last_position = position.copy()
        if pending is not None:
            # Retain the actually reached approved prefix, including expiry stops.
            # Never grant the unreached endpoint or an off-segment pose clearance.
            if on_approved_segment(position,*pending):
                low=position-np.array([2.1,2.1,1.51])
                high=position+np.array([2.1,2.1,1.1])
                certified.update(box_cells(local,low,high))
            else:
                reason='execution_deviation'
            pending = None
        reason=trial_end_reason(reason,record['contact_name'] if record['contact'] else None,
            np.linalg.norm(position-destination)<.3,now-accepted_start,args.duration)
        action={'sequence':sequence,'run':record['run'],'mode':'hold','expires':time.time()+.5}
        if reason is not None:
            action['mode']='finish'
        else:
            sources=record.get('sources') or [dict(name='front',file='rays.bin',stamp=record['stamp'],
                origin=dict(zip('xyz',map(float,position+forward*1.4))))]
            for source in sources:
                rays=np.fromfile(folder/source['file'],dtype=np.dtype(
                    [('point','<f4',(3,)),('range','<f4'),('state','u1')]))
                rays=rays[rays['state']!=0]
                observation=RayObservation(source['stamp'],tuple(vector(source['origin'])),(0,0,0,1),
                    tuple(position),rays['point'].astype(float),rays['range'].astype(float),
                    rays['state']==1,rays['state']==2)
                local.integrate(observation,time.time(),source=source['name'])
            now=time.time()
            evidence=dict(local.grid_evidence(now).items())
            if args.static_memory:
                for cell,state in evidence.items():
                    if state=='occupied' or static_evidence.get(cell)!='occupied':
                        static_evidence[cell]=state
                evidence=dict(static_evidence)
            for cell in certified:
                evidence.setdefault(cell,'free')  # External occupied measurements win.
            clearance=ObservedClearance(local,envelope,evidence)
            result=goals.plan(tuple(position),tuple(destination),now,evidence)
            has_useful_route = result.state=='READY' and route_supports_progress(position,destination,result.path)
            if has_useful_route:
                desired=np.asarray(result.path[1])-position
                desired[2]=0
                if np.linalg.norm(desired)<.01:
                    desired=destination-position
                waypoint_distance=float(np.linalg.norm(desired))
                desired/=waypoint_distance
                scans=0
            else:
                goals.goal=None
                planner.previous_path=()
                # Bounded look-around. No obstacle locations or prescribed route.
                heading=math.atan2(forward[0],forward[1])+math.radians(45)
                desired=np.array([math.sin(heading),math.cos(heading),0])
                waypoint_distance=.2
                scans+=1
            bearing=math.degrees(math.atan2(desired[0],desired[1]))
            current=math.degrees(math.atan2(forward[0],forward[1]))
            change=(bearing-current+180)%360-180
            pitch=record.get('pitch_degrees',0)
            if not has_useful_route:
                if clearance.volume_free(tuple(position)):
                    if args.fixed_head:
                        action.update(mode='yaw',yaw=(current+15+180)%360)
                    else:
                        action.update(observation_scan.next_action(current,pitch))
            elif abs(pitch)>1:
                action.update(mode='pitch',pitch=pitch+max(-30,min(30,-pitch)))
                observation_scan=ObservationScan()
            elif abs(change)>1:
                if clearance.volume_free(tuple(position)):
                    change=max(-15,min(15,change))
                    action.update(mode='yaw',yaw=(current+change+180)%360)
            else:
                target=forward_target(position,forward,waypoint_distance)
                if clearance.sweep_free(tuple(position),tuple(target)):
                    action.update(mode='move',target=dict(zip('xyz',map(float,target))))
                    pending=(position.copy(),target)
            if time.time()-record['stamp']>.45:
                action['mode']='hold'
                pending=None
            if scans>128:
                action['mode']='finish'
                reason='no_observed_route_after_bounded_scan'
            navigation_diagnostic={'planner_reason':result.reason,
                                   'current_clear':clearance.volume_free(tuple(position)),
                                   'retained_observed_cells':len(static_evidence)}
        action['expires']=min(time.time()+.5,record['stamp']+.5) if action['mode']=='move' else time.time()+.5
        logs.append({'sequence':sequence,'position':position.tolist(),'mode':action['mode'],
                     'elapsed':time.time()-accepted_start,'distance':distance,
                     'observation_age':time.time()-record['stamp'],'reason':reason})
        if action['mode']!='finish':
            logs[-1].update(navigation_diagnostic)
        with (output/'controller-progress.jsonl').open('a') as progress:
            progress.write(json.dumps(logs[-1])+'\n')
        temporary=folder/'action.tmp'
        temporary.write_text(json.dumps(action))
        temporary.replace(folder/'action.json')
        if action['mode']=='finish':
            break
    output.mkdir(parents=True,exist_ok=True)
    reason=reason or 'action_limit_reached'
    summary={'passed':reason=='destination_reached','reason':reason,'distance':distance,
             'actions':len(logs),'elapsed':time.time()-(accepted_start or started),
             'assumptions':'static scene; one surveyed start; persistent certified clearance; ideal geometric sensors',
             'source_models':sorted(source_models),
             'static_observation_memory':args.static_memory,
             'fixed_head':args.fixed_head,
             'destination':destination.tolist(),'navigation_policy':'observed_lateral_bypasses',
             'workflow':'isolated Python/Unity prototype; not shipping ROS command protocol'}
    (output/'controller-log.json').write_text(json.dumps(logs,indent=2)+'\n')
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary),flush=True)


if __name__=='__main__':
    main()
