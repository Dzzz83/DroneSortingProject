#!/usr/bin/env python3
"""Summarize recorded physical trials, independently of controller success flags."""
import argparse
from collections import Counter
import json
import math
import re
from pathlib import Path


def analyze_trial(path):
    summary=json.loads(path.read_text())
    directory=path.parent
    observations=[json.loads(item.read_text()) for item in sorted(directory.glob('[0-9]*/observation.json'))]
    logs=[json.loads(line) for line in (directory/'controller-progress.jsonl').read_text().splitlines()]
    executor_log=directory.parent/(directory.name+'-unity.log')
    text=executor_log.read_text(errors='replace') if executor_log.exists() else ''
    completion=directory/'executor-complete'
    contact_veto='Observer detected contact:' in text
    contacts=any(item['contact'] for item in observations)
    physical_clear=(bool(observations) and completion.exists() and completion.read_text()=='Observer contact: False'
                    and not contacts and not contact_veto)
    configuration=(directory/'configuration.txt').read_text()
    load_setting=re.search(r'\bloaded=(True|False)\b',configuration)
    if load_setting is None:
        raise ValueError('Missing configured load state: '+str(directory))
    loaded=load_setting.group(1)=='True'
    load_matches=bool(observations) and all(item['loaded']==loaded for item in observations)
    attachment_retained=bool(observations) and all(item['loaded'] for item in observations) if loaded else None
    survey_clear=bool(observations and observations[0]['initial_survey_clear'])
    legacy_destination=(34,119.5,3) if observations and observations[0]['root']['x']<100 else (1000,1022,3)
    destination=tuple(summary.get('destination',legacy_destination))
    last_position=tuple(observations[-1]['root'][axis] for axis in 'xyz') if observations else None
    error=math.dist(last_position,destination) if last_position is not None else None
    passed=(summary['passed'] and physical_clear and error is not None and error<.3
            and load_matches and survey_clear)
    return dict(case=directory.name,passed=passed,controller_reason=summary['reason'],
        distance_m=summary['distance'],elapsed_s=summary['elapsed'],goal_error_m=error,
        physical_contact_free=physical_clear,contact_veto=contact_veto,
        loaded=loaded,attachment_retained=attachment_retained,
        load_matches_configuration=load_matches,initial_survey_clear=survey_clear,
        actions=dict(Counter(item['mode'] for item in logs)),
        configuration=configuration,path=str(directory.resolve()))


def plot_trials(trials, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    chosen=[trial for trial in trials if trial['case'] in ('camera_barrier','nose_fixed','warehouse-lateral-1')]
    figure, axes=plt.subplots(1,len(chosen),figsize=(5*len(chosen),7),squeeze=False)
    for axis,trial in zip(axes[0],chosen):
        directory=Path(trial['path'])
        logs=[json.loads(line) for line in (directory/'controller-progress.jsonl').read_text().splitlines()]
        warehouse=trial['case']=='warehouse-lateral-1'
        offset=0 if warehouse else 1000
        x=[item['position'][0]-offset for item in logs]
        y=[item['position'][1]-offset for item in logs]
        if warehouse:
            layout=json.loads(Path('ROS1/package/config/course_maps/two_warehouse.json').read_text())
            for shape in layout['shapes']:
                if shape.get('z_max',0)<1.49 or shape.get('z_min',0)>4.1 or len(shape['points'])<3:
                    continue
                axis.add_patch(Polygon([(p['x'],p['y']) for p in shape['points']],fill=False,
                                       edgecolor='#596574',alpha=.25,linewidth=.4))
        else:
            axis.add_patch(Rectangle((-1,9.5),4,1,color='#596574',label='Barrier (evaluation geometry)'))
        axis.plot(x,y,color='#147b75',linewidth=2,label='Recorded drone root')
        axis.scatter([34,34] if warehouse else [0,0],[50,119.5] if warehouse else [0,22],
                     c=['#254ea1','#c37713'],s=45,zorder=3)
        axis.annotate('Start',(34,50) if warehouse else (0,0),xytext=(5,-12),textcoords='offset points',fontsize=8)
        axis.annotate('Destination',(34,119.5) if warehouse else (0,22),xytext=(5,5),textcoords='offset points',fontsize=8)
        title={'camera_barrier':'Front finite-depth model','nose_fixed':'Single fixed front range sensor',
               'warehouse-lateral-1':'Loaded warehouse navigation'}[trial['case']]
        outcome='Reached destination' if trial['passed'] else (
            'Stopped at time bound' if trial['controller_reason']=='bounded_trial_timeout' else 'Held before destination')
        axis.set(xlim=(20,50) if warehouse else (-8,8),ylim=(45,125) if warehouse else (-3,27),
                 xlabel='ROS X (m)' if warehouse else 'X from start (m)',ylabel='ROS Y (m)' if warehouse else 'Y from start (m)',
                 title=title+'\n'+outcome)
        axis.set_aspect('equal'); axis.grid(alpha=.2); axis.legend(fontsize=8,loc='upper left')
    figure.suptitle('Actual closed-loop simulator paths — static scene, surveyed start, ideal sensors')
    figure.tight_layout(); figure.savefig(output,dpi=160); plt.close(figure)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,action='append',default=[])
    parser.add_argument('--trial',type=Path,action='append',default=[])
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--plot',type=Path)
    args=parser.parse_args()
    paths=[path for root in args.root for path in sorted(root.glob('*/summary.json'))]
    paths.extend(trial/'summary.json' for trial in args.trial)
    if not paths:
        parser.error('Supply at least one completed trial or trial root')
    trials=[analyze_trial(path) for path in paths]
    args.output.write_text(json.dumps(dict(trials=trials),indent=2)+'\n')
    for trial in trials:
        print(trial['case'],trial['passed'],round(trial['distance_m'],2),round(trial['elapsed_s'],1),
              trial['controller_reason'],'contact_free='+str(trial['physical_contact_free']))
    if args.plot:
        plot_trials(trials,args.plot)


if __name__=='__main__':
    main()
