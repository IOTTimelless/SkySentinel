"""Reduce independent ULog transitions and raw injection observations."""
from pathlib import Path
import json
import sys
import math
from m063_ulog import records


def summarize(folder):
    samples=[json.loads(s) for s in (folder/'fault.jsonl').read_text().splitlines()]
    t0=samples[1]['clock0']
    values={}
    changes=[]
    pos=[]
    ev_rejections=[]
    for topic,row in records(next(folder.glob('runtime/px4/log/*/*.ulg')),{'vehicle_status','failsafe_flags','vehicle_land_detected','estimator_status_flags','vehicle_local_position','estimator_aid_src_ev_pos'}):
        t=row['timestamp']/1e6
        if t<t0-.75:continue
        if topic=='estimator_aid_src_ev_pos' and row['innovation_rejected']:
            ev_rejections.append([t,row['observation_1'],row['innovation_1'],row['test_ratio_1']])
        if topic=='vehicle_local_position':
            pos.append([row[k] for k in ('x','y','z')])
        for key in ('arming_state','nav_state','failsafe','manual_control_signal_lost','offboard_control_signal_lost','local_position_invalid','landed','cs_ev_pos','reject_hor_pos'):
            if key in row and values.get(key)!=row[key]:
                changes.append([round(t-t0,4),key,row[key]])
                values[key]=row[key]
    events=[]
    gt=[]
    for line in next(folder.glob('*_telemetry.jsonl')).open():
        r=json.loads(line)
        if r['stream']=='fsm_state':events.append([r['sim_stamp_ns']/1e9,r['payload']['state'],r['payload']['reason']])
        if r['stream']=='gt_pose' and r['sim_stamp_ns']/1e9>=t0:gt.append(r['payload']['xyz'])
    instance=json.loads((folder/'instance.json').read_text())
    data=dict(parameter_readback=instance.get('loss_action'),hover_readback=instance.get('hover'),trial=folder.name,metadata=json.loads(next(folder.glob('*_metadata.json')).read_text()),
        config=json.loads((folder/'instance.json').read_text())['config'],t0=t0,
        markers=[[s['event'],round(s['wall'],3),s['sim']] for s in samples if s['event']!='observe'],
        initial={k:samples[0]['status'][k] for k in ('arming_state','nav_state','failsafe')},
        changes=changes,final=values,events=events,gt_end=gt[-1],max_xy_from_pad=max(math.dist(p[:2],[4,14]) for p in gt),
        max_local_step=max((math.dist(a,b) for a,b in zip(pos,pos[1:])),default=None),
        px4_log=[s.strip() for s in (folder/'runtime/px4.log').read_text().splitlines() if any(x in s for x in ('Failsafe','Matching flight','Landing detected','Disarmed','invalid setpoints'))])
    data['ev_rejections_time_east_innovation_ratio']=ev_rejections
    data['setpoint_stamps_us']=sorted({int(s['sp']['timestamp']) for s in samples if 'timestamp' in s['sp']})
    data['gt_bounds']=[[min(axis),max(axis)] for axis in zip(*gt)]
    print(folder.name,data['markers'],[c for c in changes if c[0]>=0],data['gt_end'],data['max_local_step'])
    (folder/'fault_score.json').write_text(json.dumps(data,indent=2)+'\n')


if __name__=='__main__':
    for name in sys.argv[1:]:summarize(Path('logs/m063')/name)
