"""Offline bounds on recorded IMU tracks. Never imported by the controller."""
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET
import numpy as np
from m061r1.geometry import pose, compose, aabb, vehicle_radius


def contact_summary(path):
    from collections import Counter
    import re
    # Gazebo prints one top-level stamp per message, after all nested contacts.
    raw=path.read_text(errors='replace')
    pairs=Counter()
    intervals=[]
    stamps=[]
    start=0
    hit_stamps=[]
    for match in re.finditer(r'^time \{\n  sec: (\d+)\n  nsec: (\d+)\n\}',raw,re.M):
        t=int(match[1])+int(match[2])*1e-9
        msg=raw[start:match.start()]
        start=match.end()
        stamps.append(t)
        hits=re.findall(r'collision1: "([^"]+)"\s+collision2: "([^"]+)"',msg)
        if len(hits)!=msg.count('contact {'):
            raise ValueError('unparsed contact')
        for a,b in hits:
            pairs[' / '.join(sorted([a,b]))]+=1
        if hits:
            hit_stamps.append(t)
    reversals=int(sum(np.diff(stamps)<0))
    stamps.sort()
    if len(stamps)<2 or min(np.diff(stamps))<=0:
        raise ValueError('missing or duplicate contact messages')
    for t in sorted(hit_stamps):
        if not intervals or t-intervals[-1][1]>.005:
            intervals.append([t,t])
        intervals[-1][1]=t
    return dict(out_of_order=reversals,message_count=len(stamps),first_s=stamps[0],last_s=stamps[-1],max_gap_s=float(max(np.diff(stamps))),
                pairs=dict(pairs),contact_intervals_s=intervals,trailing_bytes=len(raw)-start)


def analyze(folder):
    world=ET.parse(folder/'runtime/world.sdf').find('world')
    model=ET.parse(folder/'runtime/iris_mid360_runtime.sdf').find('model')
    if world.findall('.//include'):
        raise ValueError('unresolved geometry')
    offset=np.linalg.norm(pose(model.find("link[@name='ros_imu_link']"))[0])
    radius=vehicle_radius(model)[0]+offset
    samples=[]
    tilt=[]
    states={}
    invalid=0
    for line in next(folder.glob('*_telemetry.jsonl')).open():
        row=json.loads(line)
        t=row['sim_stamp_ns']/1e9
        p=row['payload']
        if row['stream']=='gt_pose':
            samples.append([t,*p['xyz']])
        if row['stream']=='fsm_state':
            states[p['state']]=t
        if row['stream']=='event' and p['category']=='uorb':
            tilt.append([t,json.loads(p['detail'])[2]['tilt']])
        if row['stream']=='px4_local_position' and 'TAKEOFF' in states and not(p['xy_valid'] and p['z_valid']):
            invalid+=1
    data=np.array(samples)
    t=data[:,0]
    xyz=data[:,1:]
    lo=np.minimum(xyz[:-1],xyz[1:])
    hi=np.maximum(xyz[:-1],xyz[1:])
    distances=[]
    for m in world.findall('model'):
        for link in m.findall('link'):
            for c in link.findall('collision'):
                name=m.get('name')+'/'+c.get('name')
                if name=='floor/collision':continue
                a,b=aabb(c,compose(compose(pose(m),pose(link)),pose(c)))
                d=np.linalg.norm(np.maximum(np.maximum(a-hi,lo-b),0),axis=1)-radius
                distances.append((float(d.min()),name))
    dt=np.diff(t)
    if np.any(dt<=0):raise ValueError('non-increasing GT time')
    speed=np.linalg.norm(np.diff(xyz,axis=0),axis=1)/dt
    result=dict(samples=len(t),max_gap_s=float(dt.max()),imu_offset_m=float(offset),radius_m=float(radius),
                min_nonfloor_m=min(distances),max_speed_mps=float(speed.max()),invalid_local_samples=invalid,
                max_tilt_rad=max(v for _,v in tilt),peak_by_phase={})
    for a,b in [('TAKEOFF','HOVER'),('HOVER','TRANSLATE'),('TRANSLATE','RETURN'),('RETURN','LAND'),('LAND','DISARM')]:
        if b not in states:continue
        mask=(t[:-1]>=states[a])&(t[1:]<=states[b])
        result['peak_by_phase'][a]=float(speed[mask].max())
        if a=='HOVER':
            result['hover_tilt_rad']=max(v for ts,v in tilt if states[a]<=ts<states[b])
            result['hover_mean_error_m']=(xyz[:-1][mask].mean(axis=0)-[4,14,1]).tolist()
    if (folder/'runtime/contacts.txt').exists():
        result['contacts']=contact_summary(folder/'runtime/contacts.txt')
    print(folder.name,result)
    (folder/'clearance.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    for name in sys.argv[1:]:analyze(Path('logs/m063')/name)
