#!/usr/bin/env python3
"""Offline timestamp matching; report anchor-aligned residuals, never control."""
import argparse,json
import numpy as np
from scipy.spatial.transform import Rotation

def read(path):
 with open(path) as f:return [json.loads(x) for x in f]
def vec(v):return np.array([v['x'],v['y'],v['z']],float)
def interp(t,ts,vs):
 if len(ts)<2 or t<ts[0] or t>ts[-1]:return None
 i=np.searchsorted(ts,t);i=max(1,min(i,len(ts)-1));a,b=ts[i-1],ts[i]
 if b<=a:return None
 return vs[i-1]+(vs[i]-vs[i-1])*((t-a)/(b-a))
def main():
 p=argparse.ArgumentParser();p.add_argument('raw');p.add_argument('gt');p.add_argument('--plot');a=p.parse_args();raw=read(a.raw);gt=read(a.gt)
 clocks=[x for x in raw if x['topic']=='/clock' and x['sim_receive_ns'] is not None]
 if len(clocks)<2:raise ValueError('insufficient clock')
 cw=np.array([x['monotonic_receive_ns'] for x in clocks]); cs=np.array([x['sim_receive_ns'] for x in clocks]);
 if np.any(np.diff(cs)<0):raise ValueError('clock reset')
 tf=[t for x in raw if x['topic']=='/tf_static' for t in x['data']['transforms'] if t['header']['frame_id']=='world' and t['child_frame_id']=='camera_init']
 if not tf:raise ValueError('missing world anchor')
 anchor=tf[-1]['transform']; trans=vec(anchor['translation']);q=anchor['rotation'];rot=Rotation.from_quat([q['x'],q['y'],q['z'],q['w']])
 gt_samples=[]
 for g in gt:
  if 'pose_xyz_rpy' not in g:continue
  mid=(g['start_ns']+g['end_ns'])/2;sim=interp(mid,cw,cs)
  if sim is None:continue
  pose=g['pose_xyz_rpy'];r=Rotation.from_euler('xyz',pose[3:]);pos=np.array(pose[:3])+r.apply([0,0,.02]);gt_samples.append((float(sim),pos,(g['end_ns']-g['start_ns'])/1e6))
 gt_samples.sort(key=lambda x:x[0]);ts=np.array([x[0] for x in gt_samples]);vs=np.array([x[1] for x in gt_samples]);
 if len(ts)<2:raise ValueError('insufficient GT within clock')
 lio=[];px=[]
 for row in raw:
  d=row['data'];topic=row['topic']
  if topic=='/Odometry':
   s=d['header']['stamp'];t=s['sec']*1e9+s['nanosec'];g=interp(t,ts,vs)
   if g is not None:
    i=np.searchsorted(ts,t);gap=min(abs(ts[max(0,i-1)]-t),abs(ts[min(i,len(ts)-1)]-t))/1e9
    if gap<=.5:lio.append((t,trans+rot.apply(vec(d['pose']['pose']['position']))-g,gap))
  if topic=='/fmu/out/vehicle_local_position' and d.get('xy_valid') and d.get('z_valid') and row.get('sim_receive_ns'):
   # PX4 DDS epoch mapping is not assumed correct: reception-time matching only, marked provisional.
   t=row['sim_receive_ns'];g=interp(t,ts,vs)
   if g is not None:
    enu=np.array([d['y'],d['x'],-d['z']],float);px.append((t,enu,g,row['clock_age_ns']))
 if not lio:raise ValueError('no matched LIO')
 errors=np.array([x[1] for x in lio]); stats={'n':len(lio),'mean_m':errors.mean(axis=0).tolist(),'std_m':errors.std(axis=0).tolist(),'max_abs_m':np.max(np.abs(errors),axis=0).tolist(),'nearest_gt_gap_max_s':max(x[2] for x in lio)}
 result={'matching':'GT query midpoint interpolated via /clock monotonic receive; LIO header sim timestamp; source timing and clock receive latencies remain unbounded','gt_count':len(gt_samples),'gt_query_max_ms':max(x[2] for x in gt_samples),'lio_world_minus_gt':stats,'px4':'BLOCKED: no validated DDS timestamp to sim mapping and PX4 local-frame reset/origin transform; no PX4 error computed','sample_clock_advance_s':(cs[-1]-cs[0])/1e9,'raw_duration_wall_s':(cw[-1]-cw[0])/1e9}
 if a.plot:
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  elapsed=np.array([x[0] for x in lio]);elapsed=(elapsed-elapsed[0])/1e9
  fig,ax=plt.subplots(figsize=(9,4))
  for i,name in enumerate(('x','y','z')):ax.plot(elapsed,errors[:,i],label=name)
  ax.set(xlabel='Matched sample simulation time (s)',ylabel='LIO world - Gazebo IMU (m)',title='Approximate static alignment; not a before/after comparison')
  ax.legend();ax.grid();fig.tight_layout();fig.savefig(a.plot,dpi=140)
 print(json.dumps(result,indent=2))
if __name__=='__main__':main()
