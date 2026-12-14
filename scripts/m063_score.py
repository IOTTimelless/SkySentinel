"""Evaluate recorded trials offline. Times in seconds, distances in metres."""
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from m063_ulog import records


def evaluate(folder):
    name=folder.name
    data=[json.loads(line) for line in (folder/f'{name}_telemetry.jsonl').open()]
    def series(key,field):
        return np.array([[r['sim_stamp_ns']*1e-9,*r['payload'][field]] for r in data if r['stream']==key and r['payload'][field]])
    gt=series('gt_pose','xyz')
    lio=series('lio_world','xyz')
    px=series('px4_local_position','xyz_world_enu')
    target=series('target_setpoint','target_world_enu')
    states={r['payload']['state']:r['sim_stamp_ns']*1e-9 for r in data if r['stream']=='fsm_state'}
    meta=json.loads((folder/f'{name}_summary.json').read_text())
    result=dict(states=states,git=meta['metadata']['git_commit'],metrics=meta['metrics'])
    changes=[]
    last={}
    for topic,d in records(next(folder.glob('runtime/px4/log/*/*.ulg')),{'vehicle_status','failsafe_flags','vehicle_land_detected','estimator_status_flags'}):
        for key in ('arming_state','nav_state','failsafe','manual_control_signal_lost','offboard_control_signal_lost','local_position_invalid','landed','cs_ev_pos','reject_hor_pos'):
            if key in d and last.get(key)!=d[key]:
                changes.append([d['timestamp']/1e6,key,d[key]])
                last[key]=d[key]
    result['ulog_changes']=changes
    if 'COMPLETE' in states:
        def error(s):
            return s[:,1:]-np.stack([np.interp(s[:,0],gt[:,0],v) for v in gt[:,1:].T],axis=1)
        err=error(target)
        dist=np.linalg.norm(err,axis=1)
        hover=gt[(gt[:,0]>=states['HOVER'])&(gt[:,0]<states['TRANSLATE']),1:]
        result.update(duration=states['COMPLETE']-states['PRECHECK'],mean=float(dist.mean()),maximum=float(dist.max()),
            rmse=float(np.sqrt(np.mean(dist**2))),z_max=float(abs(err[:,2]).max()),hover_max=float(np.linalg.norm(hover-[4,14,1],axis=1).max()),
            hover_std=hover.std(axis=0).tolist(),min_xyz=gt[:,1:].min(axis=0).tolist(),max_xyz=gt[:,1:].max(axis=0).tolist(),
            final=gt[-1,1:].tolist(),max_gt_gap=float(np.diff(gt[:,0]).max()))
        fig,axes=plt.subplots(3,1,figsize=(10,7),sharex=True,layout='constrained')
        for s,label,color in [(gt,'Gazebo IMU','#15835a'),(lio,'FAST-LIO','#00a4c0'),(px,'PX4','#3149a3'),(target,'Command','#e47923')]:
            for i,ax in enumerate(axes):
                ax.plot(s[:,0]-states['PRECHECK'],s[:,i+1],label=label,color=color,lw=1.3)
                ax.set_ylabel('XYZ'[i]+' (m)')
        axes[0].legend(ncol=4)
        axes[0].set_title(name+' | World ENU, simulation time')
        axes[-1].set_xlabel('Time (s)')
        fig.savefig(folder/'trajectory.png')
        for ax in axes:ax.clear()
        for s,label,color in [(lio,'FAST-LIO','#00a4c0'),(px,'PX4','#3149a3')]:
            for i,ax in enumerate(axes):
                ax.plot(s[:,0]-states['PRECHECK'],error(s)[:,i],color=color,label=label,lw=1)
                ax.set_ylabel('XYZ'[i]+' error (m)')
        axes[0].legend()
        axes[0].set_title(name+' | Estimate minus Gazebo IMU, ROS sample time')
        axes[-1].set_xlabel('Time (s)')
        fig.savefig(folder/'errors.png')
        plt.close(fig)
    (folder/'score.json').write_text(json.dumps(result,indent=2))
    print(name,{k:v for k,v in result.items() if k not in ('metrics','ulog_changes','states')})


if __name__=='__main__':
    for name in sys.argv[1:]:evaluate(Path('logs/m063')/name)
