"""Offline audit of one continuous M3 demonstration, including exploration GT."""
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'m2final'))
from score import score


def audit(folder):
    rows=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    def events(key):
        return [e for e in rows if e['event']==key]
    cfg=json.loads((folder/'mission.json').read_text())
    result=json.loads((folder/'result.json').read_text())
    summary=dict(result=result,exploration=events('exploration_end'),map=events('snapshot_ready'))
    if result['state']=='COMPLETE':
        data=score(folder,cfg['targets'][-1]['xyz'])
        summary.update(data)
        times=[]
        for e in events('spawn_request'):
            segment=rows[rows.index(e):]
            def first(key):
                return next(r for r in segment if r['event']==key)
            accepted=first('accepted')
            times.append(dict(detection_s=first('raw_hit')['wall']-e['wall'],
                              decision_s=accepted['wall']-first('revoked')['wall'],
                              planning_s=accepted['wall']-first('apf_input')['wall'],
                              resume_s=first('motion')['wall']-accepted['wall'],
                              kind=accepted['kind']))
        summary['latency']=times
        goals=result['targets']
        summary['checks']=dict(
            exploration=events('exploration_end')[0]['reason']=='COVERAGE_TARGET_REACHED'
            and events('exploration_end')[0]['coverage']>=cfg['coverage_target_ratio']
            and any(r['counts']['bspline']>0 for r in events('progress')),
            snapshot=hashlib.sha256((folder/'snapshot.bt').read_bytes()).hexdigest()==events('snapshot_ready')[0]['digest'].split(':')[0],
            arrivals=len(goals)==len(events('confirmed'))==3 and all(g['status']=='ARRIVED' and
                 math.dist(g['actual'],g['xyz'])<=.02 and abs(math.remainder(g['actual_yaw']-g['yaw'],math.tau))<=.02 for g in goals),
            swept=min(data['actual_gap'])>0 and all(p[2]>0 for p in data['paths']),
            tracking=data['tracking']['max']<=.1 and data['reference_speed_wall']['max']<=.3,
            obstacle=len(times)==len(events('invalid'))==len(events('raw_hit'))==2 and times[-1]['kind']=='GLOBAL',
            hold=data['old_commands']==0 and len(data['revocation_checks'])==2 and
            all(r['nonhold']==0 and r['drift']<1e-6 for r in data['revocation_checks']),
            ownership=[x['sources'] for x in events('owner_released')+events('owner_acquired')]==[0,1])
    (folder/'audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(folder,summary.get('checks'),summary.get('actual_gap'),summary.get('latency'),result['error'])


if __name__=='__main__':
    for f in sys.argv[1:]:
        audit(Path(f))
