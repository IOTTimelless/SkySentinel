"""Offline audit of one continuous M3 demonstration, including exploration GT."""
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'m2final'))
from score import score


def chain(rows):
    """Check measured events within each injection, never borrowing from the next."""
    starts=[i for i,r in enumerate(rows) if r['event']=='spawn_request']
    times=[]
    for i,end in zip(starts,starts[1:]+[len(rows)]):
        group=rows[i:end]
        first={}
        for r in group:
            first.setdefault(r['event'],r)
        def at(key):
            return first[key]['wall']
        keys=('spawn_request','raw_hit','registered_hit','cost_hit','map_update',
              'invalid','revoked','stale_rejected','apf_input','apf','accepted','motion')
        if any(k not in first for k in keys):
            return times,False
        old=group[0]
        route=first['accepted']
        update=first['map_update']
        if not (at('spawn_request')<=at('raw_hit')<=at('map_update')
                and at('registered_hit')<=at('map_update') and at('cost_hit')<=at('map_update')
                and at('map_update')<=at('invalid')<=at('revoked')<=at('apf_input')
                <=at('apf')<=at('accepted')<=at('motion')
                and first['stale_rejected']['old']==old['revision']
                and update['delta'] and update['revision']>old['revision']
                and route['version']==old['version']+1 and route['digest']==update['digest']
                and first['motion']['version']==route['version']
                and math.dist(first['motion']['p'],route['path'][0])>.005):
            return times,False
        times.append(dict(detection_s=at('raw_hit')-at('spawn_request'),
                          map_s=at('map_update')-at('spawn_request'),
                          decision_s=at('accepted')-at('revoked'),
                          planning_s=at('accepted')-at('apf_input'),
                          resume_s=at('motion')-at('accepted'),kind=route['kind'],
                          apf=first['apf']['reason']))
    return times,len(times)==2 and times[-1]['kind']=='GLOBAL'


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
        times,ordered=chain(rows)
        begin=events('exploring')[0]
        transfer=events('handover_start')[0]
        ready=events('snapshot_ready')[0]
        summary['explore_s']=transfer['wall']-begin['wall']
        summary['handover_s']=ready['wall']-transfer['wall']
        summary['mission_s']=events('end')[0]['wall']-rows[0]['wall']
        summary['handover_coverage']=transfer['coverage']
        summary['global_s']=[g['wall']-r['wall'] for r,g in zip(events('request'),events('generated'))]
        versions={e['revision']:e['digest'] for e in [ready]+events('map_update')}
        summary['latency']=times
        goals=result['targets']
        summary['checks']=dict(
            exploration=events('exploration_end')[0]['reason']=='COVERAGE_TARGET_REACHED'
            and events('exploration_end')[0]['coverage']>=cfg['coverage_target_ratio']
            and transfer['counts']['bspline']>=3 and transfer['counts']['sdf_map_local']>0
            and summary['explore_s']<=cfg['max_duration_s'] and summary['mission_s']<=cfg['timeout_s']
            and any(r['wall']<transfer['wall'] and math.dist(r['p'],[0,0,.8])>.05 for r in events('gt')),
            versions=all(versions.get(r['revision'])==r['digest'] for r in events('accepted'))
            and [r['version'] for r in events('accepted')]==list(range(1,len(data['paths'])+1)),
            snapshot=hashlib.sha256((folder/'snapshot.bt').read_bytes()).hexdigest()==events('snapshot_ready')[0]['digest'].split(':')[0],
            arrivals=goals==[r['target'] for r in events('confirmed')]
            and [g['id'] for g in goals]==[g['id'] for g in cfg['targets']]
            and len(goals)==len(events('confirmed'))==3 and all(g['status']=='ARRIVED' and
                 math.dist(g['actual'],g['xyz'])<=.02 and abs(math.remainder(g['actual_yaw']-g['yaw'],math.tau))<=.02 for g in goals),
            swept=min(data['actual_gap'])>0 and all(p[2]>0 for p in data['paths']),
            tracking=data['tracking']['max']<=.1 and data['reference_speed_wall']['max']<=.3,
            obstacle=ordered and len(events('invalid'))==len(events('raw_hit'))==2
            and len([e for e in events('spawn_response') if e['name'].startswith('post') and e['success']])==2,
            hold=data['old_commands']==0 and len(data['revocation_checks'])==2 and
            all(r['nonhold']==0 and r['drift']<1e-6 for r in data['revocation_checks']),
            ownership=events('owner_released')[0]['wall']<ready['wall']<events('owner_acquired')[0]['wall']
            and [x['sources'] for x in events('owner_released')+events('owner_acquired')]==[0,1])
    (folder/'audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(folder,summary.get('checks'),summary.get('actual_gap'),summary.get('latency'),result['error'])


if __name__=='__main__':
    for f in sys.argv[1:]:
        audit(Path(f))
