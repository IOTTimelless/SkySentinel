"""Independent timestamp and SDF audit; never used as planning input."""
import json,sys,math
from pathlib import Path
import xml.etree.ElementTree as ET
from collections import Counter
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'m2r1'))
from geometry import Volume,nearest,primitives,RADIUS,distance

origin=np.array([4.,14.,.055])

def stats(x):
    x=np.asarray(x)
    return dict(n=len(x),mean=float(x.mean()),p95=float(np.percentile(x,95)),max=float(x.max()))

def stream(rows,key):
    data={r['t']:r['p'] for r in rows if r['event']==key}
    t=np.array(sorted(data))
    return t,np.array([data[x] for x in t])

def interp(data,t):
    ts,ps=data
    j=ts.searchsorted(t)
    if j==0 or j==len(ts) or max(ts[j]-t,t-ts[j-1])>.1:return None
    return ps[j-1]+(ps[j]-ps[j-1])*(t-ts[j-1])/(ts[j]-ts[j-1])

def geometry(folder,rows,world):
    gt,link,odom=[stream(rows,k) for k in ('gt','link','odom')]
    errors=[]; offset=[]; chunks=[]; registered=[]; pairs=[]
    zero=Counter()

    files=list(folder.glob('raw_*.npy'))
    for file in sorted(files):
        t=int(file.stem.split('_')[1])/1e9
        m,s,o=[interp(d,t) for d in (gt,link,odom)]
        reg=file.with_name(file.name.replace('raw','registered'))
        if not reg.exists() or any(q is None for q in (m,s,o)):continue
        errors.append(np.linalg.norm(o+[0,0,.16]-s))
        offset.append(np.linalg.norm(m+[0,0,.16]-s))
        native=np.load(file)
        mask=np.all(native==0,axis=1)
        zero[tuple(np.floor(s/.15))]+=int(mask.sum())
        raw=native[1::2]
        raw=raw[(np.linalg.norm(raw,axis=1)>=.5)&(np.linalg.norm(raw,axis=1)<=12)]
        cloud=np.load(reg)
        if len(cloud)!=len(raw):continue
        idx=np.where(np.linalg.norm(raw,axis=1)<=5)[0][::100]
        if len(idx):
            chunks.append(raw[idx]+s+origin)
            registered.append(cloud[idx]+origin)
            pairs.append([t,*s,*o,len(idx)])
    np.savetxt(folder/'pairs.csv',pairs,delimiter=',',header='sim,lx,ly,lz,ox,oy,oz,count')
    vol=Volume(folder/'scene.bt',None)
    centers=vol.origin+(np.argwhere(vol.cells==2)[:,::-1]+.5)*vol.res+origin
    out=dict(raw_frames=len(files),paired=len(pairs),sensor=stats(errors),link_offset=stats(offset))
    names=[m.get('name') for m in world.findall('model') for _ in m.findall('link/visual')]
    for k,x in [('raw_gt',np.vstack(chunks)),('registered',np.vstack(registered)),('voxel',centers)]:
        col=nearest(x,primitives(world,'collision'),True)
        best=np.full(len(x),np.inf)
        owner=np.full(len(x),'',dtype=object)
        for name,(p,r,shape,dims) in zip(names,primitives(world,'visual'),strict=True):
            dist=np.abs(distance((x-p)@r,shape,dims))
            owner[dist<best]=name
            np.minimum(best,dist,out=best)
        out[k]=dict(collision=stats(col),visual=stats(best),tail_models=Counter(owner[col>1]),
                    worst_xyz=x[best.argmax()].tolist(),over_limit=int(sum(best>(.192 if k=='voxel' else .062))))
        if k=='voxel':
            out[k]['collision_boundary_lower']=stats(np.maximum(0,col-vol.res*3**.5/2))
            worst=np.floor((x[best.argmax()]-origin)/vol.res)
            valid=0
            for t,lx,ly,lz,*_ in pairs:
                native=np.load(folder/f'raw_{round(t*1e9)}.npy')
                inside=np.all(np.floor((native+[lx,ly,lz])/vol.res)==worst,axis=1)
                valid+=int(np.any(native[inside]!=0,axis=1).sum())
            out[k]['worst_ray_counts']=dict(key=worst.tolist(),zero=zero[tuple(worst)],nonzero=valid)
    return out

def score(folder,goal=(2.1,0,1.5)):
    rows=[json.loads(s) for s in (folder/'events.jsonl').read_text().splitlines()]
    world=ET.parse(folder/'scene.world').find('world')
    shapes=primitives(world,'collision')
    paths=[]; segments=[]; errors=[]; ref=None; prev=None; bad=0; active=None
    def gap(points):
        samples=[]
        for a,b in zip(points,points[1:]):
            samples.extend(np.linspace(a,b,max(1,math.ceil(math.dist(a,b)/.03))+1))
        return float(nearest(np.array(samples)+origin,shapes,False).min()-RADIUS-.015)
    for r in rows:
        e=r['event']
        if e=='spawn_request':
            x,y,w=r['box']
            shapes.append((np.array([x+4,y+14,1.4]),np.eye(3),'box',[.32,w,2.8]))
        if e=='accepted':
            active=r['version']
            paths.append([active,r['kind'],gap(r['path'])])
        if e=='revoked':active=None
        if e=='command':
            ref=r['ref']
            bad+=int(not r['hold'] and active!=r['version'])
        if e=='gt':
            if ref is not None:errors.append(math.dist(ref,r['p']))
            if prev is not None:segments.append((len(shapes),prev,r['p']))
            prev=r['p']
    actual=[]
    for n in sorted(set(s[0] for s in segments)):
        part=[s for s in segments if s[0]==n]
        shapes0=shapes
        shapes=shapes[:n]
        actual.append(gap([part[0][1]]+[s[2] for s in part]))
        shapes=shapes0
    ts,p=stream(rows,'gt')
    v=np.diff(p,axis=0)/np.diff(ts)[:,None]
    a=np.diff(v,axis=0)/np.diff((ts[1:]+ts[:-1])/2)[:,None]
    cmds=[r for r in rows if r['event']=='command' and not r['hold']]
    speeds=[math.dist(a['ref'],b['ref'])/(b['wall']-a['wall']) for a,b in zip(cmds,cmds[1:]) if a['version']==b['version']]
    out=dict(reference_speed_wall=stats(speeds),paths=paths,actual_gap=actual,tracking=stats(errors),goal_error=math.dist(prev,goal),
             old_commands=bad,speed=stats(np.linalg.norm(v,axis=1)),accel=stats(np.linalg.norm(a,axis=1)),
             max_gt_dt=float(np.diff(ts).max()),events=Counter(r['event'] for r in rows))
    out['revocation_checks']=[]
    for i,r in enumerate(rows):
        if r['event']!='invalid':continue
        stop=next(v for v in rows[i:] if v['event']=='command' and v['hold'])
        following=[v for v in rows[i:] if v['version']==r['version']]
        samples=[v for v in following if v['event']=='gt']
        out['revocation_checks'].append(dict(
            version=r['version'],samples=len(samples),
            drift=max(math.dist(v['p'],stop['ref']) for v in samples),
            nonhold=sum(v['event']=='command' and not v['hold'] for v in following)))
    # Independently match APF vertices to ordered Gazebo positions, never to commands.
    for r in rows:
        if r['event']=='apf':trace=r['trace']
        if r['event']=='accepted' and r['kind'].startswith('APF'):
            assert r['path'][1:len(trace)]==trace[1:]
            feedback=np.array([s['p'] for s in rows if s['event']=='gt' and s['version']==r['version']])
            distances=[]
            for point in trace:
                norms=np.linalg.norm(feedback-point,axis=1)
                i=norms.argmin()
                distances.append(norms[i])
                feedback=feedback[i:]
            out['apf_vertices']=stats(distances)
        if r['event']=='stopped':
            out['stop_drift']=max(math.dist(s['p'],r['p']) for s in rows if s['event']=='gt' and s['wall']>r['wall'])
    if (folder/'scene.bt').exists():out['geometry']=geometry(folder,rows,world)
    (folder/'score.json').write_text(json.dumps(out,indent=2)+'\n')
    return out

if __name__=='__main__':
    for path in sys.argv[1:]:print(path,score(Path(path)))
