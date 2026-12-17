#!/usr/bin/env python3
"""Conservative arbitrary-attitude bound from vehicle collision primitives."""
import argparse,itertools,json,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

def pose(e):
    x=[float(v) for v in (e.findtext('pose') or '0 0 0 0 0 0').split()]
    if len(x)!=6 or e.find('pose[@relative_to]') is not None: raise ValueError('unsupported pose')
    return np.array(x[:3]),Rotation.from_euler('xyz',x[3:]).as_matrix()
def compose(a,b):return (a[0]+a[1]@b[0],a[1]@b[1])
def geometry_half(c):
    g=c.find('geometry')
    if g.find('box') is not None:return np.array([float(v)/2 for v in g.findtext('box/size').split()])
    if g.find('cylinder') is not None:
        v=g.find('cylinder');r=float(v.findtext('radius'));return np.array([r,r,float(v.findtext('length'))/2])
    raise ValueError('unsupported geometry')
def aabb(e,transform):
    p,r=transform;h=np.abs(r)@geometry_half(e);return p-h,p+h
def gap(a,b,c,d):return float(np.linalg.norm(np.maximum(np.maximum(c-b,a-d),0)))
def vehicle_radius(model):
    bounds=[]
    for l in model.findall('link'):
        for c in l.findall('collision'):
            t=compose(pose(l),pose(c));lo,hi=aabb(c,t)
            radius=max(np.linalg.norm(np.array(x)) for x in itertools.product(*zip(lo,hi)))
            bounds.append((l.get('name'),c.get('name'),float(radius)))
    if not bounds:raise ValueError('no vehicle collision')
    return max(x[2] for x in bounds),bounds

def audit(world,model):
    radius,parts=vehicle_radius(model);obs=[]
    if world.findall('.//include'):raise ValueError('unresolved includes')
    for m in world.findall('model'):
        for l in m.findall('link'):
            for c in l.findall('collision'):
                lo,hi=aabb(c,compose(compose(pose(m),pose(l)),pose(c)))
                obs.append((m.get('name')+'/'+c.get('name'),lo,hi))
    segments={'ascend':([4,14,.055],[4,14,1]),'hover':([4,14,1],[4,14,1]),'translate':([4,14,1],[4.5,14,1]),'return':([4.5,14,1],[4,14,1]),'descend':([4,14,1],[4,14,.055])}
    out={}
    for name,(a,b) in segments.items():
        lo=np.minimum(a,b);hi=np.maximum(a,b)
        ds=sorted((gap(lo,hi,x,y),n) for n,x,y in obs if n!='floor/collision')
        out[name]={'nearest':ds[0][1],'center_lower_bound_m':ds[0][0], 'collision_sphere_clearance_lower_bound_m':max(0,ds[0][0]-radius)}
    return {'collision_count':len(obs),'sphere_radius_m':radius,'vehicle_parts':parts,'segments':out,'limitation':'bounds only SDF collision shapes for arbitrary rigid attitude; no visual meshes, joints motion, control error or ground clearance'}

def main():
    p=argparse.ArgumentParser();p.add_argument('world');p.add_argument('model');a=p.parse_args()
    w=ET.parse(a.world).getroot().find('world');m=ET.parse(a.model).getroot().find('model')
    print(json.dumps(audit(w,m),indent=2))
if __name__=='__main__':main()
