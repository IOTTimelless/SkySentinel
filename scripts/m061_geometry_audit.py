#!/usr/bin/env python3
"""Read-only, conservative AABB broad phase for the proposed M0.6.1 path."""
import math
import sys
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

def transform(node):
    v = [float(x) for x in (node.findtext('pose') or '0 0 0 0 0 0').split()]
    if len(v) != 6 or node.find('pose[@relative_to]') is not None:
        raise ValueError('unsupported pose')
    return np.array(v[:3]), Rotation.from_euler('xyz', v[3:]).as_matrix()

def compose(a,b):
    return a[0] + a[1] @ b[0], a[1] @ b[1]

def interval_distance(lo,hi,blo,bhi):
    return np.maximum(np.maximum(blo-hi,lo-bhi),0)

root=ET.parse(sys.argv[1]).getroot()
world=root.find('world')
if world is None or world.findall('.//include'):
    raise ValueError('world missing or unresolved include')
obstacles=[]
for model in world.findall('model'):
    for link in model.findall('link'):
        for coll in link.findall('collision'):
            center, rot = compose(compose(transform(model),transform(link)),transform(coll))
            geom=coll.find('geometry')
            if geom.find('box') is not None:
                size=np.array([float(x) for x in geom.findtext('box/size').split()])/2
            elif geom.find('cylinder') is not None:
                cyl=geom.find('cylinder'); r=float(cyl.findtext('radius')); size=np.array([r,r,float(cyl.findtext('length'))/2])
            else: raise ValueError('unsupported collision '+ET.tostring(geom,encoding='unicode'))
            half=np.abs(rot) @ size
            obstacles.append((model.get('name')+'/'+coll.get('name'),center-half,center+half))
segments={'ascend':([4,14,.055],[4,14,1]),'hover':([4,14,1],[4,14,1]),'translate':([4,14,1],[4.5,14,1]),'return':([4.5,14,1],[4,14,1]),'descend':([4,14,1],[4,14,.055])}
print('world collisions',len(obstacles),'sphere radius assumption 0.6m')
for name,(a,b) in segments.items():
    lo=np.minimum(a,b);hi=np.maximum(a,b)
    ds=sorted((float(np.linalg.norm(interval_distance(lo,hi,x,y))),n) for n,x,y in obstacles if n != 'floor/collision')
    print(name,'nearest center AABB distances',[(n,round(d,4),'conservative sphere lower bound',round(max(0,d-.6),4)) for d,n in ds[:5]])
for n,l,h in obstacles:
    if n=='floor/collision':print('floor_bounds',l.tolist(),h.tolist())
