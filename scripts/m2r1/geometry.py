"""Signed distances in each SDF primitive's local coordinates (metric ENU)."""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"scripts/m2"))
sys.path.insert(0,str(ROOT/"scripts"))
from m061r1.geometry import pose,compose,vehicle_radius
from navigation import RADIUS,Volume


def distance(local, kind, dims):
    if kind=="box":
        q=np.abs(local)-np.asarray(dims)/2
    else:
        q=np.column_stack((np.linalg.norm(local[:,:2],axis=1)-dims[0],np.abs(local[:,2])-dims[1]/2))
    return np.linalg.norm(np.maximum(q,0),axis=1)+np.minimum(q.max(axis=1),0)


def primitives(world,tag):
    out=[]
    for m in world.findall("model"):
        for link in m.findall("link"):
            for item in link.findall(tag):
                p,r=compose(compose(pose(m),pose(link)),pose(item))
                shape=item.find('geometry')[0]
                if shape.tag=='box':
                    dims=list(map(float,shape.findtext('size').split()))
                elif shape.tag=='cylinder':
                    dims=[float(shape.findtext(t)) for t in ('radius','length')]
                else:
                    raise ValueError(shape.tag)
                out.append((p,r,shape.tag,dims))
    return out


def nearest(points, shapes, surface):
    best=np.full(len(points),np.inf)
    for p,r,kind,dims in shapes:
        dist=distance((points-p)@r,kind,dims)
        np.minimum(best,np.abs(dist) if surface else dist,out=best)
    return best


def main():
    parser=argparse.ArgumentParser()
    for arg in ('world','vehicle','bt','results','output'):
        parser.add_argument(arg,type=Path)
    parser.add_argument('--reader',default='/tmp/r1reader')
    a=parser.parse_args()
    world=ET.parse(a.world).find('world')
    if world.findall('.//include') or world.findall('model/model'):
        raise ValueError("expand nested models first")
    shapes=primitives(world,'collision')
    visuals=primitives(world,'visual')
    volume=Volume(a.bt,a.reader)
    meta=json.loads(a.bt.with_suffix('.json').read_text())
    rot=Rotation.from_euler('z',meta['world_from_map_yaw_rad'])
    def transform(points):
        return rot.apply(points)+meta['world_from_map_xyz']
    pts=transform(volume.origin+(np.argwhere(volume.cells==2)[:,::-1]+.5)*volume.res)
    data={}
    for key,targets in [('collision',shapes),('visual',visuals)]:
        dist=np.concatenate([nearest(chunk,targets,True) for chunk in np.array_split(pts,8)])
        data[key]=dict(zip(['median','p95','max'],np.percentile(dist,[50,95,100])))
    model=ET.parse(a.vehicle).find('model')
    radius,parts=vehicle_radius(model)
    data['sdf_radius_plus_imu']=radius+np.linalg.norm(pose(model.find("link[@name='ros_imu_link']"))[0])
    data['collision_parts']=parts
    data['segments']={}
    for key,v in json.loads(a.results.read_text()).items():
        routes=[(key+'/'+k,v[k]['path']) for k in ('route','original','replan') if k in v]
        routes += [(key+f'/leg{i}',leg['path']) for i,leg in enumerate(v.get('legs',[]))]
        if 'apf_trace' in v:routes.append((key+'/apf',v['apf_trace']))
        for name,path in routes:
            if len(path)<2:continue
            segments=[]
            for x,y in zip(path,path[1:]):
                length=np.linalg.norm(np.subtract(x,y))
                n=max(1,int(np.ceil(length/.03)))
                segments.append(float(nearest(transform(np.linspace(x,y,n+1)),shapes,False).min()-RADIUS-length/(2*n)))
            data['segments'][name]=segments
    a.output.write_text(json.dumps(data,indent=2)+'\n')


if __name__=='__main__':main()
