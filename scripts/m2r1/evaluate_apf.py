import json
import sys
from pathlib import Path
import numpy as np
import rclpy
from recovery import recover
from geometry import ROOT, nearest, primitives, RADIUS
from scenarios import Volume,Planner,local_trial
import xml.etree.ElementTree as ET


def main():
    v=Volume(ROOT/'docs/validation/m2/tunnel.bt','/tmp/r1reader')
    planner=Planner(v)
    original=v.cells.copy()
    z,y,x=np.indices(v.cells.shape)
    x,y,z=[v.origin[d]+(idx+.5)*v.res for d,idx in enumerate((x,y,z))]
    result={}
    baseline=primitives(ET.parse(ROOT/'drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world').find('world'),'collision')
    for name,boxes in {
        'front':[(0,.10,.2,.2)],'offset':[(0,.50,.12,.12)],
        'narrow':[(0,1.,.35,.25),(0,-1.,.35,.25)],
        'multiple':[(0,.10,.18,.20),(.7,-.9,.15,.2)],
        'sealed':[(0,0,.3,12.)]}.items():
        v.cells=original.copy();v.refresh()
        old=planner.plan((-1.5,0.,1.5),(1.5,0.,1.5),0.)
        mask=np.zeros_like(v.cells,bool)
        obstacles=[]
        for cx,cy,hx,hy in boxes:
            mask|=(abs(x-cx)<hx)&(abs(y-cy)<hy)&(z<3.)
            obstacles.append((np.array([cx,cy,1.5]),np.eye(3),'box',[2*hx,2*hy,3.]))
        v.cells[mask]=2;v.refresh()
        trace,reason=local_trial(v,old,np.array([x[mask],y[mask],z[mask]]).T)
        route=None if reason=='ARRIVED' else recover(v,trace[-1],old['goal'])
        accepted=reason=='ARRIVED' or route is not None
        segments=trace+(route[1:] if route else [])
        gaps=[]
        for a,b in zip(segments,segments[1:]):
            length=np.linalg.norm(np.subtract(b,a))
            n=max(1,int(np.ceil(length/.03)))
            pts=np.linspace(a,b,n+1)
            gaps.append(min(nearest(pts,obstacles,False).min(),nearest(pts+[4,14,.055],baseline,False).min())-RADIUS-length/(2*n))
        result[name]=dict(apf=reason,trace=trace,recovery=route,independent_min_m=min(gaps),
                          outcome='LOCAL_PATH' if accepted and min(gaps)>0 else 'REPLAN_REQUIRED')
    planner.node.destroy_node()
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    rclpy.init()
    try:main()
    finally:rclpy.shutdown()
