"""Score every published route against the spawned obstacle and world primitives."""
import json
import sys
from pathlib import Path
import numpy as np
import xml.etree.ElementTree as ET
from geometry import primitives, nearest, ROOT,RADIUS


def score(folder):
    world=ET.parse(ROOT/'drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world').find('world')
    static=primitives(world,'collision')
    post=(np.array([5.,14.,1.4]),np.eye(3),'box',[.32,.32,2.8])
    result={}
    for file in sorted(folder.glob('path_*.json')):
        route=json.loads(file.read_text())
        points=np.array(route['path'])+[4,14,.055]
        samples=[]
        for a,b in zip(points,points[1:]):
            length=np.linalg.norm(a-b)
            n=max(1,int(np.ceil(length/.03)))
            samples.append(nearest(np.linspace(a,b,n+1),static+[post],False).min()-RADIUS-length/(2*n))
        result[file.name]=dict(min_m=min(samples),segments=samples)
    return result


if __name__=='__main__':
    Path(sys.argv[2]).write_text(json.dumps(score(Path(sys.argv[1])),indent=2)+'\n')
