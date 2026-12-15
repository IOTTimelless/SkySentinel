"""Independent validation against the collision geometry of the industrial world."""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from navigation import RADIUS, Volume

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"scripts"))
from m061r1.geometry import pose, compose, aabb


def check(results, bt, reader):
    v = Volume(bt,reader)
    meta = json.loads(bt.with_suffix(".json").read_text())
    anchor = np.array(meta["world_from_map_xyz"])
    assert meta["world_from_map_yaw_rad"] == 0
    world = ET.parse(ROOT/"drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world").find("world")
    boxes = []
    if world.findall(".//include"):
        raise ValueError("unresolved world include")
    for model in world.findall("model"):
        for link in model.findall("link"):
            for collision in link.findall("collision"):
                boxes.append(aabb(collision,compose(compose(pose(model),pose(link)),pose(collision))))
    lo,hi = np.array(boxes).transpose(1,0,2)
    routes = {}
    for name,case in results.items():
        for index,route in enumerate(case.get("legs",[]) + [case[k] for k in ("route","original","replan") if k in case]):
            if not route["feasible"]:
                continue
            pts = np.array(route["path"])+anchor
            gaps = [np.linalg.norm(np.maximum(np.maximum(lo-np.maximum(a,b),np.minimum(a,b)-hi),0),axis=1).min()-RADIUS
                    for a,b in zip(pts,pts[1:])]
            routes[f"{name}/{index}"] = min(gaps)
    # Compare mapped occupied centres to nearest SDF collision AABB surface.
    points = (np.argwhere(v.cells==2)[:,::-1]+.5)*v.res+v.origin+anchor
    distances=[]
    for chunk in np.array_split(points,100):
        delta = np.maximum(lo-chunk[:,None,:],chunk[:,None,:]-hi)
        outside = np.linalg.norm(np.maximum(delta,0),axis=2)
        inside = np.minimum(delta.max(axis=2),0)
        distances.extend(np.abs(outside+inside).min(axis=1))
    return dict(collision_count=len(boxes),sdf_clearance_lower_bound_m=routes,
                occupied_to_sdf_surface_median_m=float(np.median(distances)),
                occupied_to_sdf_surface_p95_m=float(np.percentile(distances,95)),
                grid_origin_xyz=v.origin.tolist(),grid_shape_xyz=list(v.cells.shape[::-1]),
                voxel_counts=dict(zip(("unknown","free","occupied"),map(int,np.bincount(v.cells.ravel())))))


if __name__=="__main__":
    results,bt,reader,output=sys.argv[1:]
    Path(output).write_text(json.dumps(check(json.loads(Path(results).read_text()),Path(bt),reader),indent=2)+"\n")
