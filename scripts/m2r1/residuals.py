"""Attribute collision outliers to the nearest rendered model and inspect endpoints."""
from collections import Counter
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from geometry import ROOT, Volume, distance, nearest, primitives


def audit(bt):
    world = ET.parse(ROOT / 'drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world').find('world')
    meta = json.loads(bt.with_suffix('.json').read_text())
    vol = Volume(bt, '/tmp/r1reader')
    def centers(value):
        return vol.origin + (np.argwhere(vol.cells == value)[:, ::-1] + .5) * vol.res
    occupied, unknown = centers(2), centers(0)
    xyz = Rotation.from_euler('z', meta['world_from_map_yaw_rad']).apply(occupied) + meta['world_from_map_xyz']
    collision = nearest(xyz, primitives(world, 'collision'), True)
    # Same diagnostic cutoff on all captures. This is not a path acceptance criterion.
    tail = xyz[collision > 1.]
    best = np.full(len(tail), np.inf)
    owner = np.full(len(tail), '', dtype=object)
    models = [m.get('name') for m in world.findall('model') for _ in m.findall('link/visual')]
    for name, (p, rot, kind, dims) in zip(models, primitives(world, 'visual'), strict=True):
        dist = np.abs(distance((tail - p) @ rot, kind, dims))
        owner[dist < best] = name
        np.minimum(best, dist, out=best)
    endpoints = []
    for point in ([0,0,1.5], [2,0,1.5], [10,2,1.5], [8,8,1.5], [-1,0,1.25], [1.5,0,2.25]):
        row = dict(point=point, bound=float(vol.clearance(point)))
        for name, cells in [('unknown',unknown),('occupied',occupied)]:
            distances = np.linalg.norm(cells - point, axis=1)
            row[name] = dict(center=cells[distances.argmin()].tolist(), distance=float(distances.min()))
        endpoints.append(row)
    return dict(map_sha256=vol.version, origin=vol.origin.tolist(), shape_xyz=list(vol.cells.shape[::-1]),
                counts_unknown_free_occupied=np.bincount(vol.cells.ravel()).tolist(),
                collision_over_1m=len(tail), nearest_visual_models=Counter(owner),
                within_visual_half_diagonal=int((best <= vol.res*np.sqrt(3)/2).sum()), endpoints=endpoints)


if __name__ == '__main__':
    print(json.dumps({Path(f).stem: audit(Path(f)) for f in sys.argv[1:]}, indent=2))
