"""Cross-check segment clearance without the planner EDT or grid lookup."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from geometry import ROOT, RADIUS, Volume, distance


def check(bt, results):
    vol = Volume(bt, '/tmp/r1reader')
    # Centres of blocked cells plus a one-voxel shell. Circumspheres enclose cubes.
    blocked = np.pad(vol.cells != 1, 1, constant_values=True)
    centers = vol.origin + (np.argwhere(blocked)[:, ::-1] - .5) * vol.res
    tree = cKDTree(centers)
    out = {}
    def verify(name, route, obstacle=None):
        if len(route) < 2:
            return
        bounds = []
        for a, b in zip(route, route[1:]):
            length = np.linalg.norm(np.subtract(a, b))
            n = max(1, int(np.ceil(length / .03)))
            samples = np.linspace(a, b, n+1)
            gap = tree.query(samples)[0].min() - vol.res*np.sqrt(3)/2
            if obstacle:
                z = obstacle['top_z']
                center = [*obstacle['center_xy'], z/2]
                dims = [2*obstacle['half_xy'], 2*obstacle['half_xy'], z]
                gap = min(gap, distance(samples-center, 'box', dims).min())
            bounds.append(float(gap - RADIUS - length/(2*n)))
        out[name] = dict(min_m=min(bounds), segments=bounds)

    for name, case in json.loads(results.read_text()).items():
        for key in ('route','original','replan'):
            if key in case:
                verify(name+'/'+key, case[key]['path'], case.get('obstacle') if key=='replan' else None)
        for i, leg in enumerate(case.get('legs', [])):
            verify(f'{name}/leg{i}', leg['path'])
        if 'apf_trace' in case:
            verify(name+'/trace', case['apf_trace'], case['obstacle'])
    return out


if __name__ == '__main__':
    folder = ROOT / 'docs/validation/m2r1'
    data = {'baseline': check(folder.parent/'m2/tunnel.bt', folder/'regression.json'),
            'aligned': check(folder/'aligned.bt', folder/'aligned_scenarios.json')}
    print(json.dumps(data, indent=2))
    if not all(rows and all(r['min_m']>0 for r in rows.values()) for rows in data.values()):
        sys.exit(1)
