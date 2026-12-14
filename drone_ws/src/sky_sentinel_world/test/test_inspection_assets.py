#!/usr/bin/env python3
"""Static geometry checks; these do not substitute for a vehicle or camera test."""
import collections
import sys
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
WORLD=ROOT/'worlds/sky_sentinel_utility_tunnel_world.world'
sys.path.insert(0,str(ROOT/'scripts'))
from device_state import read_configuration, build_model
DEVICES=ROOT/'config/inspection_targets.yaml'
TRUTH=ROOT/'config/anomaly_ground_truth.yaml'

def rot(v,r,p,y):
    x0,y0,z0=v; cr,sr=math.cos(r),math.sin(r); cp,sp=math.cos(p),math.sin(p); cy,sy=math.cos(y),math.sin(y)
    return ((cy*cp)*x0+(cy*sp*sr-sy*cr)*y0+(cy*sp*cr+sy*sr)*z0,
            sy*cp*x0+(sy*sp*sr+cy*cr)*y0+(sy*sp*cr-cy*sr)*z0,
            -sp*x0+cp*sr*y0+cp*cr*z0)

def invrot(v,r,p,y):
    cols=[rot(b,r,p,y) for b in ((1,0,0),(0,1,0),(0,0,1))]
    return tuple(sum(v[j]*c[j] for j in range(3)) for c in cols)

def distance(point,model,collision):
    mp=list(map(float,(model.findtext('pose') or '0 0 0 0 0 0').split()))
    cp=list(map(float,(collision.findtext('pose') or '0 0 0 0 0 0').split()))
    local=invrot(tuple(point[i]-mp[i] for i in range(3)),*mp[3:])
    local=invrot(tuple(local[i]-cp[i] for i in range(3)),*cp[3:])
    size=collision.findtext('./geometry/box/size')
    if size: half=[v/2 for v in map(float,size.split())]
    else:
        radius=float(collision.findtext('./geometry/cylinder/radius'))
        half=[radius,radius,float(collision.findtext('./geometry/cylinder/length'))/2]
    return math.sqrt(sum(max(abs(v)-h,0)**2 for v,h in zip(local,half)))

class AssetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world=ET.parse(WORLD).getroot().find('world')
        targets, truth=read_configuration(DEVICES,TRUTH)
        cls.devices=[{'id':d['device_id'],'type':d['device_type'],'position':d['world_pose'][:3], 'yaw':d['world_pose'][5], 'observe':d['observation_pose'][:3]+[d['observation_pose'][5]]} for d in targets]
        for d in targets: cls.world.append(build_model(d,truth[d['device_id']]['current_state']).find('model'))
        cls.models={m.get('name'):m for m in cls.world.findall('model')}
        cls.colliders=[(m,c) for m in cls.models.values() for c in m.findall('./link/collision')]

    def test_six_devices_and_states(self):
        for d in self.devices:
            m=self.models['inspection_'+d['id']]
            self.assertEqual([float(x) for x in m.findtext('pose').split()[:3]],d['position'])
            self.assertTrue(m.findall('./link/collision'))
            self.assertGreater(len(m.findall('./link/visual')),10)
        self.assertEqual(len([k for k in self.models if k.startswith('inspection_T')]),6)

    def test_navigation_at_one_point_five_metres(self):
        # Conservative 0.5 m vehicle sphere against all installed collision shapes.
        step = .25
        relevant = [(m, c) for m, c in self.colliders if m.get('name') != 'floor']
        def free(cell):
            x, y = (cell[0]+.5)*step, (cell[1]+.5)*step
            return all(distance((x,y,1.5), m, c) >= .5 for m,c in relevant)
        start=(int(4/step),int(14/step)); queue=collections.deque([start]); seen={start}
        while queue:
            x,y=queue.popleft()
            for q in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if 0 <= q[0] < 160 and 0 <= q[1] < 112 and q not in seen and free(q):
                    seen.add(q); queue.append(q)
        for d in self.devices:
            obs=d['observe']; cell=(int(obs[0]/step),int(obs[1]/step))
            self.assertIn(cell,seen,d['id'])

    def test_both_states_have_observation_clearance(self):
        targets, _ = read_configuration(DEVICES, TRUTH)
        base=[(m,c) for m in self.world.findall('model') if not m.get('name','').startswith('inspection_T') for c in m.findall('./link/collision')]
        for state in ('normal','anomaly'):
            models=[build_model(d,state).find('model') for d in targets]
            collision=base+[(m,c) for m in models for c in m.findall('./link/collision')]
            for target in targets:
                obs=target['observation_pose']; world=target['world_pose']; name='inspection_'+target['device_id']
                camera=[obs[0]+.25*math.cos(obs[5]),obs[1]+.25*math.sin(obs[5]),obs[2]]
                front={'valve':.40,'gauge':.13,'cabinet':.24}[target['device_type']]
                surface=[world[0]+front*math.cos(world[5]),world[1]+front*math.sin(world[5]),world[2]]
                for model,col in collision:
                    self.assertGreaterEqual(distance(obs[:3],model,col),.5,(state,name,model.get('name'),col.get('name')))
                    for j in range(1,100):
                        t=j/100;point=[camera[i]*(1-t)+surface[i]*t for i in range(3)]
                        self.assertGreater(distance(point,model,col),0,(state,name,model.get('name'),col.get('name')))

    def test_observation_clearance_and_view(self):
        for d in self.devices:
            obs=d['observe']; target=d['position']
            self.assertAlmostEqual(math.atan2(math.sin(math.atan2(target[1]-obs[1],target[0]-obs[0])-obs[3]),math.cos(math.atan2(target[1]-obs[1],target[0]-obs[0])-obs[3])),0,places=5)
            front={'valve': .40, 'gauge': .13, 'cabinet': .20}[d['type']]
            surface=[target[0]+front*math.cos(d['yaw']), target[1]+front*math.sin(d['yaw']), target[2]]
            for col in self.models['inspection_'+d['id']].findall('./link/collision'):
                for j in range(1,100):
                    t=j/100; point=[obs[i]*(1-t)+surface[i]*t for i in range(3)]
                    self.assertGreater(distance(point,self.models['inspection_'+d['id']],col),0,(d['id'],col.get('name')))
            for model,col in self.colliders:
                self.assertGreaterEqual(distance(obs[:3],model,col),.5,(d['id'],model.get('name'),col.get('name')))
                if model.get('name')=='inspection_'+d['id']: continue
                for j in range(1,20):
                    t=j/20; point=[obs[i]*(1-t)+target[i]*t for i in range(3)]
                    self.assertGreater(distance(point,model,col),0,(d['id'],model.get('name'),col.get('name')))

if __name__=='__main__': unittest.main()
