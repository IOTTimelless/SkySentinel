#!/usr/bin/env python3
"""Static navigation acceptance; does not imply control or sensor acceptance."""
import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from test_inspection_assets import distance

WORLD = Path(__file__).resolve().parents[1] / 'worlds/sky_sentinel_utility_tunnel_world.world'
ROOT = WORLD.parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from device_state import build_model, read_configuration

class NavigationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        world = ET.parse(WORLD).getroot().find('world')
        targets, truth = read_configuration(ROOT / 'config/inspection_targets.yaml',
                                            ROOT / 'config/anomaly_ground_truth.yaml')
        for target in targets:
            world.append(build_model(target, truth[target['device_id']]['current_state']).find('model'))
        cls.models = world.findall('model')
        cls.obstacles = [m for m in cls.models if m.get('name', '').startswith('m04_')]
        cls.colliders = [(m, c) for m in cls.models if m.get('name') != 'floor' for c in m.findall('./link/collision')]

    def test_expected_categories_have_physical_and_visual_geometry(self):
        names = {m.get('name') for m in self.obstacles}
        for name in ('m04_g_west_partition', 'm04_g_east_partition', 'm04_g_end_partition',
                     'm04_corridor_column', 'm04_round_column', 'm04_g_pillar', 'm04_low_pipe',
                     'm04_mid_pipe', 'm04_high_pipe', 'm04_cross_pipe', 'm04_cross_beam',
                     'm04_long_beam', 'm04_cable_tray', 'm04_cart', 'm04_barrier', 'm04_toolbox'):
            self.assertIn(name, names)
        for model in self.obstacles:
            self.assertTrue(model.findall('./link/visual'), model.get('name'))
            self.assertTrue(model.findall('./link/collision'), model.get('name'))

    def test_g_branch_routes_have_clearance(self):
        # Each leg is reversible; 0.60 m sphere is larger than the rotor collision envelope.
        paths = [[(4,14),(8,13.0),(11,13.0),(16.5,13.0),(18,12.8),
                  (22,12.8),(23.5,14),(26,14),(29,14),(29,17)],
                 [(29,17),(29,24.6),(24.1,24.6),(24.1,20),(25,20)],
                 [(29,17),(29,21)],
                 [(29,17),(29,24.6),(37.4,24.6)],
                 [(29,17),(29,24.6),(33,24.6),(33,20),(37.4,20)]]
        for route in paths:
            for a,b in zip(route, route[1:]):
                n = math.ceil(math.dist(a,b)/.1)
                for i in range(n+1):
                    t=i/n; p=(a[0]*(1-t)+b[0]*t,a[1]*(1-t)+b[1]*t,1.5)
                    for model,col in self.colliders:
                        self.assertGreaterEqual(distance(p,model,col),.6,(p,model.get('name')))

    def test_partition_blocks_direct_sight_to_west_dead_end(self):
        m=next((m for m in self.obstacles if m.get('name')=='m04_g_west_partition'),None)
        self.assertIsNotNone(m)
        col=m.find('./link/collision')
        points=[(29-4*t/100,17+3*t/100,1.5) for t in range(101)]
        self.assertTrue(any(distance(p,m,col)==0 for p in points))

    def test_east_partition_creates_a_transverse_branch(self):
        m=next(m for m in self.obstacles if m.get('name')=='m04_g_end_partition')
        pose=[float(v) for v in m.findtext('pose').split()]
        self.assertAlmostEqual(pose[5], math.pi/2, places=5)
        self.assertAlmostEqual(pose[1], 22.0)

    def test_middle_pipe_blocks_low_layer_but_has_overhead_route(self):
        m=next(m for m in self.obstacles if m.get('name')=='m04_mid_pipe')
        self.assertLess(distance((20,13.7,1.5),m,m.find('./link/collision')), .6)
        for i in range(19):
            p=(20,12.8+i*.1,2.25)
            for model,col in self.colliders:
                self.assertGreaterEqual(distance(p,model,col),.6,(p,model.get('name')))
        for y in (12.8, 14.6):
            for i in range(16):
                p=(20,y,1.5+i*.05)
                for model,col in self.colliders:
                    self.assertGreaterEqual(distance(p,model,col),.6,(p,model.get('name')))

if __name__=='__main__': unittest.main()
