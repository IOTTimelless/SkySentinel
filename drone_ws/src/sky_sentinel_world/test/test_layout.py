#!/usr/bin/env python3
"""Geometric acceptance checks for the static tunnel skeleton."""
import collections
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

WORLD = Path(__file__).resolve().parents[1] / 'worlds/sky_sentinel_utility_tunnel_world.world'

class LayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(WORLD).getroot()
        cls.models = {m.attrib['name']: m for m in cls.root.findall('./world/model')}
        cls.walls = []
        for name, model in cls.models.items():
            if not name.startswith('wall_'):
                continue
            pose = list(map(float, model.findtext('pose').split()))
            size = list(map(float, model.findtext('./link/collision/geometry/box/size').split()))
            cls.walls.append((pose, size))

    def test_ground_and_wall_dimensions(self):
        floor = self.models['floor']
        self.assertEqual(floor.findtext('./link/collision/geometry/box/size'), '40 28 0.2')
        self.assertEqual(floor.findtext('pose'), '20 14 -0.1 0 0 0')
        self.assertGreater(len(self.walls), 8)
        for pose, size in self.walls:
            self.assertAlmostEqual(pose[2], 2.25)
            self.assertAlmostEqual(size[2], 4.5)
            self.assertGreaterEqual(pose[0] - size[0]/2, -0.11)
            self.assertLessEqual(pose[0] + size[0]/2, 40.11)
            self.assertGreaterEqual(pose[1] - size[1]/2, -0.11)
            self.assertLessEqual(pose[1] + size[1]/2, 28.11)
        for name, model in self.models.items():
            if name == 'floor' or name.startswith('wall_'):
                self.assertIsNotNone(model.find('./link/visual'), name)
                self.assertIsNotNone(model.find('./link/collision'), name)

    def test_specified_connector_centre_lines(self):
        connectors = [((7, 14), (7, 14)), ((14, 10), (14, 12)),
                      ((29, 10), (29, 12)), ((15, 16), (15, 18)),
                      ((29, 16), (29, 18))]
        for start, end in connectors:
            for k in range(21):
                x = start[0] + (end[0] - start[0]) * k / 20
                y = start[1] + (end[1] - start[1]) * k / 20
                for pose, size in self.walls:
                    dx = max(abs(x-pose[0])-size[0]/2, 0)
                    dy = max(abs(y-pose[1])-size[1]/2, 0)
                    self.assertGreaterEqual(math.hypot(dx, dy), .5, (x, y))

    def test_area_reachability_with_one_metre_clearance(self):
        # Flood fill at 0.25 m resolution, inflating walls by a 0.5 m disc.
        step = .25; nx, ny = 160, 112
        def free(ix, iy):
            x, y = (ix + .5)*step, (iy + .5)*step
            for p, s in self.walls:
                dx = max(abs(x-p[0])-s[0]/2, 0)
                dy = max(abs(y-p[1])-s[1]/2, 0)
                if math.hypot(dx, dy) < .5:
                    return False
            return True
        start = (int(4/step), int(14/step))
        seen = {start}; todo = collections.deque([start])
        while todo:
            x, y = todo.popleft()
            for q in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if 0 <= q[0] < nx and 0 <= q[1] < ny and q not in seen and free(*q):
                    seen.add(q); todo.append(q)
        for name, (x,y) in {'A':(4,14),'B':(25,14),'C':(14,22),'D':(12,7),'E':(29,7),'F':(20,14),'G':(30,22),'H':(30,14)}.items():
            self.assertIn((int(x/step),int(y/step)), seen, name)

if __name__ == '__main__':
    unittest.main()
