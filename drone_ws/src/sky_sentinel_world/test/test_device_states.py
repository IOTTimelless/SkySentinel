#!/usr/bin/env python3
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from device_state import read_configuration, build_model

class StatesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.targets,cls.truth=read_configuration(ROOT/'config/inspection_targets.yaml',ROOT/'config/anomaly_ground_truth.yaml')

    def test_both_states_of_all_devices(self):
        for target in self.targets:
            normal=build_model(target,'normal').find('model/link')
            fault=build_model(target,'anomaly').find('model/link')
            kind=target['device_type']
            if kind=='valve':
                self.assertIsNone(normal.find("visual[@name='marker_0']"))
                self.assertIsNotNone(fault.find("visual[@name='marker_0']"))
            elif kind=='gauge':
                for state,link in [('normal',normal),('anomaly',fault)]:
                    degrees=target[state+'_state']['needle_degrees']
                    pose=list(map(float,link.find("visual[@name='needle']/pose").text.split()))
                    self.assertAlmostEqual(pose[3],-math.radians(degrees),places=5)
                    pressure=(degrees+135)*10/270
                    self.assertEqual(pressure>=8,state=='anomaly')
            else:
                for state,link in [('normal',normal),('anomaly',fault)]:
                    red=link.find("visual[@name='indicator_0']/material/emissive")
                    green=link.find("visual[@name='indicator_1']/material/emissive")
                    self.assertEqual(red is not None,state=='anomaly')
                    self.assertEqual(green is not None,state=='normal')

    def test_state_change_only_updates_truth_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            truth=Path(tmp)/'truth.yaml';truth.write_text(yaml.safe_dump({'devices':self.truth}))
            before=(ROOT/'worlds/sky_sentinel_utility_tunnel_world.world').read_bytes()
            subprocess.run([sys.executable,str(ROOT/'scripts/device_state.py'),'T1','--state','anomaly','--truth',str(truth)],check=True,capture_output=True)
            self.assertEqual(yaml.safe_load(truth.read_text())['devices']['T1']['current_state'],'anomaly')
            self.assertEqual(before,(ROOT/'worlds/sky_sentinel_utility_tunnel_world.world').read_bytes())

if __name__=='__main__': unittest.main()
