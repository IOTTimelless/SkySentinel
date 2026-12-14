#!/usr/bin/env python3
"""Launch an isolated generated world from target definitions and scenario state."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from device_state import build_model, read_configuration


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--top-down',action='store_true')
    parser.add_argument('--targets',type=Path)
    parser.add_argument('--truth',type=Path)
    args=parser.parse_args()
    package=Path(__file__).resolve().parent.parent
    targets,truth=read_configuration(args.targets or package/'config/inspection_targets.yaml',args.truth or package/'config/anomaly_ground_truth.yaml')
    world=package/'worlds/sky_sentinel_utility_tunnel_world.world'
    tree=ET.parse(world);scene=tree.getroot().find('world')
    for target in reversed(targets):
        model=build_model(target,truth[target['device_id']]['current_state']).find('model')
        scene.insert(next((i for i,c in enumerate(scene) if c.tag=='model'),len(scene)),model)
    if args.top_down:
        roof=scene.find("model[@name='ceiling_modules']")
        if roof is None or roof.findall('.//collision'): raise RuntimeError('Expected visual-only ceiling')
        scene.remove(roof);scene.find('./gui/camera/pose').text='20 14 75 0 1.5707 0'
    env=os.environ.copy();env['GAZEBO_MODEL_DATABASE_URI']=''
    with tempfile.TemporaryDirectory(prefix='skysentinel-world-') as directory:
        path=Path(directory)/world.name
        tree.write(path,encoding='utf-8',xml_declaration=True)
        return subprocess.call(['gazebo','--verbose','-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',str(path)],env=env)

if __name__=='__main__': raise SystemExit(main())
