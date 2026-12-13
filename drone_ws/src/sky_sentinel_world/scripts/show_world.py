#!/usr/bin/env python3
"""Launch the installed world, optionally removing the visual-only roof for inspection."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--top-down', action='store_true', help='hide visual-only ceiling for top-down debugging')
    args = parser.parse_args()
    package = Path(__file__).resolve().parent.parent
    world = package / 'worlds' / 'sky_sentinel_utility_tunnel_world.world'
    env = os.environ.copy()
    env['GAZEBO_MODEL_DATABASE_URI'] = ''
    command = ['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so']
    if not args.top_down:
        return subprocess.call(command + [str(world)], env=env)
    tree = ET.parse(world)
    scene = tree.getroot().find('world')
    roof = scene.find("model[@name='ceiling_modules']")
    if roof is None or roof.findall('.//collision'):
        raise RuntimeError('Expected a visual-only ceiling_modules model')
    scene.remove(roof)
    scene.find('./gui/camera/pose').text = '20 14 75 0 1.5707 0'
    with tempfile.TemporaryDirectory(prefix='skysentinel-world-') as directory:
        debug_world = Path(directory) / world.name
        tree.write(debug_world, encoding='utf-8', xml_declaration=True)
        return subprocess.call(command + [str(debug_world)], env=env)


if __name__ == '__main__':
    raise SystemExit(main())
