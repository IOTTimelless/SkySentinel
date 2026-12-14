#!/usr/bin/env python3
"""Apply one inspection device state by replacing just that Gazebo model."""
import argparse
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from generate_assets import valve, gauge, cabinet, fmt

ROOT = Path(__file__).resolve().parent.parent

def read_configuration(target_file, truth_file):
    targets = yaml.safe_load(Path(target_file).read_text())['devices']
    truth = yaml.safe_load(Path(truth_file).read_text())['devices']
    if len({d['device_id'] for d in targets}) != len(targets):
        raise ValueError('Duplicate device ID')
    if set(truth) != {d['device_id'] for d in targets}:
        raise ValueError('Target and ground truth IDs differ')
    return targets, truth

def build_model(target, state):
    if state not in ('normal', 'anomaly'):
        raise ValueError('state must be normal or anomaly')
    pose = target['world_pose']
    if len(pose) != 6:
        raise ValueError('world_pose must contain six values')
    d = {'id': target['device_id'], 'type': target['device_type'], 'position': pose[:3], **target[state+'_state']}
    if d['type'] == 'gauge' and not -135 <= d['needle_degrees'] <= 135:
        raise ValueError('needle angle outside -135..135 degrees')
    if d['type'] == 'cabinet' and not 0 <= d['door_degrees'] <= 90:
        raise ValueError('door angle outside 0..90 degrees')
    sdf=ET.Element('sdf',version='1.6')
    model=ET.SubElement(sdf,'model',name='inspection_'+d['id'])
    ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text=fmt(pose)
    link=ET.SubElement(model,'link',name='body')
    {'valve':valve,'gauge':gauge,'cabinet':cabinet}[d['type']](link,d)
    return sdf

def main():
    p=argparse.ArgumentParser(description="Update a scenario state without modifying the world file; restart the world to apply.")
    p.add_argument('device_id'); p.add_argument('--state',required=True,choices=('normal','anomaly'))
    p.add_argument('--targets',type=Path,default=ROOT/'config/inspection_targets.yaml')
    p.add_argument('--truth',type=Path,default=ROOT/'config/anomaly_ground_truth.yaml')
    args=p.parse_args()
    targets,truth=read_configuration(args.targets,args.truth)
    target=next((d for d in targets if d['device_id']==args.device_id),None)
    if target is None: p.error('Unknown device ID')
    build_model(target,args.state)  # validate before changing the scenario
    truth[args.device_id]['current_state']=args.state
    content=yaml.safe_dump({'devices':truth},sort_keys=False,allow_unicode=True)
    with tempfile.NamedTemporaryFile(mode='w',dir=args.truth.parent,prefix='.scenario-',delete=False) as f:
        temporary=Path(f.name);f.write(content)
    temporary.replace(args.truth)
    print(f"{args.device_id}: {args.state}; restart the world to apply")

if __name__=='__main__': main()
