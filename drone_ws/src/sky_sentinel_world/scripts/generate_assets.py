#!/usr/bin/env python3
"""Regenerate inspection models within the world from a local scenario configuration."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
WORLD = ROOT / 'worlds/sky_sentinel_utility_tunnel_world.world'
CONFIG = ROOT / 'config/inspection_assets.json'
PALETTE = {'dark':'0.13 0.18 0.21 1', 'steel':'0.55 0.61 0.63 1', 'edge':'0.26 0.32 0.34 1', 'orange':'0.95 0.36 0.03 1', 'cyan':'0.02 0.8 0.9 1', 'white':'0.88 0.91 0.88 1', 'black':'0.015 0.025 0.03 1', 'red':'0.95 0.02 0.01 1', 'green':'0.04 0.95 0.18 1', 'leak':'0.04 0.65 0.92 1', 'dim_red':'0.18 0.015 0.01 1', 'dim_green':'0.01 0.18 0.025 1'}

def fmt(values):
    return ' '.join(f'{x:.7g}' for x in values)

def box(link, name, xyz, size, color, rpy=(0,0,0), collision=False, emissive=False):
    el = ET.SubElement(link, 'collision' if collision else 'visual', name=name)
    ET.SubElement(el, 'pose').text = fmt((*xyz, *rpy))
    geom = ET.SubElement(el, 'geometry'); shape = ET.SubElement(geom, 'box')
    ET.SubElement(shape, 'size').text = fmt(size)
    if not collision: material(el, color, emissive)
    return el

def cylinder(link, name, xyz, radius, length, color, rpy=(0,0,0), collision=False, emissive=False):
    el = ET.SubElement(link, 'collision' if collision else 'visual', name=name)
    ET.SubElement(el, 'pose').text = fmt((*xyz, *rpy))
    geom = ET.SubElement(el, 'geometry'); shape = ET.SubElement(geom, 'cylinder')
    ET.SubElement(shape, 'radius').text = str(radius); ET.SubElement(shape, 'length').text = str(length)
    if not collision: material(el, color, emissive)
    return el

def material(el, color, emissive=False):
    m=ET.SubElement(el,'material')
    for tag in ('ambient','diffuse'): ET.SubElement(m,tag).text=PALETTE[color]
    if emissive: ET.SubElement(m,'emissive').text=PALETTE[color]

def text_strokes(link, prefix, text, x, y, z, scale, color='white'):
    # Seven-segment digits and T/M/P/A strokes on the YZ plane, readable from +X.
    segs={'0':'ab cdef'.replace(' ',''),'1':'bc','2':'abged','3':'abgcd','4':'fgbc','5':'afgcd','6':'afgecd','7':'abc','8':'abcdefg','9':'abfgcd','T':'ahi','M':'bcef','P':'abfge','A':'abcefg','a':'abcdeg'}
    pos={'a':(0,.5,.75,.08),'g':(0,0,.75,.08),'d':(0,-.5,.75,.08),'f':(-.4,.25,.08,.45),'b':(.4,.25,.08,.45),'e':(-.4,-.25,.08,.45),'c':(.4,-.25,.08,.45),'h':(0,.25,.08,.45),'i':(0,-.25,.08,.45)}
    for i,ch in enumerate(text):
        if ch == 'M':
            for k, sign in enumerate((-1, 1)):
                box(link,f'{prefix}_{i}_diag_{k}',(x,y+(i*1.15+sign*.2)*scale,z+.2*scale),(.006,.07*scale,.55*scale),color,(-sign*.65,0,0),emissive=True)
        for s in segs.get(ch,''):
            dy,dz,sy,sz=pos[s]; box(link,f'{prefix}_{i}_{s}',(x,y+(i*1.15+dy)*scale,z+dz*scale),(.006,sy*scale,sz*scale),color,emissive=True)

def label(link, ident, x, y, z):
    box(link,'number_plate',(x-.008,y+.12,z),(.015,.38,.18),'black')
    text_strokes(link,'id',ident,x,y,z,.11)

def valve(link, d):
    # Pipe runs along local Y; the hand wheel faces local +X.
    cylinder(link,'pipe',(0,0,0),.16,1.65,'steel',(math.pi/2,0,0))
    cylinder(link,'pipe_collision',(0,0,0),.17,1.65,'steel',(math.pi/2,0,0),True)
    for j,y in enumerate((-.52,.52)):
        cylinder(link,f'flange_{j}',(0,y,0),.23,.06,'edge',(math.pi/2,0,0))
        for i in range(8):
            a=2*math.pi*i/8
            cylinder(link,f'bolt_{j}_{i}',(.19*math.cos(a),y-.04,.19*math.sin(a)),.024,.025,'steel',(math.pi/2,0,0))
    cylinder(link,'body',(0,0,0),.25,.34,'dark',(0,math.pi/2,0))
    cylinder(link,'wheel_hub',(.23,0,0),.055,.19,'steel',(0,math.pi/2,0))
    for i in range(16):
        a=2*math.pi*i/16; y=.31*math.cos(a);z=.31*math.sin(a)
        box(link,f'rim_{i}',(.34,y,z),(.035,.13,.035),'orange',(a+math.pi/2,0,0))
    for i in range(4):
        a=math.pi*i/4
        box(link,f'spoke_{i}',(.34,0,0),(.025,.60,.025),'steel',(a,0,0))
    box(link,'wheel_collision',(.32,0,0),(.12,.66,.66),'dark',collision=True)
    for j,y in enumerate((-.65,.65)):
        box(link,f'support_{j}',(0,y,-(d['position'][2]+.17)/2),(.12,.12,d['position'][2]-.17),'edge')
        box(link,f'support_collision_{j}',(0,y,-(d['position'][2]+.17)/2),(.12,.12,d['position'][2]-.17),'dark',collision=True)
    label(link,d['id'],.37,-.13,.45)
    if d['leak']:
        for j in range(3): cylinder(link,f'marker_{j}',(.22,.15+j*.055,-.34-j*.10),.055-j*.01,.12,'leak',emissive=True)

def gauge(link,d):
    cylinder(link,'housing',(0,0,0),.33,.14,'steel',(0,math.pi/2,0))
    cylinder(link,'face',(.074,0,0),.28,.012,'white',(0,math.pi/2,0))
    cylinder(link,'gauge_collision',(0,0,0),.33,.16,'steel',(0,math.pi/2,0),True)
    for i in range(11):
        a=math.radians(-135+i*27); y=.235*math.sin(a);z=.235*math.cos(a)
        box(link,f'tick_{i}',(.085,y,z),(.008,.012,.05 if i%5==0 else .027),'orange' if i>=8 else 'black',(-a,0,0))
    for j,(digit,y,z) in enumerate((('0',-.19,-.10),('5',0,.17),('1',.13,-.10),('0',.18,-.10))):
        text_strokes(link,f'dial_{j}',digit,.092,y,z,.045,'black')
    text_strokes(link,'unit','MPa',.094,-.065,-.14,.032,'black')
    angle=math.radians(d['needle_degrees'])
    box(link,'needle',(.102,.09*math.sin(angle),.09*math.cos(angle)),(.012,.015,.18),'red',(-angle,0,0))
    cylinder(link,'hub',(.115,0,0),.025,.02,'dark',(0,math.pi/2,0))
    box(link,'post',(0,0,-(d['position'][2]+.30)/2),(.08,.08,d['position'][2]-.30),'steel')
    box(link,'post_collision',(0,0,-(d['position'][2]+.30)/2),(.08,.08,d['position'][2]-.30),'steel',collision=True)
    label(link,d['id'],.11,-.12,.43)

def cabinet(link,d):
    box(link,'case',(-.08,0,0),(.42,.86,1.8),'dark')
    box(link,'case_collision',(-.08,0,0),(.42,.86,1.8),'dark',collision=True)
    for y in (-.42,.42): box(link,f'frame_{y}',(.145,y,0),(.035,.035,1.8),'steel')
    angle=-math.radians(d['door_degrees']); hinge_y=-.41
    # Closed leaf spans local y -0.41..0.41, front is +X.
    center=(.16-.41*math.sin(angle),hinge_y+.41*math.cos(angle),0)
    box(link,'door',center,(.05,.82,1.72),'edge',(0,0,angle))
    box(link,'door_collision',center,(.05,.82,1.72),'edge',(0,0,angle),True)
    # Door-mounted panel features transform with the door.
    def point(x,y,z): return (.16+x*math.cos(angle)-y*math.sin(angle),hinge_y+x*math.sin(angle)+y*math.cos(angle),z)
    box(link,'control_panel',point(.035,.40,.48),(.025,.48,.32),'black',(0,0,angle))
    for i,color in enumerate(('red','green')):
        on = d['red']==(color=='red')
        cylinder(link,f'indicator_{i}',point(.058,.31+i*.17,.5),.045,.018,color if on else 'dim_'+color,(0,math.pi/2,angle),emissive=on)
    box(link,'nameplate',point(.04,.4,.17),(.014,.42,.12),'steel',(0,0,angle))
    # Visible inner panel and controls when the door is open.
    box(link,'inner_panel',(.145,0,.20),(.025,.66,1.05),'steel')
    box(link,'inner_screen',(.16,0,.40),(.012,.45,.24),'black')
    for j in range(3):
        cylinder(link,f'inner_button_{j}',(.17,-.18+j*.18,.08),.035,.018,('cyan','orange','red')[j],(0,math.pi/2,0),emissive=True)
    # Fixed ID plate stays visible when the door is open.
    label(link,d['id'],.152,-.14,.98)
    for i in range(4): box(link,f'vent_{i}',(-.295,0,-.45+i*.09),(.012,.55,.025),'steel')

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,default=CONFIG);p.add_argument('--world',type=Path,default=WORLD); args=p.parse_args()
    data=json.loads(args.config.read_text()); devices=data['devices']
    if sorted(d['id'] for d in devices)!=['T1','T2','T3','T4','T5','T6']: raise ValueError('Exactly T1–T6 required')
    for d in devices:
        if d['type']=='gauge' and not -135 <= d['needle_degrees'] <= 135: raise ValueError('Gauge angle out of range')
        if d['type']=='cabinet' and not 0 <= d['door_degrees'] <= 90: raise ValueError('Door angle out of range')
    tree=ET.parse(args.world);world=tree.getroot().find('world')
    for child in list(world):
        if child.get('name','').startswith(('inspection_T','inspection_worklight_')): world.remove(child)
    for d in devices:
        model=ET.Element('model',name='inspection_'+d['id']); world.insert(next((i for i, child in enumerate(world) if child.tag == 'model'), len(world)), model); ET.SubElement(model,'static').text='true'; ET.SubElement(model,'pose').text=fmt((*d['position'],0,0,d['yaw']))
        link=ET.SubElement(model,'link',name='body'); {'valve':valve,'gauge':gauge,'cabinet':cabinet}[d['type']](link,d)
    for i,(x,y) in enumerate(((14,23),(12.5,6.5),(29,7.5))):
        light=ET.SubElement(world,'light',name=f'inspection_worklight_{i}',type='point');ET.SubElement(light,'pose').text=fmt((x,y,3.8,0,0,0));ET.SubElement(light,'cast_shadows').text='false';ET.SubElement(light,'diffuse').text='0.6 0.6 0.6 1';ET.SubElement(light,'specular').text='0.1 0.1 0.1 1';a=ET.SubElement(light,'attenuation');ET.SubElement(a,'range').text='9';ET.SubElement(a,'constant').text='1';ET.SubElement(a,'linear').text='.12';ET.SubElement(a,'quadratic').text='.04'
    ET.indent(tree,space='  '); tree.write(args.world,encoding='unicode',xml_declaration=True)

if __name__=='__main__': main()
