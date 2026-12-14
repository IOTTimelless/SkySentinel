#!/usr/bin/env python3
"""Insert reproducible M0.4 native-SDF static obstacles into the base world."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from generate_assets import box, cylinder, fmt, text_strokes

WORLD = Path(__file__).resolve().parents[1] / 'worlds/sky_sentinel_utility_tunnel_world.world'
BEGIN = '    <!-- M0.4 generated obstacles begin -->'
END = '    <!-- M0.4 generated obstacles end -->'


def model(name, pos):
    m = ET.Element('model', name='m04_' + name)
    ET.SubElement(m, 'static').text = 'true'
    ET.SubElement(m, 'pose').text = fmt((*pos, 0, 0, 0))
    return m, ET.SubElement(m, 'link', name='body')


def physical_box(link, name, xyz, size, color='edge'):
    box(link, name, xyz, size, color)
    box(link, name+'_collision', xyz, size, color, collision=True)


def physical_cylinder(link, name, xyz, radius, length, color='steel', rpy=(0,0,0)):
    cylinder(link, name, xyz, radius, length, color, rpy)
    cylinder(link, name+'_collision', xyz, radius, length, color, rpy, collision=True)


def partition(name, x, y=20.7, yaw=0):
    m, link = model(name, (x,y,1.55))
    m.find('pose').text = fmt((x,y,1.55,0,0,yaw))
    physical_box(link, 'panel', (0,0,0), (.2,5.2,3.1), 'dark')
    for side in (-1, 1):
        for dy in (-2.48,0,2.48):
            box(link, f'rib_{side}_{dy}', (side*.106,dy,0), (.012,.08,3.05), 'steel')
        box(link, f'stripe_{side}', (side*.108,0,.65), (.012,5.0,.06), 'cyan', emissive=True)
    return m


def pipe(name, pos, length, radius, orientation, supports):
    m, link = model(name, pos)
    rpy = (math.pi/2,0,0) if orientation == 'y' else (0,math.pi/2,0)
    physical_cylinder(link, 'pipe', (0,0,0), radius, length, 'steel', rpy)
    for i,offset in enumerate((-length/2+.12,length/2-.12)):
        xyz=(0,offset,0) if orientation=='y' else (offset,0,0)
        physical_cylinder(link, 'flange_'+str(i), xyz, radius+.04, .05, 'edge', rpy)
        if supports:
            h=pos[2]-radius
            physical_box(link, 'support_'+str(i),(xyz[0],xyz[1],-radius-h/2),(.10,.10,h),'edge')
    if name == 'cross_pipe':
        physical_box(link, 'crossing_clamp', (0,0,.13), (.16,.16,.02), 'edge')
    return m


def all_models():
    result=[partition('g_west_partition',27),partition('g_east_partition',32),
            partition('g_end_partition',36.5,22,math.pi/2)]
    m,l=model('corridor_column',(10,14,2.25));physical_box(l,'column',(0,0,0),(.45,.45,4.5),'dark')
    box(l,'band',(0,0,.2),(.46,.46,.08),'orange');result.append(m)
    m,l=model('round_column',(20,15.9,2.25));physical_cylinder(l,'column',(0,0,0),.25,4.5,'edge');result.append(m)
    m,l=model('g_pillar',(25,22.5,2.25));physical_cylinder(l,'column',(0,0,0),.20,4.5,'edge')
    cylinder(l,'marker',(0,0,.5),.205,.06,'orange',emissive=True);result.append(m)
    result += [pipe('low_pipe',(19.5,10.5,.72),2.0,.12,'x',True),
               pipe('mid_pipe',(20,13.7,1.40),1.7,.13,'x',True),
               pipe('high_pipe',(25,14,3.4),2.6,.14,'y',True),
               pipe('cross_pipe',(25,14,3.12),2.0,.12,'x',False)]
    for name,pos,size in [('cross_beam',(20,14,3.05),(4.0,.22,.30)),
                          ('long_beam',(20,14,3.45),(.22,4.0,.24)),
                          ('cable_tray',(21.1,14,3.05),(.32,3.0,.20))]:
        m,l=model(name,pos);physical_box(l,'body',(0,0,0),size,'edge')
        if name == 'cross_beam':
            physical_box(l,'hanger',(0,0,.215),(.16,.16,.13),'steel')
            box(l,'clearance_plate',(2.015,0,0),(.02,.76,.22),'black')
            text_strokes(l,'clearance_cm','290',2.03,-.28,0,.10,'orange')
            # C and M complete the "290 CM" clearance label.
            for key, y, z, sy, sz in [('top',.08,.05,.07,.01),
                                       ('side',.045,0,.01,.10),
                                       ('bottom',.08,-.05,.07,.01)]:
                box(l,'unit_c_'+key,(2.03,y,z),(.006,sy,sz),'orange',emissive=True)
            text_strokes(l,'unit_m','M',2.03,.20,0,.10,'orange')
        result.append(m)
    m,l=model('cart',(15,14.7,.52));physical_box(l,'chassis',(0,0,0),(1.0,.62,.6),'dark')
    box(l,'shelf',(0,0,.32),(1.05,.67,.06),'steel')
    for i,x in enumerate((-.38,.38)):
        for j,y in enumerate((-.25,.25)):
            physical_cylinder(l,f'wheel_{i}_{j}',(x,y,-.39),.13,.09,'black',(math.pi/2,0,0))
    result.append(m)
    m,l=model('barrier',(19,17.5,.65));physical_box(l,'panel',(0,0,0),(1.2,.12,1.0),'orange')
    for x in (-.45,.45): physical_box(l,'foot_'+str(x),(x,0,-.58),(.14,.55,.14),'edge')
    result.append(m)
    m,l=model('toolbox',(22,10.2,.32));physical_box(l,'box',(0,0,0),(.65,.5,.64),'dark')
    box(l,'lid',(0,0,.33),(.67,.52,.04),'orange');result.append(m)
    return result


def main():
    text=WORLD.read_text()
    if BEGIN in text:
        start=text.index(BEGIN); end=text.index(END,start)+len(END)
        if text[end:end+1] == '\n':
            end += 1
        text=text[:start]+text[end:]
    models=all_models()
    for m in models: ET.indent(m,space='  ',level=2)
    body='\n'.join('    '+ET.tostring(m,encoding='unicode') for m in models)
    block=BEGIN+'\n'+body+'\n'+END+'\n'
    if text.count('  </world>') != 1: raise ValueError('world closing tag is ambiguous')
    WORLD.write_text(text.replace('  </world>',block+'  </world>'))

if __name__=='__main__': main()
