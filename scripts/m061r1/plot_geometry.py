#!/usr/bin/env python3
"""Plot SDF collision envelope and proposed path, not a flight validation."""
import argparse,xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from geometry import vehicle_radius
p=argparse.ArgumentParser();p.add_argument('model');p.add_argument('output');a=p.parse_args()
m=ET.parse(a.model).getroot().find('model');r,parts=vehicle_radius(m)
f=plt.figure(figsize=(11,5));ax=f.add_subplot(121,projection='3d')
for link in m.findall('link'):
 pose=[float(x) for x in (link.findtext('pose') or '0 0 0 0 0 0').split()];x,y,z=pose[:3]
 if link.get('name','').startswith('rotor_'):
  theta=np.linspace(0,2*np.pi,100);ax.plot(x+.128*np.cos(theta),y+.128*np.sin(theta),z+np.zeros_like(theta),color='orange')
ax.scatter([0],[0],[0],color='black');u=np.linspace(0,2*np.pi,32);v=np.linspace(0,np.pi,20)
ax.plot_wireframe(r*np.outer(np.cos(u),np.sin(v)),r*np.outer(np.sin(u),np.sin(v)),r*np.outer(np.ones_like(u),np.cos(v)),rstride=3,cstride=3,color='steelblue',alpha=.35)
ax.set_title('SDF rotor disks + collision bound');ax.set_xlabel('x m');ax.set_ylabel('y m');ax.set_zlabel('z m');ax.set_box_aspect((1,1,1))
b=f.add_subplot(122,projection='3d');b.plot([4,4,4.5,4,4],[14]*5,[.055,1,1,1,.055],marker='o');b.set_xlabel('world x m');b.set_ylabel('world y m');b.set_zlabel('world z m');b.set_title('Original = candidate, not flight approved');f.tight_layout();f.savefig(a.output,dpi=140)
