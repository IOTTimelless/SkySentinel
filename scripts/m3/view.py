"""Marker overlay in camera_init. Plan view is a slice, not invented free space."""
import numpy as np
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point


def point(p):
    return Point(x=float(p[0]),y=float(p[1]),z=float(p[2]))


def show(node):
    if not node.overlay.get_subscription_count():
        return
    def marker(i,kind,rgb,size):
        m=Marker()
        m.header.frame_id='camera_init'
        m.id=i
        m.type=kind
        m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b=map(float,rgb)
        m.color.a=1.
        m.scale.x=m.scale.y=m.scale.z=size
        return m
    for i,g in enumerate(node.results):
        done=g['status']=='ARRIVED'
        current=g['status']=='ACTIVE'
        color=(.24,1,.6) if done else (1,.52,.1) if current else (.53,.7,.83)
        m=marker(100+i,Marker.TEXT_VIEW_FACING,color,.19)
        m.text=g['id']+(' OK' if done else ' NEXT' if current else '')
        m.pose.position=point(np.array(g['xyz'])+[0,0,.32])
        node.overlay.publish(m)
    m=marker(1,Marker.TEXT_VIEW_FACING,(.45,.94,1.),.19)
    cov=node.status['coverage']['coverage_ratio'] if node.status else 0.
    m.text=f'M3   /   {cov:.1%} explored   /   {sum(g["status"]=="ARRIVED" for g in node.results)} of {len(node.results)} targets'
    m.pose.position=point([1,2.35,2.45])
    node.overlay.publish(m)
    if node.vol is None or node.drawn==node.rev:
        return
    node.drawn=node.rev
    v=node.vol
    k=int((2.-v.origin[2])/v.res)
    if not 0<=k<len(v.cells):
        return
    for kind,rgb in enumerate([(.55,.36,.74),(.06,.67,.69),(1.,.51,.12)]):
        m=marker(2+kind,Marker.CUBE_LIST,rgb,.14)
        m.scale.z=.016
        m.color.a=.26 if kind!=2 else .8
        xy=v.origin[:2]+(np.argwhere(v.cells[k]==kind)[:,::-1]+.5)*v.res
        m.points=[point([x,y,.02]) for x,y in xy if -3<x<8 and abs(y)<4]
        node.overlay.publish(m)
