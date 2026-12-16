"""RViz2 mission status and tri-state map slice overlay in camera_init."""
from __future__ import annotations

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker


def _point(p) -> Point:
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def publish_mission_overlay(node) -> None:
    """Publish target labels, exploration coverage HUD, and z=2.0m tri-state voxel slice."""
    if not node.overlay.get_subscription_count():
        return

    def marker(marker_id: int, kind: int, rgb, size: float) -> Marker:
        m = Marker()
        m.header.frame_id = "camera_init"
        m.id = marker_id
        m.type = kind
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = map(float, rgb)
        m.color.a = 1.0
        m.scale.x = m.scale.y = m.scale.z = float(size)
        return m

    for i, g in enumerate(node.results):
        done = g["status"] == "ARRIVED"
        current = g["status"] == "ACTIVE"
        color = (0.24, 1.0, 0.6) if done else (1.0, 0.52, 0.1) if current else (0.53, 0.7, 0.83)
        m = marker(100 + i, Marker.TEXT_VIEW_FACING, color, 0.19)
        m.text = g["id"] + (" OK" if done else " NEXT" if current else "")
        m.pose.position = _point(np.array(g["xyz"]) + [0, 0, 0.32])
        node.overlay.publish(m)

    m = marker(1, Marker.TEXT_VIEW_FACING, (0.45, 0.94, 1.0), 0.19)
    cov = node.status["coverage"]["coverage_ratio"] if node.status else 0.0
    arrived = sum(g["status"] == "ARRIVED" for g in node.results)
    phase_label = getattr(getattr(node, "lifecycle", None), "phase", None)
    prefix = phase_label.value if phase_label is not None else "M3"
    m.text = f"{prefix}   /   {cov:.1%} explored   /   {arrived} of {len(node.results)} targets"
    m.pose.position = _point([1.0, 2.35, 2.45])
    node.overlay.publish(m)

    if node.vol is None or node.drawn == node.rev:
        return
    node.drawn = node.rev
    v = node.vol
    k = int((2.0 - v.origin[2]) / v.res)
    if not 0 <= k < len(v.cells):
        return
    for kind, rgb in enumerate([(0.55, 0.36, 0.74), (0.06, 0.67, 0.69), (1.0, 0.51, 0.12)]):
        m = marker(2 + kind, Marker.CUBE_LIST, rgb, 0.14)
        m.scale.z = 0.016
        m.color.a = 0.26 if kind != 2 else 0.8
        xy = v.origin[:2] + (np.argwhere(v.cells[k] == kind)[:, ::-1] + 0.5) * v.res
        m.points = [_point([x, y, 0.02]) for x, y in xy if -3 < x < 8 and abs(y) < 4]
        node.overlay.publish(m)


show = publish_mission_overlay
