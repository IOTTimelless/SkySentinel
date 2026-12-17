"""Lightweight RViz2 visualization publisher for SkySentinel M0.6.2.

Publishes:
- /sky_sentinel/viz/gt_path (Green in RViz2)
- /sky_sentinel/viz/lio_path (Cyan in RViz2)
- /sky_sentinel/viz/px4_path (Blue in RViz2)
- /sky_sentinel/viz/target_path (Orange in RViz2)
- /sky_sentinel/viz/markers (Zone-A bounding box, current target sphere, FSM status text)
- /sky_sentinel/motion/diagnostics (DiagnosticArray for health + FSM state)
"""
from __future__ import annotations

from collections import deque
from typing import Any, Optional

from ..core.health_monitor import HealthLevel, HealthSnapshot
from ..core.trajectory_manager import TrajectoryBounds

TOPIC_VIZ_GT_PATH = '/sky_sentinel/viz/gt_path'
TOPIC_VIZ_LIO_PATH = '/sky_sentinel/viz/lio_path'
TOPIC_VIZ_PX4_PATH = '/sky_sentinel/viz/px4_path'
TOPIC_VIZ_TARGET_PATH = '/sky_sentinel/viz/target_path'
TOPIC_VIZ_MARKERS = '/sky_sentinel/viz/markers'
TOPIC_DIAGNOSTICS = '/sky_sentinel/motion/diagnostics'


class MotionVisualizer:
    """Publishes Paths, Markers, and Diagnostics for RViz2 real-time inspection."""

    def __init__(self, node: Any, *, frame_id: str = 'world', max_path_points: int = 2000):
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import Path as RosPath
        from visualization_msgs.msg import MarkerArray

        self._node = node
        self.frame_id = frame_id
        self._max_points = int(max_path_points)

        self._gt_pub = node.create_publisher(RosPath, TOPIC_VIZ_GT_PATH, 10)
        self._lio_pub = node.create_publisher(RosPath, TOPIC_VIZ_LIO_PATH, 10)
        self._px4_pub = node.create_publisher(RosPath, TOPIC_VIZ_PX4_PATH, 10)
        self._target_pub = node.create_publisher(RosPath, TOPIC_VIZ_TARGET_PATH, 10)
        self._marker_pub = node.create_publisher(MarkerArray, TOPIC_VIZ_MARKERS, 10)
        self._diag_pub = node.create_publisher(DiagnosticArray, TOPIC_DIAGNOSTICS, 10)

        self._gt_pts: deque[tuple[float, float, float]] = deque(maxlen=self._max_points)
        self._lio_pts: deque[tuple[float, float, float]] = deque(maxlen=self._max_points)
        self._px4_pts: deque[tuple[float, float, float]] = deque(maxlen=self._max_points)

    def _make_path(self, pts: list[tuple[float, float, float]], stamp: Any) -> Any:
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path as RosPath

        msg = RosPath()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        for x, y, z in pts:
            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = self.frame_id
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = float(z)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        return msg

    def publish_gt_point(self, xyz: tuple[float, float, float], stamp: Any) -> None:
        self._gt_pts.append(xyz)
        self._gt_pub.publish(self._make_path(list(self._gt_pts), stamp))

    def publish_lio_point(self, xyz: tuple[float, float, float], stamp: Any) -> None:
        self._lio_pts.append(xyz)
        self._lio_pub.publish(self._make_path(list(self._lio_pts), stamp))

    def publish_px4_point(self, xyz: tuple[float, float, float], stamp: Any) -> None:
        self._px4_pts.append(xyz)
        self._px4_pub.publish(self._make_path(list(self._px4_pts), stamp))

    def publish_target_trajectory(self, pts: list[tuple[float, float, float]], stamp: Any) -> None:
        self._target_pub.publish(self._make_path(pts, stamp))

    def publish_markers(
        self,
        *,
        stamp: Any,
        bounds: TrajectoryBounds,
        current_target_world_enu: Optional[tuple[float, float, float]],
        fsm_state: str,
        abort_phase: str,
        mode: str,
    ) -> None:
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker, MarkerArray

        arr = MarkerArray()

        # 1. Zone-A test boundary wireframe box
        box = Marker()
        box.header.stamp = stamp
        box.header.frame_id = self.frame_id
        box.ns = 'zone_a_bounds'
        box.id = 0
        box.type = Marker.LINE_LIST
        box.action = Marker.ADD
        box.scale.x = 0.03
        box.color.r = 1.0
        box.color.g = 0.8
        box.color.b = 0.1
        box.color.a = 0.9

        xs = (bounds.x_min, bounds.x_max)
        ys = (bounds.y_min, bounds.y_max)
        zs = (bounds.z_min, bounds.z_max)
        corners = [(x, y, z) for x in xs for y in ys for z in zs]
        edges = [
            (0, 1), (2, 3), (4, 5), (6, 7),
            (0, 2), (1, 3), (4, 6), (5, 7),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ]
        for i, j in edges:
            p0 = Point(x=corners[i][0], y=corners[i][1], z=corners[i][2])
            p1 = Point(x=corners[j][0], y=corners[j][1], z=corners[j][2])
            box.points.extend([p0, p1])
        arr.markers.append(box)

        # 2. Current target position sphere (orange)
        tgt = Marker()
        tgt.header.stamp = stamp
        tgt.header.frame_id = self.frame_id
        tgt.ns = 'current_target'
        tgt.id = 1
        tgt.type = Marker.SPHERE
        if current_target_world_enu is not None:
            tgt.action = Marker.ADD
            tgt.pose.position.x = float(current_target_world_enu[0])
            tgt.pose.position.y = float(current_target_world_enu[1])
            tgt.pose.position.z = float(current_target_world_enu[2])
            tgt.pose.orientation.w = 1.0
            tgt.scale.x = tgt.scale.y = tgt.scale.z = 0.15
            tgt.color.r = 1.0
            tgt.color.g = 0.5
            tgt.color.b = 0.0
            tgt.color.a = 0.95
        else:
            tgt.action = Marker.DELETE
        arr.markers.append(tgt)

        # 3. Current motion state text overlay
        txt = Marker()
        txt.header.stamp = stamp
        txt.header.frame_id = self.frame_id
        txt.ns = 'motion_state_text'
        txt.id = 2
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = 0.5 * (bounds.x_min + bounds.x_max)
        txt.pose.position.y = 0.5 * (bounds.y_min + bounds.y_max)
        txt.pose.position.z = bounds.z_max + 0.35
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.22
        txt.color.r = 1.0
        txt.color.g = 1.0
        txt.color.b = 1.0
        txt.color.a = 1.0
        txt.text = f'Mode: {mode} | FSM: {fsm_state} ({abort_phase})'
        arr.markers.append(txt)

        self._marker_pub.publish(arr)

    def publish_diagnostics(self, stamp: Any, health: HealthSnapshot, fsm_state: str, guard_allowed: bool) -> None:
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

        arr = DiagnosticArray()
        arr.header.stamp = stamp
        for name, src in health.sources.items():
            st = DiagnosticStatus()
            st.name = f'sky_sentinel_motion/{name}'
            if src.status == HealthLevel.OK:
                st.level = DiagnosticStatus.OK
            elif src.status == HealthLevel.DEGRADED:
                st.level = DiagnosticStatus.WARN
            else:
                st.level = DiagnosticStatus.ERROR
            st.message = '; '.join(src.reasons) if src.reasons else 'OK'
            st.values = [
                KeyValue(key='status', value=src.status.value),
                KeyValue(key='age_wall_s', value=f'{src.age_wall_s:.3f}' if src.age_wall_s is not None else 'n/a'),
                KeyValue(key='rate_hz', value=f'{src.rate_hz:.2f}' if src.rate_hz is not None else 'n/a'),
                KeyValue(key='fsm_state', value=fsm_state),
                KeyValue(key='guard_allowed', value=str(guard_allowed)),
            ]
            arr.status.append(st)
        self._diag_pub.publish(arr)
