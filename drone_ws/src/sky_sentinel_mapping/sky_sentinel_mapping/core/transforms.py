#!/usr/bin/env python3
"""Explicit coordinate frame transforms and reference-point guards for SkySentinel.

Conventions:
- Gazebo / ROS world, camera_init: ENU (X=East, Y=North, Z=Up)
- ROS body / ros_imu_link / mid360_link: FLU (X=Forward, Y=Left, Z=Up)
- PX4 local_position: NED (X=North, Y=East, Z=Down)
- PX4 body: FRD (X=Forward, Y=Right, Z=Down)
- Quaternions in ROS order [x, y, z, w] unless explicitly named *_wxyz.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

C_ENU_TO_NED = np.array(
    [
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ],
    dtype=float,
)

C_NED_TO_ENU = C_ENU_TO_NED.T  # Symmetric orthogonal involution

C_FLU_TO_FRD = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
    ],
    dtype=float,
)

C_FRD_TO_FLU = C_FLU_TO_FRD.T  # Symmetric orthogonal involution


def enu_to_ned_pos(p_enu) -> np.ndarray:
    """Convert 3D position vector from ENU [E, N, U] to NED [N, E, D]."""
    v = np.asarray(p_enu, dtype=float)
    if v.shape != (3,):
        raise ValueError(f'expected 3-vector, got {v.shape}')
    return C_ENU_TO_NED @ v


def ned_to_enu_pos(p_ned) -> np.ndarray:
    """Convert 3D position vector from NED [N, E, D] to ENU [E, N, U]."""
    v = np.asarray(p_ned, dtype=float)
    if v.shape != (3,):
        raise ValueError(f'expected 3-vector, got {v.shape}')
    return C_NED_TO_ENU @ v


def flu_to_frd_vec(v_flu) -> np.ndarray:
    """Convert 3D body-frame vector from FLU to FRD."""
    v = np.asarray(v_flu, dtype=float)
    if v.shape != (3,):
        raise ValueError(f'expected 3-vector, got {v.shape}')
    return C_FLU_TO_FRD @ v


def frd_to_flu_vec(v_frd) -> np.ndarray:
    """Convert 3D body-frame vector from FRD to FLU."""
    v = np.asarray(v_frd, dtype=float)
    if v.shape != (3,):
        raise ValueError(f'expected 3-vector, got {v.shape}')
    return C_FRD_TO_FLU @ v


def enu_flu_to_ned_frd_quat(q_xyzw) -> np.ndarray:
    """Convert orientation quaternion (ROS [x,y,z,w]) from ENU/FLU to PX4 NED/FRD [w,x,y,z]."""
    r_enu_flu = Rotation.from_quat(np.asarray(q_xyzw, dtype=float)).as_matrix()
    r_ned_frd = C_ENU_TO_NED @ r_enu_flu @ C_FRD_TO_FLU
    q = Rotation.from_matrix(r_ned_frd).as_quat()  # [x, y, z, w]
    return np.array([q[3], q[0], q[1], q[2]], dtype=float)


def ned_frd_to_enu_flu_quat(q_wxyz) -> np.ndarray:
    """Convert orientation quaternion (PX4 [w,x,y,z]) from NED/FRD to ROS ENU/FLU [x,y,z,w]."""
    qw = np.asarray(q_wxyz, dtype=float)
    if qw.shape != (4,):
        raise ValueError(f'expected 4-element quaternion [w,x,y,z], got {qw.shape}')
    r_ned_frd = Rotation.from_quat([qw[1], qw[2], qw[3], qw[0]]).as_matrix()
    r_enu_flu = C_NED_TO_ENU @ r_ned_frd @ C_FLU_TO_FRD
    return Rotation.from_matrix(r_enu_flu).as_quat()  # [x, y, z, w]


def transform_point(trans, quat_xyzw, point) -> np.ndarray:
    """Apply SE(3) transform (trans, quat_xyzw) to a 3D point: t + R * p."""
    t = np.asarray(trans, dtype=float)
    p = np.asarray(point, dtype=float)
    r = Rotation.from_quat(np.asarray(quat_xyzw, dtype=float))
    return t + r.apply(p)


def compose_se3(t_ab, q_ab_xyzw, t_bc, q_bc_xyzw) -> tuple[np.ndarray, np.ndarray]:
    """Compose SE(3) transforms T_ac = T_ab * T_bc."""
    r_ab = Rotation.from_quat(np.asarray(q_ab_xyzw, dtype=float))
    r_bc = Rotation.from_quat(np.asarray(q_bc_xyzw, dtype=float))
    t_ac = np.asarray(t_ab, dtype=float) + r_ab.apply(np.asarray(t_bc, dtype=float))
    q_ac = (r_ab * r_bc).as_quat()
    return t_ac, q_ac


def invert_se3(trans, quat_xyzw) -> tuple[np.ndarray, np.ndarray]:
    """Invert SE(3) transform (trans, quat_xyzw)."""
    r_inv = Rotation.from_quat(np.asarray(quat_xyzw, dtype=float)).inv()
    t_inv = -r_inv.apply(np.asarray(trans, dtype=float))
    return t_inv, r_inv.as_quat()


def assert_same_reference_point(gt_ref: str, est_ref: str) -> None:
    """Raise ValueError if two pose streams represent different physical reference points.

    Prevents silent comparison of e.g. model origin (base_link) against IMU link
    (ros_imu_link) or LiDAR link (mid360_link).
    """
    canonical = {
        'base_link': 'model_origin',
        'iris_mid360': 'model_origin',
        'model': 'model_origin',
        'model_origin': 'model_origin',
        'ros_imu_link': 'imu_link',
        'iris_mid360::ros_imu_link': 'imu_link',
        'body': 'imu_link',
        'imu': 'imu_link',
        'imu_link': 'imu_link',
        'mid360_link': 'lidar_link',
        'iris_mid360::mid360_link': 'lidar_link',
        'mid360_s1_sensor': 'lidar_link',
        'lidar': 'lidar_link',
        'lidar_link': 'lidar_link',
    }
    g = canonical.get(gt_ref)
    e = canonical.get(est_ref)
    if g is None or e is None:
        raise ValueError(f'unknown reference point: gt_ref={gt_ref!r}, est_ref={est_ref!r}')
    if g != e:
        raise ValueError(
            f'reference point mismatch: cannot compare {gt_ref!r} ({g}) directly against {est_ref!r} ({e})'
        )


class OneShotWorldAnchorGuard:
    """Enforces that world -> camera_init is anchored at most ONCE and never updated dynamically."""

    def __init__(self):
        self._translation: np.ndarray | None = None
        self._quaternion: np.ndarray | None = None
        self._locked: bool = False

    @property
    def is_locked(self) -> bool:
        return self._locked

    def set_initial_anchor(self, translation, quaternion_xyzw) -> None:
        if self._locked:
            raise RuntimeError(
                'dynamic Ground Truth correction prohibited: world -> camera_init anchor is already locked'
            )
        t = np.asarray(translation, dtype=float)
        q = np.asarray(quaternion_xyzw, dtype=float)
        if t.shape != (3,) or q.shape != (4,) or not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
            raise ValueError('invalid anchor transform')
        self._translation = t.copy()
        self._quaternion = q.copy()
        self._locked = True

    def transform_lio_to_world(self, lio_pos) -> np.ndarray:
        if not self._locked:
            raise RuntimeError('world -> camera_init anchor not initialized')
        return transform_point(self._translation, self._quaternion, lio_pos)


def planar_anchor_to_world(
    x: float,
    y: float,
    z: float,
    origin_x: float,
    origin_y: float,
    origin_z: float,
    yaw_rad: float = 0.0,
) -> tuple[float, float, float]:
    """Convert camera_init ENU point to world ENU using a fixed yaw+translation anchor."""
    c = float(np.cos(yaw_rad))
    s = float(np.sin(yaw_rad))
    return (
        float(origin_x) + c * float(x) - s * float(y),
        float(origin_y) + s * float(x) + c * float(y),
        float(origin_z) + float(z),
    )


def world_to_planar_anchor(
    wx: float,
    wy: float,
    wz: float,
    origin_x: float,
    origin_y: float,
    origin_z: float,
    yaw_rad: float = 0.0,
) -> tuple[float, float, float]:
    """Convert world ENU point to camera_init ENU using the inverse yaw+translation anchor."""
    dx = float(wx) - float(origin_x)
    dy = float(wy) - float(origin_y)
    dz = float(wz) - float(origin_z)
    c = float(np.cos(yaw_rad))
    s = float(np.sin(yaw_rad))
    return (
        c * dx + s * dy,
        -s * dx + c * dy,
        dz,
    )


class FrameTransformRegistry:
    """Single authoritative SE(3) frame graph for SkySentinel core modules.

    Covers world, map, odom, camera_init, base_link, and sensor frames
    (ros_imu_link, mid360_link, camera_link). Pure NumPy/SciPy, zero ROS imports.
    """

    CANONICAL_FRAMES = frozenset({
        'world', 'map', 'odom', 'camera_init', 'base_link',
        'ros_imu_link', 'mid360_link', 'camera_link',
    })

    def __init__(self) -> None:
        self._edges: dict[tuple[str, str], tuple[np.ndarray, np.ndarray]] = {}

    def register_se3(self, parent_frame: str, child_frame: str, trans, quat_xyzw) -> None:
        """Register bidirectional SE(3) transform T_parent_child."""
        t = np.asarray(trans, dtype=float)
        q = np.asarray(quat_xyzw, dtype=float)
        if t.shape != (3,) or q.shape != (4,) or not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
            raise ValueError(f'invalid SE(3) transform {parent_frame}->{child_frame}')
        self._edges[(parent_frame, child_frame)] = (t.copy(), q.copy())
        self._edges[(child_frame, parent_frame)] = invert_se3(t, q)

    def lookup(self, target_frame: str, source_frame: str) -> tuple[np.ndarray, np.ndarray]:
        """Resolve T_target_source via BFS across registered edges."""
        if target_frame == source_frame:
            return np.zeros(3, dtype=float), np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
        direct = self._edges.get((target_frame, source_frame))
        if direct is not None:
            return direct
        queue: list[tuple[str, np.ndarray, np.ndarray]] = [
            (target_frame, np.zeros(3, dtype=float), np.array([0.0, 0.0, 0.0, 1.0], dtype=float))
        ]
        visited = {target_frame}
        while queue:
            cur, t_tc, q_tc = queue.pop(0)
            for (parent, child), (t_pc, q_pc) in self._edges.items():
                if parent != cur or child in visited:
                    continue
                t_new, q_new = compose_se3(t_tc, q_tc, t_pc, q_pc)
                if child == source_frame:
                    return t_new, q_new
                visited.add(child)
                queue.append((child, t_new, q_new))
        raise KeyError(f'no transform path from {source_frame!r} to {target_frame!r}')

    def transform_point(self, target_frame: str, source_frame: str, point) -> np.ndarray:
        """Transform a 3D point from `source_frame` into `target_frame`."""
        t, q = self.lookup(target_frame, source_frame)
        return transform_point(t, q, point)
