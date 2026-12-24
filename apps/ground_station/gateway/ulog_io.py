"""Pure-Python PX4 ULog v1 binary writer and reader for SkySentinel Flight Log.

Implements the official PX4 ULog v1 binary wire format (header, FLAG_BITS, INFO,
FORMAT, ADD_LOGGED_MSG, DATA, LOG, DROPOUT) with zero external dependencies so
Gateway recording and analysis work identically inside and outside ROS 2 / Docker
while remaining 100% readable by pyulog, PlotJuggler, and PX4 Flight Review.
"""
from __future__ import annotations

from array import array
import json
import math
import os
from pathlib import Path
import re
import struct
from typing import Any, Iterable

ULOG_MAGIC = bytes.fromhex('554c6f67011235')
ULOG_VERSION = 1

# PX4 standard message names inspected when opening external PX4 .ulg logs.
PX4_TOPICS = (
    'vehicle_attitude', 'vehicle_angular_velocity', 'vehicle_local_position',
    'vehicle_global_position', 'vehicle_attitude_setpoint', 'vehicle_rates_setpoint',
    'trajectory_setpoint', 'vehicle_local_position_setpoint', 'actuator_motors',
    'actuator_outputs', 'sensor_combined', 'vehicle_imu', 'vehicle_air_data',
    'vehicle_magnetometer', 'vehicle_gps_position', 'distance_sensor',
    'vehicle_visual_odometry', 'estimator_status', 'estimator_status_flags',
    'vehicle_status', 'actuator_armed', 'battery_status', 'cpuload', 'event',
    'vehicle_odometry', 'vehicle_local_position_groundtruth',
)

TYPE_SPECS: dict[str, tuple[str, str]] = {
    'uint8_t': ('B', 'Q'),
    'int8_t': ('b', 'q'),
    'uint16_t': ('H', 'Q'),
    'int16_t': ('h', 'q'),
    'uint32_t': ('I', 'Q'),
    'int32_t': ('i', 'q'),
    'uint64_t': ('Q', 'Q'),
    'int64_t': ('q', 'q'),
    'float': ('f', 'd'),
    'double': ('d', 'd'),
    'bool': ('B', 'Q'),
    'char': ('c', 'B'),
}

# Enum encodings for categorical SkySentinel fields stored inside ULog DATA records.
MOTION_STATE_CODES = {
    'UNKNOWN': 0, 'INIT': 1, 'IDLE': 2, 'ARMING': 3, 'READY_HOVER': 4,
    'TAKING_OFF': 5, 'EXECUTING': 6, 'PAUSED': 7, 'HOVERING': 8,
    'HOLD': 8, 'LANDING': 9, 'LANDED': 10, 'ABORTING': 11, 'FAILSAFE': 12,
    'ERROR': 13, 'DISARMED': 14,
}
GOAL_STATUS_CODES = {
    'UNKNOWN': 0, 'IDLE': 1, 'PENDING': 2, 'ACTIVE': 3, 'EXECUTING': 3,
    'PAUSED': 4, 'SUCCEEDED': 5, 'REACHED': 5, 'CANCELED': 6, 'CANCELLED': 6,
    'FAILED': 7, 'ABORTED': 7, 'REJECTED': 8,
}
ABORT_PHASE_CODES = {
    'NONE': 0, 'HOLD': 1, 'BRAKE': 2, 'LAND': 3, 'RTL': 4, 'COMPLETE': 5, 'FAILED': 6,
}
BACKEND_MODE_CODES = {
    'UNKNOWN': 0, 'KINEMATIC': 1, 'PX4_SITL': 2, 'OBSERVE_ONLY': 3, 'HARDWARE': 4,
}
HANDOVER_STATE_CODES = {
    'UNKNOWN': 0, 'WAITING_FOR_EXPLORATION': 1, 'PROBING': 2, 'READY': 3,
    'FAILED': 4, 'IDLE': 5, 'CANCELLED': 6,
}
MISSION_STATE_CODES = {
    'UNKNOWN': 0, 'IDLE': 1, 'REQUESTED': 2, 'RUNNING': 3, 'PAUSED': 4,
    'COMPLETED': 5, 'SUCCEEDED': 5, 'CANCELLED': 6, 'CANCELED': 6, 'FAILED': 7,
    'INTERRUPTED': 8, 'ABORTED': 9,
}
DETECTION_STATUS_CODES = {
    'UNKNOWN': 0, 'DETECTED': 1, 'NOT_DETECTED': 2, 'FAILED': 3, 'SKIPPED': 4,
}
DIAGNOSTIC_STATUS_CODES = {
    'UNKNOWN': 0, 'NORMAL': 1, 'ABNORMAL': 2, 'WARNING': 3, 'ERROR': 4, 'FAILED': 5,
}
ANOMALY_TYPE_CODES = {
    'UNKNOWN': 0, 'NONE': 1, 'LEAK': 2, 'DAMAGE': 3, 'OBSTRUCTION': 4, 'OTHER': 5,
}
TERMINATION_REASON_CODES = {
    'NONE': 0, 'COVERAGE_REACHED': 1, 'FRONTIER_EXHAUSTED': 2, 'USER_CANCEL': 3,
    'TIMEOUT': 4, 'ERROR': 5, 'STOPPED': 6,
}

# All SkySentinel authoritative custom ULog topic definitions (double precision, native frames)
# plus semantically-honest PX4-compatible topics (ENU->NED / FLU->FRD, NaN for unavailable data).
# NOTE: All 'F' (FORMAT) definitions are emitted in the ULog Definitions Section before any 'A'/'D'/'L'.
TOPIC_FORMATS: dict[str, list[tuple[str, str]]] = {
    # --- SkySentinel authoritative custom topics (full double precision, native ROS frames) ---
    'ss_motion': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('double', 'x'), ('double', 'y'), ('double', 'z'),
        ('double', 'qx'), ('double', 'qy'), ('double', 'qz'), ('double', 'qw'),
        ('double', 'roll'), ('double', 'pitch'), ('double', 'yaw'),
        ('double', 'vx'), ('double', 'vy'), ('double', 'vz'),
        ('double', 'horizontal_speed'),
        ('double', 'distance_to_goal_m'),
        ('double', 'yaw_error_rad'),
        ('int32_t', 'active_path_revision'),
        ('int32_t', 'active_waypoint_index'),
        ('int32_t', 'total_waypoints'),
        ('uint8_t', 'armed'), ('uint8_t', 'offboard_active'), ('uint8_t', 'landed'),
        ('uint8_t', 'failsafe'), ('uint8_t', 'ekf_ev_active'), ('uint8_t', 'health_ok'),
        ('uint8_t', 'motion_state_code'), ('uint8_t', 'goal_status_code'),
        ('uint8_t', 'abort_phase_code'), ('uint8_t', 'backend_mode_code'),
    ],
    'ss_odom': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('double', 'x'), ('double', 'y'), ('double', 'z'),
        ('double', 'qx'), ('double', 'qy'), ('double', 'qz'), ('double', 'qw'),
        ('double', 'vx'), ('double', 'vy'), ('double', 'vz'),
        ('double', 'speed'),
    ],
    'ss_imu': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('double', 'ax'), ('double', 'ay'), ('double', 'az'),
        ('double', 'gx'), ('double', 'gy'), ('double', 'gz'),
        ('double', 'qx'), ('double', 'qy'), ('double', 'qz'), ('double', 'qw'),
    ],
    'ss_gt_pose': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('double', 'x'), ('double', 'y'), ('double', 'z'),
        ('double', 'qx'), ('double', 'qy'), ('double', 'qz'), ('double', 'qw'),
    ],
    'ss_lio_world': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('double', 'x'), ('double', 'y'), ('double', 'z'),
        ('double', 'qx'), ('double', 'qy'), ('double', 'qz'), ('double', 'qw'),
    ],
    'ss_exploration': [
        ('uint64_t', 'timestamp'),
        ('double', 'sim_time_s'),
        ('double', 'timestamp_wall_elapsed_s'),
        ('double', 'coverage'),
        ('double', 'last_pos_cmd_speed_mps'),
        ('int32_t', 'active_frontier_clusters'),
        ('int32_t', 'active_frontier_cells'),
        ('int32_t', 'count_odom'),
        ('int32_t', 'count_cloud_registered'),
        ('int32_t', 'count_sdf_map_local'),
        ('int32_t', 'count_bspline'),
        ('int32_t', 'count_pos_cmd'),
        ('int32_t', 'last_pos_cmd_flag'),
        ('uint8_t', 'enable_real_control'),
        ('uint8_t', 'triggered'),
        ('uint8_t', 'terminated'),
        ('uint8_t', 'handover_pending'),
        ('uint8_t', 'termination_reason_code'),
    ],
    'ss_map_handover': [
        ('uint64_t', 'timestamp'),
        ('double', 'coverage'),
        ('double', 'clearance_m'),
        ('double', 'probe_clearance_m'),
        ('double', 'best_probe_clearance_m'),
        ('double', 'hover_x'), ('double', 'hover_y'), ('double', 'hover_z'),
        ('double', 'probe_x'), ('double', 'probe_y'), ('double', 'probe_z'),
        ('uint8_t', 'state_code'),
        ('uint8_t', 'handover_pending'),
    ],
    'ss_mission': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('int32_t', 'total_devices'),
        ('int32_t', 'completed_devices'),
        ('int32_t', 'abnormal_devices'),
        ('int32_t', 'failed_devices'),
        ('int32_t', 'skipped_devices'),
        ('int32_t', 'remaining'),
        ('uint8_t', 'state_code'),
        ('uint8_t', 'active'),
        ('uint8_t', 'navigation_only'),
        ('uint8_t', 'returned_home'),
    ],
    'ss_perception': [
        ('uint64_t', 'timestamp'),
        ('double', 'ros_time_s'),
        ('double', 'image_timestamp_sec'),
        ('double', 'confidence'),
        ('uint8_t', 'detection_status_code'),
        ('uint8_t', 'device_state_code'),
        ('uint8_t', 'diagnostic_status_code'),
        ('uint8_t', 'anomaly_type_code'),
    ],
    'ss_plan': [
        ('uint64_t', 'timestamp'),
        ('double', 'length_m'),
        ('double', 'min_clearance_m'),
        ('double', 'start_x'), ('double', 'start_y'), ('double', 'start_z'),
        ('int32_t', 'path_revision'),
        ('int32_t', 'waypoint_count'),
        ('uint8_t', 'feasible'),
    ],
    'ss_plan_waypoint': [
        ('uint64_t', 'timestamp'),
        ('int32_t', 'path_revision'),
        ('int32_t', 'waypoint_index'),
        ('double', 'x'), ('double', 'y'), ('double', 'z'), ('double', 'yaw'),
    ],
    # --- PX4-compatible standard topics (explicitly tagged via ss_synthetic_px4_topics=1) ---
    'vehicle_attitude': [
        ('uint64_t', 'timestamp'),
        ('uint64_t', 'timestamp_sample'),
        ('float[4]', 'q'),
        ('float[4]', 'delta_q_reset'),
        ('uint8_t', 'quat_reset_counter'),
        ('uint8_t[7]', '_padding0'),
    ],
    'vehicle_local_position': [
        ('uint64_t', 'timestamp'),
        ('uint64_t', 'timestamp_sample'),
        ('uint64_t', 'ref_timestamp'),
        ('double', 'ref_lat'),
        ('double', 'ref_lon'),
        ('float', 'x'), ('float', 'y'), ('float', 'z'),
        ('float', 'vx'), ('float', 'vy'), ('float', 'vz'),
        ('float', 'heading'),
        ('bool', 'xy_valid'), ('bool', 'z_valid'),
        ('bool', 'v_xy_valid'), ('bool', 'v_z_valid'),
    ],
    'sensor_combined': [
        ('uint64_t', 'timestamp'),
        ('float[3]', 'gyro_rad'),
        ('uint32_t', 'gyro_integral_dt'),
        ('int32_t', 'accelerometer_timestamp_relative'),
        ('float[3]', 'accelerometer_m_s2'),
        ('uint32_t', 'accelerometer_integral_dt'),
        ('uint8_t', 'accelerometer_clipping'),
        ('uint8_t', 'gyro_clipping'),
    ],
    'vehicle_odometry': [
        ('uint64_t', 'timestamp'),
        ('uint64_t', 'timestamp_sample'),
        ('uint8_t', 'pose_frame'),
        ('float[3]', 'position'),
        ('float[4]', 'q'),
        ('uint8_t', 'velocity_frame'),
        ('float[3]', 'velocity'),
    ],
    'trajectory_setpoint': [
        ('uint64_t', 'timestamp'),
        ('float[3]', 'position'),
        ('float[3]', 'velocity'),
        ('float[3]', 'acceleration'),
        ('float[3]', 'jerk'),
        ('float', 'yaw'),
        ('float', 'yawspeed'),
    ],
    'vehicle_status': [
        ('uint64_t', 'timestamp'),
        ('uint8_t', 'arming_state'),
        ('uint8_t', 'nav_state'),
        ('bool', 'failsafe'),
    ],
}

# Frame annotations per SkySentinel ULog topic.
TOPIC_FRAMES: dict[str, str] = {
    'ss_motion': 'world',
    'ss_odom': 'camera_init',
    'ss_imu': 'ros_imu_link',
    'ss_gt_pose': 'world',
    'ss_lio_world': 'world',
    'ss_exploration': 'world',
    'ss_map_handover': 'world',
    'ss_mission': 'world',
    'ss_perception': 'camera_link',
    'ss_plan': 'world',
    'ss_plan_waypoint': 'world',
    'vehicle_attitude': 'PX4 body FRD to local NED',
    'vehicle_local_position': 'PX4 local NED',
    'sensor_combined': 'PX4 body FRD',
    'vehicle_odometry': 'PX4 local NED',
    'trajectory_setpoint': 'PX4 local NED',
    'vehicle_status': 'PX4',
}


def _parse_type(typename: str) -> tuple[str, int]:
    match = re.fullmatch(r'([a-z0-9_]+)(?:\[(\d+)\])?', typename)
    if not match or match.group(1) not in TYPE_SPECS:
        raise ValueError(f'unsupported ULog type: {typename}')
    return match.group(1), int(match.group(2) or 1)


def _compile_format(fields: list[tuple[str, str]]) -> tuple[str, struct.Struct, list[str]]:
    fmt_parts = ['<']
    def_parts = []
    expanded: list[str] = []
    for typename, name in fields:
        base, count = _parse_type(typename)
        sc, _ = TYPE_SPECS[base]
        fmt_parts.append(sc * count)
        def_parts.append(f'{typename} {name}')
        if count == 1:
            expanded.append(name)
        else:
            expanded.extend(f'{name}[{i}]' for i in range(count))
    return ';'.join(def_parts) + ';', struct.Struct(''.join(fmt_parts)), expanded


def _f(value: Any, default: float = math.nan) -> float:
    try:
        v = float(value)
        return v if math.isfinite(v) else default
    except (TypeError, ValueError):
        return default


def _i(value: Any, default: int = -1) -> int:
    try:
        if isinstance(value, bool):
            return int(value)
        v = float(value)
        return int(v) if math.isfinite(v) else default
    except (TypeError, ValueError):
        return default


def _u8(value: Any, mapping: dict[str, int] | None = None, default: int = 0) -> int:
    if mapping is not None:
        return int(mapping.get(str(value or '').upper(), default)) & 0xFF
    try:
        return max(0, min(255, int(bool(value) if isinstance(value, bool) else value)))
    except (TypeError, ValueError):
        return default & 0xFF


def _quat_mul(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw*bw - ax*bx - ay*by - az*bz,
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
    )


def enu_to_ned_vec(x: Any, y: Any, z: Any) -> tuple[float, float, float]:
    return (_f(y), _f(x), -_f(z) if math.isfinite(_f(z)) else math.nan)


def flu_to_frd_vec(x: Any, y: Any, z: Any) -> tuple[float, float, float]:
    fy, fz = _f(y), _f(z)
    return (_f(x), -fy if math.isfinite(fy) else math.nan, -fz if math.isfinite(fz) else math.nan)


def quat_xyzw_to_wxyz_ned_frd(qx: Any, qy: Any, qz: Any, qw: Any) -> tuple[float, float, float, float]:
    """Convert ROS ENU-FLU quaternion (x,y,z,w) to PX4 NED-FRD quaternion (w,x,y,z)."""
    x, y, z, w = _f(qx), _f(qy), _f(qz), _f(qw)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-9:
        return (math.nan, math.nan, math.nan, math.nan)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    # R_ned_enu: swap X/Y, flip Z -> q_ned_enu = (0, sqrt(2)/2, sqrt(2)/2, 0) in (w,x,y,z)
    s = math.sqrt(0.5)
    q_ned_enu = (0.0, s, s, 0.0)
    # R_flu_frd: 180 deg around X -> q_flu_frd = (0, 1, 0, 0)
    q_flu_frd = (0.0, 1.0, 0.0, 0.0)
    res = _quat_mul(_quat_mul(q_ned_enu, (w, x, y, z)), q_flu_frd)
    if res[0] < 0:
        res = (-res[0], -res[1], -res[2], -res[3])
    return res


def euler_from_quat_xyzw(q: tuple[float, float, float, float]) -> dict[str, float]:
    x, y, z, w = q
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-9:
        return {}
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return {
        'roll': math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
        'pitch': math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))),
        'yaw': math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)),
    }


def _pack_msg(msg_type: bytes, payload: bytes) -> bytes:
    if len(payload) > 65535:
        raise ValueError(f'ULog message {msg_type!r} exceeds 65535 bytes')
    return struct.pack('<Hc', len(payload), msg_type) + payload


class ULogWriter:
    """Streaming PX4 ULog v1 writer.

    Writes the header, FLAG_BITS, INFO metadata, and all TOPIC_FORMATS in the
    Definitions Section immediately upon open and fsyncs them so even an abrupt
    process kill leaves a valid, parseable ULog file up to the last complete
    DATA/LOG message.
    """

    def __init__(
        self,
        path: str | Path,
        *,
        start_timestamp_us: int = 0,
        info: dict[str, Any] | None = None,
        formats: dict[str, list[tuple[str, str]]] | None = None,
        flush_every: int = 64,
    ):
        self.path = Path(path)
        self.start_timestamp_us = max(0, int(start_timestamp_us))
        self.formats = formats or TOPIC_FORMATS
        self._compiled: dict[str, struct.Struct] = {}
        self._msg_ids: dict[tuple[str, int], int] = {}
        self._next_msg_id = 1
        self._flush_every = max(1, int(flush_every))
        self._since_flush = 0
        self._closed = False
        self._stream = self.path.open('xb')
        try:
            self._write_definitions(info or {})
        except Exception:
            self._stream.close()
            raise

    def _write_definitions(self, info: dict[str, Any]) -> None:
        # 16-byte ULog v1 header
        self._stream.write(ULOG_MAGIC + struct.pack('<BQ', ULOG_VERSION, self.start_timestamp_us))
        # FLAG_BITS ('B'): compat[8], incompat[8], appended_offsets[3]
        self._stream.write(_pack_msg(b'B', struct.pack('<8s8s3Q', b'\x00'*8, b'\x00'*8, 0, 0, 0)))
        # INFO ('I') metadata entries
        base_info: dict[str, Any] = {
            'sys_name': 'SkySentinel',
            'ver_data_format': 1,
        }
        base_info.update(info)
        for key, value in base_info.items():
            if value is None:
                continue
            self._write_info(str(key), value)
        # FORMAT ('F') definitions (must appear before any 'A'/'D'/'L'/'O')
        for name, fields in self.formats.items():
            def_str, compiled, _ = _compile_format(fields)
            self._compiled[name] = compiled
            self._stream.write(_pack_msg(b'F', f'{name}:{def_str}'.encode('ascii')))
        self._stream.flush()
        os.fsync(self._stream.fileno())

    def _write_info(self, key: str, value: Any) -> None:
        self.write_info(key, value)

    def write_info(self, key: str, value: Any) -> None:
        if self._closed or value is None:
            return
        if isinstance(value, bool):
            key_bytes = f'uint8_t {key}'.encode('ascii')
            val_bytes = struct.pack('<B', int(value))
        elif isinstance(value, int):
            if 0 <= value <= 0xFFFFFFFF:
                key_bytes = f'uint32_t {key}'.encode('ascii')
                val_bytes = struct.pack('<I', value)
            else:
                key_bytes = f'int64_t {key}'.encode('ascii')
                val_bytes = struct.pack('<q', value)
        elif isinstance(value, float):
            key_bytes = f'float {key}'.encode('ascii')
            val_bytes = struct.pack('<f', value)
        else:
            raw = str(value).encode('utf-8')[:1024]
            if not raw:
                return
            key_bytes = f'char[{len(raw)}] {key}'.encode('ascii')
            val_bytes = raw
        if len(key_bytes) > 255:
            return
        self._stream.write(_pack_msg(b'I', struct.pack('<B', len(key_bytes)) + key_bytes + val_bytes))

    def _ensure_subscription(self, name: str, multi_id: int = 0) -> int:
        key = (name, multi_id)
        if key not in self._msg_ids:
            msg_id = self._next_msg_id
            self._next_msg_id += 1
            self._msg_ids[key] = msg_id
            payload = struct.pack('<BH', multi_id & 0xFF, msg_id) + name.encode('ascii')
            self._stream.write(_pack_msg(b'A', payload))
        return self._msg_ids[key]

    def write_data(self, name: str, values: Iterable[Any], multi_id: int = 0) -> None:
        if self._closed:
            return
        compiled = self._compiled.get(name)
        if compiled is None:
            raise KeyError(f'unknown ULog topic: {name}')
        msg_id = self._ensure_subscription(name, multi_id)
        payload = struct.pack('<H', msg_id) + compiled.pack(*values)
        self._stream.write(_pack_msg(b'D', payload))
        self._maybe_flush()

    def write_log(self, timestamp_us: int, text: str, level: int = ord('6')) -> None:
        if self._closed:
            return
        encoded = text.encode('utf-8')
        if len(encoded) > 65000:
            encoded = encoded[:65000]
        payload = struct.pack('<BQ', level & 0xFF, max(0, int(timestamp_us))) + encoded
        self._stream.write(_pack_msg(b'L', payload))
        self._maybe_flush()

    def write_dropout(self, duration_ms: int) -> None:
        if self._closed:
            return
        payload = struct.pack('<H', max(0, min(65535, int(duration_ms))))
        self._stream.write(_pack_msg(b'O', payload))
        self._maybe_flush()

    def _maybe_flush(self) -> None:
        self._since_flush += 1
        if self._since_flush >= self._flush_every:
            self._stream.flush()
            self._since_flush = 0

    def tell(self) -> int:
        return self._stream.tell()

    def flush(self) -> None:
        if not self._closed:
            self._stream.flush()
            self._since_flush = 0

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._stream.flush()
            os.fsync(self._stream.fileno())
        finally:
            self._stream.close()


def write_telemetry_record(
    writer: ULogWriter,
    source: str,
    ts_us: int,
    payload: dict[str, Any],
    *,
    ros_time_s: float | None = None,
    mission_id: str | None = None,
    emit_px4_compat: bool = True,
    emit_event_log: bool = True,
) -> None:
    """Encode one SkySentinel telemetry sample into authoritative ss_* ULog topics
    and (optionally) semantically-consistent PX4 standard topics + LOG events.
    """
    rt = _f(ros_time_s) if ros_time_s is not None else math.nan

    if source == 'motion':
        pose = payload.get('world_pose') or {}
        ori = payload.get('orientation') or {}
        att = payload.get('attitude') or {}
        vel = payload.get('velocity') or {}
        qx, qy, qz, qw = _f(ori.get('x')), _f(ori.get('y')), _f(ori.get('z')), _f(ori.get('w'))
        derived = euler_from_quat_xyzw((qx, qy, qz, qw)) if all(math.isfinite(v) for v in (qx, qy, qz, qw)) else {}
        roll = _f(att.get('roll'), derived.get('roll', math.nan))
        pitch = _f(att.get('pitch'), derived.get('pitch', math.nan))
        yaw = _f(att.get('yaw'), derived.get('yaw', math.nan))
        x, y, z = _f(pose.get('x')), _f(pose.get('y')), _f(pose.get('z'))
        vx, vy, vz = _f(vel.get('x')), _f(vel.get('y')), _f(vel.get('z'))
        hspeed = _f(payload.get('horizontal_speed'))
        armed = _u8(payload.get('armed'))
        offboard = _u8(payload.get('offboard_active'))
        landed = _u8(payload.get('landed'))
        failsafe = _u8(payload.get('failsafe'))
        ekf_ev = _u8(payload.get('ekf_ev_active'))
        health_ok = _u8(payload.get('health_ok'))
        writer.write_data('ss_motion', (
            ts_us, rt, x, y, z, qx, qy, qz, qw, roll, pitch, yaw, vx, vy, vz,
            hspeed, _f(payload.get('distance_to_goal_m')), _f(payload.get('yaw_error_rad')),
            _i(payload.get('active_path_revision'), -1),
            _i(payload.get('active_waypoint_index'), -1),
            _i(payload.get('total_waypoints'), 0),
            armed, offboard, landed, failsafe, ekf_ev, health_ok,
            _u8(payload.get('motion_state'), MOTION_STATE_CODES),
            _u8(payload.get('goal_status'), GOAL_STATUS_CODES),
            _u8(payload.get('abort_phase'), ABORT_PHASE_CODES),
            _u8(payload.get('backend_mode'), BACKEND_MODE_CODES),
        ))
        if emit_px4_compat:
            if all(math.isfinite(v) for v in (qx, qy, qz, qw)):
                q_ned = quat_xyzw_to_wxyz_ned_frd(qx, qy, qz, qw)
                writer.write_data('vehicle_attitude', (
                    ts_us, ts_us, *q_ned, math.nan, math.nan, math.nan, math.nan,
                    0, 0, 0, 0, 0, 0, 0, 0,
                ))
            if any(math.isfinite(v) for v in (x, y, z)):
                nx, ny, nz = enu_to_ned_vec(x, y, z)
                vnx, vny, vnz = enu_to_ned_vec(vx, vy, vz)
                heading_ned = (math.pi / 2.0 - yaw) if math.isfinite(yaw) else math.nan
                xy_v = int(math.isfinite(nx) and math.isfinite(ny))
                z_v = int(math.isfinite(nz))
                vxy_v = int(math.isfinite(vnx) and math.isfinite(vny))
                vz_v = int(math.isfinite(vnz))
                writer.write_data('vehicle_local_position', (
                    ts_us, ts_us, 0, math.nan, math.nan,
                    nx, ny, nz, vnx, vny, vnz, heading_ned,
                    xy_v, z_v, vxy_v, vz_v,
                ))
            writer.write_data('vehicle_status', (
                ts_us, 2 if armed else 1, 14 if offboard else 0, failsafe,
            ))

    elif source == 'odom':
        pos = payload.get('position') or {}
        ori = payload.get('orientation') or {}
        vel = payload.get('velocity') or {}
        x, y, z = _f(pos.get('x')), _f(pos.get('y')), _f(pos.get('z'))
        qx, qy, qz, qw = _f(ori.get('x')), _f(ori.get('y')), _f(ori.get('z')), _f(ori.get('w'))
        vx, vy, vz = _f(vel.get('x')), _f(vel.get('y')), _f(vel.get('z'))
        writer.write_data('ss_odom', (
            ts_us, rt, x, y, z, qx, qy, qz, qw, vx, vy, vz, _f(payload.get('speed')),
        ))
        if emit_px4_compat and any(math.isfinite(v) for v in (x, y, z)):
            nx, ny, nz = enu_to_ned_vec(x, y, z)
            q_ned = quat_xyzw_to_wxyz_ned_frd(qx, qy, qz, qw)
            vnx, vny, vnz = flu_to_frd_vec(vx, vy, vz)
            writer.write_data('vehicle_odometry', (
                ts_us, ts_us, 1, nx, ny, nz, *q_ned, 2, vnx, vny, vnz,
            ))

    elif source == 'imu':
        acc = payload.get('linear_acceleration') or {}
        gyr = payload.get('angular_velocity') or {}
        ori = payload.get('orientation') or {}
        ax, ay, az = _f(acc.get('x')), _f(acc.get('y')), _f(acc.get('z'))
        gx, gy, gz = _f(gyr.get('x')), _f(gyr.get('y')), _f(gyr.get('z'))
        qx, qy, qz, qw = _f(ori.get('x')), _f(ori.get('y')), _f(ori.get('z')), _f(ori.get('w'))
        writer.write_data('ss_imu', (ts_us, rt, ax, ay, az, gx, gy, gz, qx, qy, qz, qw))
        if emit_px4_compat:
            g_frd = flu_to_frd_vec(gx, gy, gz)
            a_frd = flu_to_frd_vec(ax, ay, az)
            writer.write_data('sensor_combined', (
                ts_us, *g_frd, 0, 0, *a_frd, 0, 0, 0,
            ))

    elif source == 'gt_pose':
        pos = payload.get('position') or payload.get('xyz_world_enu') or {}
        ori = payload.get('orientation') or {}
        if isinstance(pos, (list, tuple)) and len(pos) >= 3:
            x, y, z = _f(pos[0]), _f(pos[1]), _f(pos[2])
        else:
            x, y, z = _f(pos.get('x')), _f(pos.get('y')), _f(pos.get('z'))
        qx, qy, qz, qw = _f(ori.get('x')), _f(ori.get('y')), _f(ori.get('z')), _f(ori.get('w'))
        writer.write_data('ss_gt_pose', (ts_us, rt, x, y, z, qx, qy, qz, qw))

    elif source == 'lio_world':
        pos = payload.get('position') or payload.get('xyz_world_enu') or {}
        ori = payload.get('orientation') or {}
        if isinstance(pos, (list, tuple)) and len(pos) >= 3:
            x, y, z = _f(pos[0]), _f(pos[1]), _f(pos[2])
        else:
            x, y, z = _f(pos.get('x')), _f(pos.get('y')), _f(pos.get('z'))
        qx, qy, qz, qw = _f(ori.get('x')), _f(ori.get('y')), _f(ori.get('z')), _f(ori.get('w'))
        writer.write_data('ss_lio_world', (ts_us, rt, x, y, z, qx, qy, qz, qw))

    elif source == 'exploration':
        counts = payload.get('counts') or {}
        writer.write_data('ss_exploration', (
            ts_us,
            _f(payload.get('sim_time_s')),
            _f(payload.get('timestamp_wall_elapsed_s')),
            _f(payload.get('coverage')),
            _f(payload.get('last_pos_cmd_speed_mps')),
            _i(payload.get('active_frontier_clusters'), 0),
            _i(payload.get('active_frontier_cells'), 0),
            _i(counts.get('odom'), 0),
            _i(counts.get('cloud_registered'), 0),
            _i(counts.get('sdf_map_local'), 0),
            _i(counts.get('bspline'), 0),
            _i(counts.get('pos_cmd'), 0),
            _i(payload.get('last_pos_cmd_flag'), 0),
            _u8(payload.get('enable_real_control')),
            _u8(payload.get('triggered')),
            _u8(payload.get('terminated')),
            _u8(payload.get('handover_pending')),
            _u8(payload.get('termination_reason'), TERMINATION_REASON_CODES),
        ))
        if emit_event_log:
            _write_event_log(writer, ts_us, source, payload, mission_id)

    elif source == 'map_handover':
        hover = payload.get('hover_world') or {}
        probe = payload.get('probe_world') or {}
        def _xyz(obj: Any) -> tuple[float, float, float]:
            if isinstance(obj, (list, tuple)) and len(obj) >= 3:
                return _f(obj[0]), _f(obj[1]), _f(obj[2])
            if isinstance(obj, dict):
                return _f(obj.get('x')), _f(obj.get('y')), _f(obj.get('z'))
            return (math.nan, math.nan, math.nan)
        writer.write_data('ss_map_handover', (
            ts_us,
            _f(payload.get('coverage')),
            _f(payload.get('clearance_m')),
            _f(payload.get('probe_clearance_m')),
            _f(payload.get('best_probe_clearance_m')),
            *_xyz(hover),
            *_xyz(probe),
            _u8(payload.get('state'), HANDOVER_STATE_CODES),
            _u8(payload.get('handover_pending')),
        ))
        if emit_event_log:
            _write_event_log(writer, ts_us, source, payload, mission_id)

    elif source in ('mission', 'mission_state'):
        state_name = payload.get('mission_state') if source == 'mission' else payload.get('state')
        writer.write_data('ss_mission', (
            ts_us, rt,
            _i(payload.get('total_devices'), 0),
            _i(payload.get('completed_devices'), 0),
            _i(payload.get('abnormal_devices'), 0),
            _i(payload.get('failed_devices'), 0),
            _i(payload.get('skipped_devices'), 0),
            _i(payload.get('remaining'), 0),
            _u8(state_name, MISSION_STATE_CODES),
            _u8(payload.get('active')),
            _u8(payload.get('navigation_only')),
            _u8(payload.get('returned_home')),
        ))
        if emit_event_log:
            _write_event_log(writer, ts_us, source, payload, mission_id)

    elif source == 'perception_result':
        writer.write_data('ss_perception', (
            ts_us, rt,
            _f(payload.get('image_timestamp_sec')),
            _f(payload.get('confidence')),
            _u8(payload.get('detection_status'), DETECTION_STATUS_CODES),
            _u8(payload.get('device_state'), DIAGNOSTIC_STATUS_CODES),
            _u8(payload.get('diagnostic_status'), DIAGNOSTIC_STATUS_CODES),
            _u8(payload.get('anomaly_type'), ANOMALY_TYPE_CODES),
        ))
        if emit_event_log:
            _write_event_log(writer, ts_us, source, payload, mission_id)

    elif source == 'plan':
        start = payload.get('start') or {}
        waypoints = payload.get('waypoints') or []
        rev = _i(payload.get('path_revision'), -1)
        writer.write_data('ss_plan', (
            ts_us,
            _f(payload.get('length_m')),
            _f(payload.get('min_clearance_m')),
            _f(start.get('x')), _f(start.get('y')), _f(start.get('z')),
            rev,
            len(waypoints) if isinstance(waypoints, list) else 0,
            _u8(payload.get('feasible')),
        ))
        if isinstance(waypoints, list):
            for idx, wp in enumerate(waypoints):
                if not isinstance(wp, dict):
                    continue
                wx, wy, wz, wyaw = _f(wp.get('x')), _f(wp.get('y')), _f(wp.get('z')), _f(wp.get('yaw'))
                writer.write_data('ss_plan_waypoint', (ts_us, rev, idx, wx, wy, wz, wyaw))
                if emit_px4_compat and idx == 0 and any(math.isfinite(v) for v in (wx, wy, wz)):
                    nx, ny, nz = enu_to_ned_vec(wx, wy, wz)
                    yaw_ned = (math.pi / 2.0 - wyaw) if math.isfinite(wyaw) else math.nan
                    writer.write_data('trajectory_setpoint', (
                        ts_us, nx, ny, nz,
                        math.nan, math.nan, math.nan,
                        math.nan, math.nan, math.nan,
                        math.nan, math.nan, math.nan,
                        yaw_ned, math.nan,
                    ))
        if emit_event_log:
            _write_event_log(writer, ts_us, source, payload, mission_id)

    else:
        if emit_event_log:
            _write_event_log(writer, ts_us, source, payload, mission_id)


def _write_event_log(
    writer: ULogWriter,
    ts_us: int,
    source: str,
    payload: dict[str, Any],
    mission_id: str | None = None,
) -> None:
    record: dict[str, Any] = {'source': source, 'payload': payload}
    if mission_id:
        record['mission_id'] = mission_id
    compact = json.dumps(record, ensure_ascii=False, separators=(',', ':'))
    writer.write_log(ts_us, compact, level=ord('6'))


class ULogDataset:
    __slots__ = ('name', 'multi_id', 'fields', 'data')

    def __init__(self, name: str, multi_id: int, fields: list[str], data: dict[str, array]):
        self.name = name
        self.multi_id = multi_id
        self.fields = fields
        self.data = data


class ULogReadResult:
    def __init__(self) -> None:
        self.start_timestamp_us: int = 0
        self.last_timestamp_us: int = 0
        self.info: dict[str, Any] = {}
        self.formats: dict[str, str] = {}
        self.datasets: list[ULogDataset] = []
        self.logged_messages: list[tuple[int, int, str]] = []
        self.dropouts: list[tuple[int, int]] = []
        self.truncated: bool = False


def _parse_info_value(raw_key: str, val_bytes: bytes) -> tuple[str, Any]:
    parts = raw_key.split(' ', 1)
    if len(parts) != 2:
        return raw_key, val_bytes.decode('utf-8', 'replace')
    typename, name = parts
    base, count = _parse_type(typename) if re.fullmatch(r'(uint8_t|int8_t|uint16_t|int16_t|uint32_t|int32_t|uint64_t|int64_t|float|double|bool|char)(\[\d+\])?', typename) else ('char', 0)
    if base == 'char':
        return name, val_bytes.rstrip(b'\x00').decode('utf-8', 'replace')
    sc, _ = TYPE_SPECS[base]
    try:
        vals = struct.unpack('<' + sc * count, val_bytes)
        if base == 'bool':
            return name, bool(vals[0]) if count == 1 else [bool(v) for v in vals]
        return name, vals[0] if count == 1 else list(vals)
    except struct.error:
        return name, val_bytes.hex()


def read_ulog(
    path: str | Path,
    *,
    allow_truncated_tail: bool = False,
    topic_filter: set[str] | None = None,
) -> ULogReadResult:
    """Pure-Python PX4 ULog v1 reader with optional truncated-tail recovery."""
    res = ULogReadResult()
    path = Path(path)
    formats_compiled: dict[str, tuple[struct.Struct, list[str], list[str]]] = {}
    active: dict[int, ULogDataset] = {}
    active_struct: dict[int, tuple[struct.Struct, list[int], list[str], list[array]]] = {}

    with path.open('rb') as stream:
        header = stream.read(16)
        if len(header) < 16 or header[:7] != ULOG_MAGIC:
            raise ValueError('invalid ULog header')
        if header[7] != ULOG_VERSION:
            raise ValueError(f'unsupported ULog version: {header[7]}')
        res.start_timestamp_us = struct.unpack('<Q', header[8:16])[0]
        res.last_timestamp_us = res.start_timestamp_us

        while True:
            msg_hdr = stream.read(3)
            if not msg_hdr:
                break
            if len(msg_hdr) < 3:
                if allow_truncated_tail:
                    res.truncated = True
                    break
                raise ValueError('truncated ULog message header')
            msg_size, msg_type = struct.unpack('<HB', msg_hdr)
            body = stream.read(msg_size)
            if len(body) < msg_size:
                if allow_truncated_tail:
                    res.truncated = True
                    break
                raise ValueError('truncated ULog message body')

            if msg_type == ord('F'):
                text = body.decode('ascii', 'replace')
                if ':' in text:
                    name, layout = text.split(':', 1)
                    res.formats[name] = layout
            elif msg_type == ord('I'):
                if len(body) >= 1:
                    key_len = body[0]
                    raw_key = body[1:1 + key_len].decode('ascii', 'replace')
                    val_bytes = body[1 + key_len:]
                    k, v = _parse_info_value(raw_key, val_bytes)
                    res.info[k] = v
            elif msg_type == ord('A'):
                if len(body) < 3:
                    continue
                multi_id, msg_id = struct.unpack_from('<BH', body, 0)
                name = body[3:].rstrip(b'\x00').decode('ascii', 'replace')
                if topic_filter is not None and name not in topic_filter:
                    continue
                if name not in formats_compiled:
                    layout = res.formats.get(name)
                    if not layout:
                        continue
                    try:
                        # PX4 ULog v1 strips trailing _padding* bytes from DATA payloads.
                        raw_items = [it.strip() for it in layout.split(';') if it.strip()]
                        while raw_items and '_padding' in raw_items[-1].split()[1]:
                            raw_items.pop()
                        fmt_parts = ['<']
                        field_names: list[str] = []
                        arr_types: list[str] = []
                        keep_indices: list[int] = []
                        idx = 0
                        for item in raw_items:
                            typename, fname = item.split()
                            base, count = _parse_type(typename)
                            sc, ac = TYPE_SPECS[base]
                            fmt_parts.append(sc * count)
                            for i in range(count):
                                expanded = fname if count == 1 else f'{fname}[{i}]'
                                if '_padding' not in fname and base != 'char':
                                    keep_indices.append(idx)
                                    field_names.append(expanded)
                                    arr_types.append(ac)
                                idx += 1
                        compiled = struct.Struct(''.join(fmt_parts))
                        formats_compiled[name] = (compiled, field_names, arr_types)
                        formats_compiled[f'__idx__{name}'] = (compiled, keep_indices, arr_types)  # type: ignore[assignment]
                    except ValueError:
                        # External ULog message with nested struct type; skip safely.
                        continue
                compiled, field_names, arr_types = formats_compiled[name]
                _, keep_indices, _ = formats_compiled[f'__idx__{name}']
                data = {fn: array(ac) for fn, ac in zip(field_names, arr_types)}
                ds = ULogDataset(name, multi_id, field_names, data)
                res.datasets.append(ds)
                active[msg_id] = ds
                active_struct[msg_id] = (compiled, keep_indices, field_names, [data[fn] for fn in field_names])
            elif msg_type == ord('D'):
                if len(body) < 2:
                    continue
                msg_id = struct.unpack_from('<H', body, 0)[0]
                entry = active_struct.get(msg_id)
                if entry is None:
                    continue
                compiled, keep_indices, field_names, cols = entry
                if len(body) - 2 < compiled.size:
                    if allow_truncated_tail:
                        res.truncated = True
                        break
                    raise ValueError('truncated ULog DATA payload')
                vals = compiled.unpack_from(body, 2)
                for col, idx in zip(cols, keep_indices):
                    col.append(vals[idx])
                if field_names and field_names[0] == 'timestamp':
                    ts = int(vals[keep_indices[0]])
                    if ts > res.last_timestamp_us:
                        res.last_timestamp_us = ts
            elif msg_type == ord('L'):
                if len(body) >= 9:
                    level, ts_us = struct.unpack_from('<BQ', body, 0)
                    text = body[9:].decode('utf-8', 'replace')
                    res.logged_messages.append((level, ts_us, text))
                    if ts_us > res.last_timestamp_us:
                        res.last_timestamp_us = ts_us
            elif msg_type == ord('O'):
                if len(body) >= 2:
                    dur_ms = struct.unpack_from('<H', body, 0)[0]
                    res.dropouts.append((res.last_timestamp_us, dur_ms))

    return res
