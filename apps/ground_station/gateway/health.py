"""Pure, ROS-independent health aggregation and cached archive integrity checks."""
from __future__ import annotations

import os
import sqlite3
import threading
import time
from typing import Any, Mapping, Optional

HEALTH_REQUIRED_SOURCES = (
    'clock', 'motion', 'odom', 'camera', 'camera_info', 'pointcloud', 'tf',
)
HEALTH_SERVICE_KEYS = (
    'motion_command', 'execute_path', 'plan_route',
    'mission_trigger', 'exploration_command', 'inspect_device',
)


class IntegrityScanCache:
    """Thread-safe TTL cache for ArchiveStore.integrity_scan().

    Avoids re-hashing every archived media file (including multi-MB MP4s) on
    each 1 Hz `/api/health` poll while still surfacing changes on invalidation
    or after `ttl_s` seconds.
    """

    def __init__(self, ttl_s: float = 30.0):
        self.ttl_s = max(0.0, float(ttl_s))
        self._lock = threading.Lock()
        self._archive_id: Optional[int] = None
        self._scanned_at: Optional[float] = None
        self._result: Optional[dict[str, Any]] = None

    def invalidate(self) -> None:
        with self._lock:
            self._scanned_at = None
            self._result = None

    def check(self, archive: Any, now: Optional[float] = None) -> dict[str, Any]:
        ts = time.monotonic() if now is None else float(now)
        archive_id = id(archive)
        with self._lock:
            if (
                self._result is not None
                and self._archive_id == archive_id
                and self._scanned_at is not None
                and (ts - self._scanned_at) < self.ttl_s
            ):
                return dict(self._result)
        try:
            issues = archive.integrity_scan()
            result: dict[str, Any] = {
                'status': 'online' if not issues else 'degraded',
                'issues': issues,
            }
        except (OSError, sqlite3.Error) as exc:
            result = {'status': 'offline', 'reason': str(exc)}
        with self._lock:
            self._archive_id = archive_id
            self._scanned_at = ts
            self._result = dict(result)
        return result


def gateway_health(data: Mapping[str, Any], ros_available: bool = False) -> bool:
    required_online = all(
        (data.get('sources', {}).get(key) or {}).get('online') is True
        for key in HEALTH_REQUIRED_SOURCES
    )
    motion = data.get('motion') or {}
    return bool(ros_available and required_online and motion.get('health_ok') is True)


def required_service_keys() -> tuple[str, ...]:
    configured = [
        item.strip()
        for item in os.getenv('GCS_REQUIRED_SERVICES', '').split(',')
        if item.strip()
    ]
    return tuple(item for item in configured if item in HEALTH_SERVICE_KEYS) or HEALTH_SERVICE_KEYS


def system_state(
    data: Mapping[str, Any],
    services: Mapping[str, bool],
    ros_available: bool = False,
) -> str:
    """Return the operator-facing lifecycle state for the current Gateway."""
    if not ros_available:
        return 'ERROR'
    sources = data.get('sources', {})
    required_online = all(
        (sources.get(key) or {}).get('online') is True
        for key in HEALTH_REQUIRED_SOURCES
    )
    required_services = required_service_keys()
    services_online = all(services.get(key, False) for key in required_services)
    motion_healthy = (data.get('motion') or {}).get('health_ok') is True
    if required_online and services_online and motion_healthy:
        return 'READY'
    observed = any(
        (sources.get(key) or {}).get('online') is True
        for key in HEALTH_REQUIRED_SOURCES
    )
    return 'DEGRADED' if observed else 'INITIALIZING'


def module_health(
    data: Mapping[str, Any],
    services: Mapping[str, bool],
    *,
    archive: Any = None,
    archive_error: Optional[str] = None,
    sse_clients: int = 0,
    integrity_cache: Optional[IntegrityScanCache] = None,
) -> dict[str, Any]:
    """Expose module-level health only from observed sources and services."""
    sources = data.get('sources', {})

    def source(name: str) -> dict[str, Any]:
        item = sources.get(name) or {}
        online = bool(item.get('online'))
        out: dict[str, Any] = {
            'status': 'online' if online else 'offline',
            'source': item.get('topic'),
            'age_s': item.get('age_s'),
        }
        if not online:
            out['reason'] = f'stale:{name}' if item.get('topic') else f'missing:{name}'
        return out

    def combined(names: tuple[str, ...], service: Optional[str] = None) -> dict[str, Any]:
        items = [source(name) for name in names]
        reasons = [item['reason'] for item in items if item['status'] != 'online' and 'reason' in item]
        online = all(item['status'] == 'online' for item in items)
        if service is not None and not services.get(service, False):
            online = False
            reasons.append(f'service_missing:{service}')
        out: dict[str, Any] = {
            'status': 'online' if online else 'offline',
            'sources': items,
            'service': service,
        }
        if not online and reasons:
            out['reason'] = ';'.join(reasons)
        return out

    def combined_any(names: tuple[str, ...], service: Optional[str] = None) -> dict[str, Any]:
        items = [source(name) for name in names]
        any_online = any(item['status'] == 'online' for item in items)
        reasons = [] if any_online else [item['reason'] for item in items if 'reason' in item]
        online = any_online
        if service is not None and not services.get(service, False):
            online = False
            reasons.append(f'service_missing:{service}')
        out: dict[str, Any] = {
            'status': 'online' if online else 'offline',
            'sources': items,
            'service': service,
        }
        if not online and reasons:
            out['reason'] = ';'.join(reasons)
        return out

    if archive is not None:
        if integrity_cache is not None:
            archive_status = integrity_cache.check(archive)
        else:
            try:
                issues = archive.integrity_scan()
                archive_status = {
                    'status': 'online' if not issues else 'degraded',
                    'issues': issues,
                }
            except (OSError, sqlite3.Error) as exc:
                archive_status = {'status': 'offline', 'reason': str(exc)}
    else:
        archive_status = {
            'status': 'offline',
            'reason': archive_error or 'archive unavailable',
        }

    return {
        'gazebo': source('clock'),
        'mid360': source('pointcloud'),
        'fast_lio': combined(('odom', 'tf')),
        'navigation': combined(('map_slice',), 'plan_route'),
        'mission': combined_any(('mission', 'mission_state'), 'mission_trigger'),
        'perception': combined(('camera', 'camera_info'), 'inspect_device'),
        'imu': source('imu') if sources.get('imu') else {
            'status': 'unavailable',
            'reason': 'no independent IMU topic observed by gateway',
        },
        'sse': {'status': 'online' if sse_clients else 'idle', 'clients': sse_clients},
        'archive_store': archive_status,
    }
