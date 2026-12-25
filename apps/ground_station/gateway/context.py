"""Explicit Gateway state container and unified error envelope (P2).

Replaces ad-hoc module globals progressively while keeping REST/SSE contracts
and existing unit-test hooks backward-compatible.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import threading
import time
from typing import Any, Optional


def default_state(mode: str, session_id: str = '') -> dict[str, Any]:
    """Create a fresh, schema-compatible GCS state snapshot dictionary."""
    return {
        'schema_version': 'gcs.state.v1',
        'gateway': {
            'mode': mode,
            'source': 'sky_sentinel_gcs_gateway',
            'started_at': time.time(),
            'session_id': session_id,
        },
        'motion': None,
        'odom': None,
        'trajectory': [],
        'world_trajectory': [],
        'pointcloud': None,
        'map_slice': None,
        'map_layers_meta': None,
        'camera': {'available': False},
        'mission': None,
        'mission_state': None,
        'mission_request': None,
        'exploration': None,
        'map_handover': None,
        'perception_result': None,
        'clock': None,
        'imu': None,
        'mission_targets': [],
        'recording': False,
        'health': {},
        'sources': {},
    }


def error_envelope(
    code: str,
    message: str,
    *,
    accepted: Optional[bool] = None,
    detail: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    """Build a uniform error payload while preserving legacy keys (`error`, `accepted`)."""
    body: dict[str, Any] = {
        'error': message,
        'error_code': code,
    }
    if accepted is not None:
        body['accepted'] = bool(accepted)
    if detail:
        body['detail'] = detail
    return body


@dataclass
class GatewayContext:
    """Thread-safe container holding shared runtime services and state for Gateway."""

    mode: str = 'SITL_CONTROL'
    role: str = 'legacy'
    session_id: str = ''
    lock: threading.RLock = field(default_factory=threading.RLock)
    sse_cond: threading.Condition = field(default_factory=threading.Condition)
    state: dict[str, Any] = field(default_factory=dict)
    camera_frame: Optional[bytes] = None
    map_layers_cache: Optional[dict[str, Any]] = None
    bridge: Any = None
    archive: Any = None
    archive_error: Optional[str] = None
    runtime_manager: Any = None
    sse_clients: int = 0

    def __post_init__(self) -> None:
        if not self.state:
            self.state = default_state(self.mode, self.session_id)

    def notify_sse(self) -> None:
        with self.sse_cond:
            self.sse_cond.notify_all()

    def reset_live(self, session_id: str = '') -> None:
        with self.lock:
            self.session_id = str(session_id or '')
            self.camera_frame = None
            self.map_layers_cache = None
            for key in (
                'motion', 'odom', 'pointcloud', 'map_slice', 'map_layers_meta',
                'mission', 'mission_state', 'mission_request', 'exploration',
                'map_handover', 'perception_result', 'clock', 'imu',
            ):
                self.state[key] = None
            self.state['trajectory'] = []
            self.state['world_trajectory'] = []
            self.state['camera'] = {'available': False}
            self.state['sources'] = {}
            self.state['health'] = {}
            self.state['mission_targets'] = []
            gw = self.state.setdefault('gateway', {})
            gw['session_id'] = self.session_id
        self.notify_sse()
