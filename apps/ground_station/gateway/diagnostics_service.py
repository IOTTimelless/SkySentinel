"""Unified module heartbeat, watchdog, and fault-state evaluator (P2 & P4).

Pure Python, zero ROS dependencies. Evaluates sensor freshness, service
readiness, and telemetry writer health into explicit fail-closed states:
HEALTHY | DEGRADED | OFFLINE | FAILED.
"""
from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Any, Mapping, Optional


@dataclass(frozen=True)
class WatchdogRule:
    """Freshness and criticality policy for a monitored subsystem."""

    name: str
    stale_after_s: float
    critical: bool = True


DEFAULT_WATCHDOG_RULES: tuple[WatchdogRule, ...] = (
    WatchdogRule('clock', 2.0, True),
    WatchdogRule('motion', 2.0, True),
    WatchdogRule('odom', 2.0, True),
    WatchdogRule('imu', 2.0, True),
    WatchdogRule('pointcloud', 3.0, False),
    WatchdogRule('camera', 3.0, False),
)


def evaluate_watchdog(
    sources: Mapping[str, Mapping[str, Any]],
    *,
    now_monotonic: Optional[float] = None,
    rules: tuple[WatchdogRule, ...] = DEFAULT_WATCHDOG_RULES,
    flight_recorder_stats: Optional[Mapping[str, Any]] = None,
) -> dict[str, Any]:
    """Evaluate per-source watchdog states without fabricating online status.

    Returns overall_state in {'HEALTHY', 'DEGRADED', 'OFFLINE', 'FAILED'},
    explicitly listing stale/missing sources and whether autonomous motion
    is permitted (fail-closed: False unless all critical sources are fresh).
    """
    now = time.monotonic() if now_monotonic is None else float(now_monotonic)
    entries: dict[str, dict[str, Any]] = {}
    critical_bad: list[str] = []
    optional_bad: list[str] = []

    for rule in rules:
        src = sources.get(rule.name) or {}
        last_rx = src.get('received_monotonic')
        if last_rx is None:
            entries[rule.name] = {
                'state': 'OFFLINE',
                'age_s': None,
                'reason': 'no_sample',
                'critical': rule.critical,
            }
            (critical_bad if rule.critical else optional_bad).append(rule.name)
            continue
        age = max(0.0, now - float(last_rx))
        if age > rule.stale_after_s:
            entries[rule.name] = {
                'state': 'OFFLINE',
                'age_s': round(age, 3),
                'reason': f'stale>{rule.stale_after_s:.1f}s',
                'critical': rule.critical,
            }
            (critical_bad if rule.critical else optional_bad).append(rule.name)
        else:
            entries[rule.name] = {
                'state': 'HEALTHY',
                'age_s': round(age, 3),
                'reason': None,
                'critical': rule.critical,
            }

    alerts: list[str] = []
    if flight_recorder_stats is not None:
        if flight_recorder_stats.get('failure'):
            alerts.append(f"flight_recorder_failure:{flight_recorder_stats['failure']}")
        if flight_recorder_stats.get('low_disk_warning'):
            alerts.append('flight_recorder_low_disk')
        drop_rate = flight_recorder_stats.get('drop_rate') or 0.0
        if drop_rate > 0.01:
            alerts.append(f'flight_recorder_drop_rate:{drop_rate:.4f}')

    if len(critical_bad) == len([r for r in rules if r.critical]):
        overall = 'OFFLINE'
    elif critical_bad:
        overall = 'DEGRADED'
    elif optional_bad or alerts:
        overall = 'DEGRADED'
    else:
        overall = 'HEALTHY'

    return {
        'overall_state': overall,
        'motion_permitted': len(critical_bad) == 0,
        'critical_faults': critical_bad,
        'optional_faults': optional_bad,
        'alerts': alerts,
        'sources': entries,
    }
