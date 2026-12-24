"""Unified time-domain management and cross-source synchronization for SkySentinel.

Strictly ROS-independent (pure Python + stdlib). Models the six time domains
observed across the simulation, flight controller, gateway, and browser:
- SIM_TIME: Gazebo /clock simulation seconds
- ROS_HEADER_TIME: ROS 2 message header stamp seconds
- PX4_BOOT_TIME: PX4 autopilot boot-relative seconds
- HOST_MONOTONIC: Linux CLOCK_MONOTONIC seconds
- WALL_UTC: System wall-clock Unix epoch seconds (UTC)
- BROWSER_RX_TIME: Browser client receipt timestamp seconds

Design invariants:
- Never subtract or compare raw timestamps from different domains directly.
- Preserve both source timestamp and local monotonic receipt timestamp.
- Detect simulation pause, rewind, restart, and scene-switch jumps via explicit
  epoch tracking instead of silently clamping backward timestamps.
- Return None when a reliable cross-domain mapping is unavailable so callers
  explicitly render N/A instead of fabricating synchronized times.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Dict, Iterable, Optional, Tuple


class TimeDomain(str, Enum):
    """Canonical time domains across SkySentinel."""

    SIM_TIME = 'SIM_TIME'
    ROS_HEADER_TIME = 'ROS_HEADER_TIME'
    PX4_BOOT_TIME = 'PX4_BOOT_TIME'
    HOST_MONOTONIC = 'HOST_MONOTONIC'
    WALL_UTC = 'WALL_UTC'
    BROWSER_RX_TIME = 'BROWSER_RX_TIME'


@dataclass(frozen=True)
class StampedSample:
    """Envelope preserving both original source timestamp and receipt timestamp."""

    source_domain: TimeDomain
    source_time_s: Optional[float]
    rx_monotonic_s: float
    epoch_id: int
    paused: bool = False
    jumped: bool = False
    jump_reason: Optional[str] = None


@dataclass(frozen=True)
class TimeAnchor:
    """Linear offset anchor mapping src_time_s + offset_s -> dst_time_s within an epoch."""

    src_domain: TimeDomain
    dst_domain: TimeDomain
    offset_s: float
    epoch_id: int
    established_at_mono_s: float


@dataclass
class AlignmentErrorStats:
    """Summary statistics for cross-source timestamp alignment errors."""

    matched_count: int
    max_abs_error_ms: Optional[float]
    mean_abs_error_ms: Optional[float]
    p95_abs_error_ms: Optional[float]


def compute_alignment_error_stats(deltas_s: Iterable[float]) -> AlignmentErrorStats:
    """Compute max/mean/P95 absolute time-matching error in milliseconds."""
    values = sorted(abs(float(d)) * 1000.0 for d in deltas_s if d is not None and math.isfinite(float(d)))
    if not values:
        return AlignmentErrorStats(0, None, None, None)
    p95_idx = min(len(values) - 1, int(math.ceil(0.95 * len(values))) - 1)
    return AlignmentErrorStats(
        matched_count=len(values),
        max_abs_error_ms=values[-1],
        mean_abs_error_ms=math.fsum(values) / len(values),
        p95_abs_error_ms=values[p95_idx],
    )


class TimeDomainManager:
    """Tracks per-domain epochs, detects pause/restart/jumps, and maps domains explicitly."""

    def __init__(
        self,
        *,
        backward_jump_tol_s: float = 1e-4,
        forward_jump_tol_s: float = 10.0,
        pause_wall_tol_s: float = 0.5,
    ):
        self._backward_jump_tol_s = max(0.0, float(backward_jump_tol_s))
        self._forward_jump_tol_s = max(0.1, float(forward_jump_tol_s))
        self._pause_wall_tol_s = max(0.05, float(pause_wall_tol_s))
        self._epoch: int = 0
        self._last_sample: Dict[TimeDomain, Tuple[float, float]] = {}
        self._anchors: Dict[Tuple[TimeDomain, TimeDomain], TimeAnchor] = {}

    @property
    def epoch_id(self) -> int:
        return self._epoch

    def reset_epoch(self, reason: str = 'manual_reset') -> int:
        """Advance epoch (e.g., scene switch or sim restart) and invalidate stale anchors."""
        self._epoch += 1
        self._last_sample.clear()
        self._anchors.clear()
        return self._epoch

    def observe(
        self,
        domain: TimeDomain,
        source_time_s: Optional[float],
        rx_monotonic_s: float,
    ) -> StampedSample:
        """Record a sample from `domain`, detecting backward/forward jumps or sim pause."""
        if not math.isfinite(rx_monotonic_s):
            raise ValueError('rx_monotonic_s must be finite')
        if source_time_s is None or not math.isfinite(source_time_s):
            return StampedSample(
                source_domain=domain,
                source_time_s=None,
                rx_monotonic_s=float(rx_monotonic_s),
                epoch_id=self._epoch,
                paused=False,
                jumped=False,
                jump_reason='invalid_source_time',
            )

        t_src = float(source_time_s)
        t_rx = float(rx_monotonic_s)
        prev = self._last_sample.get(domain)
        paused = False
        jumped = False
        jump_reason: Optional[str] = None

        if prev is not None:
            prev_src, prev_rx = prev
            dt_src = t_src - prev_src
            dt_rx = t_rx - prev_rx
            if dt_src < -self._backward_jump_tol_s:
                jumped = True
                jump_reason = f'{domain.value}_backward_jump({dt_src:.3f}s)'
                self._epoch += 1
                self._anchors = {
                    k: v for k, v in self._anchors.items() if v.epoch_id == self._epoch
                }
            elif domain in (TimeDomain.SIM_TIME, TimeDomain.PX4_BOOT_TIME) and dt_src > self._forward_jump_tol_s and dt_rx < self._forward_jump_tol_s * 0.5:
                jumped = True
                jump_reason = f'{domain.value}_forward_jump({dt_src:.3f}s)'
                self._epoch += 1
                self._anchors.clear()
            elif domain == TimeDomain.SIM_TIME and abs(dt_src) <= 1e-9 and dt_rx >= self._pause_wall_tol_s:
                paused = True

        self._last_sample[domain] = (t_src, t_rx)
        return StampedSample(
            source_domain=domain,
            source_time_s=t_src,
            rx_monotonic_s=t_rx,
            epoch_id=self._epoch,
            paused=paused,
            jumped=jumped,
            jump_reason=jump_reason,
        )

    def register_anchor(
        self,
        src_domain: TimeDomain,
        src_time_s: float,
        dst_domain: TimeDomain,
        dst_time_s: float,
        *,
        established_at_mono_s: float = 0.0,
    ) -> TimeAnchor:
        """Bind an explicit bidirectional offset anchor between two domains in the current epoch."""
        if not (math.isfinite(src_time_s) and math.isfinite(dst_time_s)):
            raise ValueError('anchor timestamps must be finite')
        offset = float(dst_time_s) - float(src_time_s)
        fwd = TimeAnchor(src_domain, dst_domain, offset, self._epoch, float(established_at_mono_s))
        rev = TimeAnchor(dst_domain, src_domain, -offset, self._epoch, float(established_at_mono_s))
        self._anchors[(src_domain, dst_domain)] = fwd
        self._anchors[(dst_domain, src_domain)] = rev
        return fwd

    def convert(
        self,
        time_s: Optional[float],
        src_domain: TimeDomain,
        dst_domain: TimeDomain,
        *,
        sample_epoch: Optional[int] = None,
    ) -> Optional[float]:
        """Convert `time_s` from `src_domain` to `dst_domain`.

        Returns None (explicit N/A) when:
        - `time_s` is None/non-finite
        - `sample_epoch` does not match the current active epoch
        - no direct or 2-hop anchor exists in the current epoch
        """
        if time_s is None or not math.isfinite(time_s):
            return None
        if sample_epoch is not None and sample_epoch != self._epoch:
            return None
        if src_domain == dst_domain:
            return float(time_s)

        direct = self._anchors.get((src_domain, dst_domain))
        if direct is not None and direct.epoch_id == self._epoch:
            return float(time_s) + direct.offset_s

        # 2-hop resolution through a common bridge domain (typically HOST_MONOTONIC)
        for (a, mid), first in self._anchors.items():
            if a != src_domain or first.epoch_id != self._epoch:
                continue
            second = self._anchors.get((mid, dst_domain))
            if second is not None and second.epoch_id == self._epoch:
                return float(time_s) + first.offset_s + second.offset_s
        return None
