#!/usr/bin/env python3
"""Strict simulation-timestamp alignment and anomaly detection for SkySentinel."""
from __future__ import annotations

from dataclasses import dataclass, field
import numpy as np


@dataclass
class SeriesAudit:
    total_count: int = 0
    valid_count: int = 0
    non_monotonic_count: int = 0
    out_of_order_count: int = 0
    duplicate_count: int = 0
    invalid_stamp_count: int = 0
    median_dt_s: float | None = None
    max_dt_s: float | None = None
    rate_hz: float | None = None
    gap_count: int = 0


@dataclass
class AlignmentResult:
    matched_times_ns: np.ndarray
    matched_est: np.ndarray
    matched_gt: np.ndarray
    alignment_dt_ns: np.ndarray
    exact_matches: int
    interpolated_matches: int
    dropped: dict[str, int] = field(default_factory=dict)
    max_allowed_gap_s: float = 0.0


def audit_timestamps(timestamps_ns: list[int] | np.ndarray, gap_factor: float = 2.5) -> SeriesAudit:
    """Audit a raw timestamp sequence BEFORE sorting to detect reversals, out-of-order, and gaps."""
    audit = SeriesAudit(total_count=len(timestamps_ns))
    if len(timestamps_ns) == 0:
        return audit

    valid = []
    prev = None
    for raw in timestamps_ns:
        if raw is None or not np.isfinite(raw) or int(raw) <= 0:
            audit.invalid_stamp_count += 1
            continue
        t = int(raw)
        if prev is not None:
            if t < prev:
                audit.non_monotonic_count += 1
                audit.out_of_order_count += 1
            elif t == prev:
                audit.duplicate_count += 1
        prev = t
        valid.append(t)

    audit.valid_count = len(valid)
    if len(valid) >= 2:
        arr = np.array(valid, dtype=np.int64)
        diffs = np.diff(arr)
        pos_diffs = diffs[diffs > 0]
        if len(pos_diffs) > 0:
            med_ns = float(np.median(pos_diffs))
            audit.median_dt_s = med_ns / 1e9
            audit.max_dt_s = float(np.max(pos_diffs)) / 1e9
            audit.rate_hz = 1e9 / med_ns if med_ns > 0 else None
            audit.gap_count = int(np.sum(pos_diffs > med_ns * gap_factor))
    return audit


def align_by_sim_timestamp(
    est_times_ns: np.ndarray,
    est_values: np.ndarray,
    gt_times_ns: np.ndarray,
    gt_values: np.ndarray,
    max_gap_s: float | None = None,
    exact_tol_ns: int = 1_000_000,
    reject_non_monotonic: bool = True,
) -> AlignmentResult:
    """Align estimation samples against Ground Truth strictly by simulation timestamp.

    - Never matches by array index.
    - Rejects backward/non-monotonic timestamps when reject_non_monotonic=True.
    - Prefers exact timestamp match (within exact_tol_ns); otherwise linearly
      interpolates between bracketing GT samples only if the bracket width is
      <= max_gap_s (default: 2.5 * median GT sampling interval).
    - Reports all dropped samples with explicit reasons.
    """
    est_t = np.asarray(est_times_ns, dtype=np.int64)
    est_v = np.asarray(est_values, dtype=float)
    gt_t = np.asarray(gt_times_ns, dtype=np.int64)
    gt_v = np.asarray(gt_values, dtype=float)

    if len(est_t) != len(est_v) or len(gt_t) != len(gt_v):
        raise ValueError('timestamp and value arrays must have matching lengths')
    if len(gt_t) < 2:
        raise ValueError('insufficient Ground Truth samples for timestamp alignment')

    gt_diffs = np.diff(gt_t)
    if np.any(gt_diffs < 0):
        raise ValueError('Ground Truth timestamps contain backward/out-of-order jump')
    if np.any(gt_diffs == 0):
        raise ValueError('Ground Truth timestamps contain duplicates')

    if reject_non_monotonic and len(est_t) >= 2 and np.any(np.diff(est_t) < 0):
        raise ValueError('Estimation timestamps contain backward/out-of-order jump')

    median_gt_dt_s = float(np.median(gt_diffs)) / 1e9
    allowed_gap_s = max_gap_s if max_gap_s is not None else max(2.5 * median_gt_dt_s, 0.05)
    allowed_gap_ns = int(round(allowed_gap_s * 1e9))

    dropped = {
        'invalid_stamp': 0,
        'out_of_range': 0,
        'gap_exceeded': 0,
        'non_monotonic': 0,
    }

    m_t = []
    m_est = []
    m_gt = []
    m_dt = []
    exact = 0
    interp_cnt = 0

    prev_t = None
    for t, val in zip(est_t, est_v):
        if t <= 0 or not np.all(np.isfinite(val)):
            dropped['invalid_stamp'] += 1
            continue
        if prev_t is not None and t < prev_t:
            dropped['non_monotonic'] += 1
            continue
        prev_t = t

        if t < gt_t[0] or t > gt_t[-1]:
            dropped['out_of_range'] += 1
            continue

        idx = int(np.searchsorted(gt_t, t))
        if idx < len(gt_t) and abs(int(gt_t[idx]) - int(t)) <= exact_tol_ns:
            m_t.append(int(t))
            m_est.append(val)
            m_gt.append(gt_v[idx])
            m_dt.append(abs(int(gt_t[idx]) - int(t)))
            exact += 1
            continue
        if idx > 0 and abs(int(gt_t[idx - 1]) - int(t)) <= exact_tol_ns:
            m_t.append(int(t))
            m_est.append(val)
            m_gt.append(gt_v[idx - 1])
            m_dt.append(abs(int(gt_t[idx - 1]) - int(t)))
            exact += 1
            continue

        i0 = max(0, idx - 1)
        i1 = min(len(gt_t) - 1, idx)
        bracket_ns = int(gt_t[i1] - gt_t[i0])
        if bracket_ns <= 0 or bracket_ns > allowed_gap_ns:
            dropped['gap_exceeded'] += 1
            continue

        alpha = (int(t) - int(gt_t[i0])) / float(bracket_ns)
        gt_interp = gt_v[i0] + alpha * (gt_v[i1] - gt_v[i0])
        nearest_dt = min(abs(int(t) - int(gt_t[i0])), abs(int(gt_t[i1]) - int(t)))
        m_t.append(int(t))
        m_est.append(val)
        m_gt.append(gt_interp)
        m_dt.append(nearest_dt)
        interp_cnt += 1

    dim = est_v.shape[1] if est_v.ndim == 2 else 1
    empty_shape = (0, dim) if est_v.ndim == 2 else (0,)
    return AlignmentResult(
        matched_times_ns=np.array(m_t, dtype=np.int64),
        matched_est=np.array(m_est, dtype=float) if m_est else np.empty(empty_shape, dtype=float),
        matched_gt=np.array(m_gt, dtype=float) if m_gt else np.empty(empty_shape, dtype=float),
        alignment_dt_ns=np.array(m_dt, dtype=np.int64),
        exact_matches=exact,
        interpolated_matches=interp_cnt,
        dropped=dropped,
        max_allowed_gap_s=allowed_gap_s,
    )
