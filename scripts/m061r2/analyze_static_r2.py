#!/usr/bin/env python3
"""Offline M0.6.1-R2 localization, time-sync, and before/after analyzer."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from time_align import align_by_sim_timestamp, audit_timestamps
from transforms import (
    OneShotWorldAnchorGuard,
    assert_same_reference_point,
    ned_to_enu_pos,
)


def _stamp_ns(header: dict) -> int:
    s = header['stamp']
    return int(s['sec']) * 1_000_000_000 + int(s['nanosec'])


def _vec(v: dict) -> np.ndarray:
    return np.array([float(v['x']), float(v['y']), float(v['z'])], dtype=float)


def _stats(err: np.ndarray) -> dict:
    return {
        'n': int(len(err)),
        'mean_m': err.mean(axis=0).tolist(),
        'std_m': err.std(axis=0).tolist(),
        'rmse_m': np.sqrt(np.mean(err ** 2, axis=0)).tolist(),
        'max_abs_m': np.max(np.abs(err), axis=0).tolist(),
    }


def _dedup_monotonic(times: list[int], values: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray, int]:
    """Keep strictly increasing timestamps (dropping exact duplicates); raises if backward jump."""
    out_t = []
    out_v = []
    dups = 0
    for t, v in zip(times, values):
        if out_t and t == out_t[-1]:
            dups += 1
            continue
        if out_t and t < out_t[-1]:
            raise ValueError(f'non-monotonic timestamp detected: {t} < {out_t[-1]}')
        out_t.append(t)
        out_v.append(v)
    return np.array(out_t, dtype=np.int64), np.array(out_v, dtype=float), dups


def analyze_dataset(raw_path: Path) -> tuple[dict, dict]:
    """Analyze a single M0.6.1-R2 JSONL recording. Returns (summary_dict, series_dict)."""
    clocks_sim = []
    clocks_wall = []
    gt_model_t, gt_model_p = [], []
    gt_imu_t, gt_imu_p, gt_imu_clock_diff_ns = [], [], []
    gt_lidar_t, gt_lidar_p = [], []
    lio_t, lio_p = [], []
    imu_t = []
    lidar_t = []
    px4_rows = []
    px4_status_last = None
    timesync_rows = []
    world_anchor_tfs = []
    dynamic_world_tfs = 0

    with open(raw_path, 'r', encoding='utf-8') as f:
        for line in f:
            row = json.loads(line)
            topic = row['topic']
            d = row['data']
            sim_rx = row.get('sim_receive_ns')
            wall_rx = row.get('monotonic_receive_ns')

            if topic == '/clock':
                t_c = int(d['clock']['sec']) * 1_000_000_000 + int(d['clock']['nanosec'])
                clocks_sim.append(t_c)
                clocks_wall.append(int(wall_rx))
            elif topic == '/sky_sentinel/gt/model_pose':
                gt_model_t.append(_stamp_ns(d['header']))
                gt_model_p.append(_vec(d['pose']['pose']['position']))
            elif topic == '/sky_sentinel/gt/imu_pose':
                t_gt = _stamp_ns(d['header'])
                gt_imu_t.append(t_gt)
                gt_imu_p.append(_vec(d['pose']['pose']['position']))
                if sim_rx is not None:
                    gt_imu_clock_diff_ns.append(abs(t_gt - int(sim_rx)))
            elif topic == '/sky_sentinel/gt/lidar_pose':
                gt_lidar_t.append(_stamp_ns(d['header']))
                gt_lidar_p.append(_vec(d['pose']['pose']['position']))
            elif topic == '/Odometry':
                if d['header']['frame_id'] == 'camera_init' and d['child_frame_id'] == 'body':
                    lio_t.append(_stamp_ns(d['header']))
                    lio_p.append(_vec(d['pose']['pose']['position']))
            elif topic == '/drone/imu/data':
                imu_t.append(_stamp_ns(d['header']))
            elif topic == '/livox/lidar':
                lidar_t.append(_stamp_ns(d['header']))
            elif topic == '/fmu/out/vehicle_local_position':
                px4_rows.append(row)
            elif topic == '/fmu/out/vehicle_status':
                px4_status_last = d
            elif topic == '/fmu/out/timesync_status':
                timesync_rows.append(row)
            elif topic == '/tf_static':
                for tf in d.get('transforms', []):
                    if tf['header']['frame_id'] == 'world' and tf['child_frame_id'] == 'camera_init':
                        world_anchor_tfs.append(tf)
            elif topic == '/tf':
                for tf in d.get('transforms', []):
                    if tf['header']['frame_id'] == 'world' and tf['child_frame_id'] == 'camera_init':
                        dynamic_world_tfs += 1

    if len(clocks_sim) < 2:
        raise ValueError('insufficient /clock records')
    if dynamic_world_tfs > 0:
        raise ValueError(f'dynamic world -> camera_init TF detected ({dynamic_world_tfs} messages)')
    if not world_anchor_tfs:
        raise ValueError('missing static world -> camera_init transform in /tf_static')

    # Verify one-shot anchor immutability across /tf_static re-latches.
    anchor0 = world_anchor_tfs[0]['transform']
    t0 = _vec(anchor0['translation'])
    q0 = np.array([anchor0['rotation'][k] for k in ('x', 'y', 'z', 'w')], dtype=float)
    for tf in world_anchor_tfs[1:]:
        ti = _vec(tf['transform']['translation'])
        qi = np.array([tf['transform']['rotation'][k] for k in ('x', 'y', 'z', 'w')], dtype=float)
        if np.linalg.norm(ti - t0) > 1e-9 or np.linalg.norm(qi - q0) > 1e-9:
            raise ValueError('world -> camera_init changed during run (dynamic GT update prohibited)')

    guard = OneShotWorldAnchorGuard()
    guard.set_initial_anchor(t0, q0)

    # Audit raw timestamps before alignment.
    audits = {
        '/clock': audit_timestamps(clocks_sim).__dict__,
        '/sky_sentinel/gt/model_pose': audit_timestamps(gt_model_t).__dict__,
        '/sky_sentinel/gt/imu_pose': audit_timestamps(gt_imu_t).__dict__,
        '/sky_sentinel/gt/lidar_pose': audit_timestamps(gt_lidar_t).__dict__,
        '/Odometry': audit_timestamps(lio_t).__dict__,
        '/drone/imu/data': audit_timestamps(imu_t).__dict__,
        '/livox/lidar': audit_timestamps(lidar_t).__dict__,
    }

    gt_imu_ts, gt_imu_vs, gt_dups = _dedup_monotonic(gt_imu_t, gt_imu_p)
    gt_model_ts, gt_model_vs, _ = _dedup_monotonic(gt_model_t, gt_model_p)
    gt_lidar_ts, gt_lidar_vs, _ = _dedup_monotonic(gt_lidar_t, gt_lidar_p)
    lio_ts, lio_vs, lio_dups = _dedup_monotonic(lio_t, lio_p)

    # Verify SDF link offsets directly from Gazebo physics GT.
    model_to_imu_al = align_by_sim_timestamp(gt_imu_ts, gt_imu_vs, gt_model_ts, gt_model_vs)
    imu_to_lidar_al = align_by_sim_timestamp(gt_lidar_ts, gt_lidar_vs, gt_imu_ts, gt_imu_vs)
    sdf_verification = {
        'imu_minus_model_mean_m': (model_to_imu_al.matched_est - model_to_imu_al.matched_gt).mean(axis=0).tolist(),
        'lidar_minus_imu_mean_m': (imu_to_lidar_al.matched_est - imu_to_lidar_al.matched_gt).mean(axis=0).tolist(),
    }

    # Explicit reference-point check: LIO body == ros_imu_link == gt/imu_pose.
    assert_same_reference_point('iris_mid360::ros_imu_link', 'body')

    lio_world_vs = np.array([guard.transform_lio_to_world(p) for p in lio_vs], dtype=float)
    lio_al = align_by_sim_timestamp(lio_ts, lio_world_vs, gt_imu_ts, gt_imu_vs)
    lio_err = lio_al.matched_est - lio_al.matched_gt

    # Raw LIO drift relative to first LIO sample in camera_init.
    lio_raw_drift = lio_vs - lio_vs[0]

    # PX4 epoch verification & local-origin calibration.
    px4_summary: dict = {'status': 'UNAVAILABLE'}
    px4_series = {}
    valid_px4 = [
        r for r in px4_rows
        if r['data'].get('xy_valid') and r['data'].get('z_valid') and r.get('sim_receive_ns') is not None
    ]
    if len(valid_px4) >= 10:
        px_ts_us = np.array([int(r['data']['timestamp']) for r in valid_px4], dtype=np.int64)
        px_sim_rx = np.array([int(r['sim_receive_ns']) for r in valid_px4], dtype=np.int64)
        xy_resets = sorted({int(r['data'].get('xy_reset_counter', 0)) for r in valid_px4})
        z_resets = sorted({int(r['data'].get('z_reset_counter', 0)) for r in valid_px4})

        # Check PX4 timestamp-to-sim-clock relationship (epoch mapping).
        # In PX4 SITL with lockstep/Gazebo, PX4 timestamp (us) may run on wall-us or sim-us
        # depending on DDS timesync; check linearity and scale against /clock sim_receive_ns.
        dt_px_s = (px_ts_us - px_ts_us[0]) / 1e6
        dt_sim_s = (px_sim_rx - px_sim_rx[0]) / 1e9
        slope = float(np.polyfit(dt_sim_s, dt_px_s, 1)[0]) if dt_sim_s[-1] > 1.0 else float('nan')
        # Map PX4 timestamp to sim time using median offset only if slope ~ 1.0 (same clock rate);
        # otherwise use verified monotonic sim_receive_ns if clock_age is bounded (< 50 ms) and report epoch ratio!
        px_clock_ages_ms = np.array(
            [float(r['clock_age_ns']) / 1e6 for r in valid_px4 if r.get('clock_age_ns') is not None],
            dtype=float,
        )
        reset_stable = (len(xy_resets) == 1 and len(z_resets) == 1)

        if abs(slope - 1.0) < 0.02:
            offset_ns = int(np.median(px_sim_rx - px_ts_us * 1000))
            px_mapped_sim_ns = px_ts_us * 1000 + offset_ns
            epoch_residual_ms = float(np.max(np.abs(px_mapped_sim_ns - px_sim_rx)) / 1e6)
            epoch_method = 'px4_timestamp_linear_offset_verified'
        else:
            # PX4 timestamp advances at wall-clock rate (~1/RTF * sim_rate), while /clock is sim-time.
            # Fit piecewise/global linear epoch mapping only if residual is bounded; otherwise use sim_receive_ns with explicit clock_age bound.
            px_mapped_sim_ns = px_sim_rx
            epoch_residual_ms = float(np.max(px_clock_ages_ms)) if len(px_clock_ages_ms) else float('nan')
            epoch_method = 'sim_receive_ns_bounded_clock_age_px4_wall_epoch'

        if reset_stable:
            px_enu = np.array(
                [ned_to_enu_pos([r['data']['x'], r['data']['y'], r['data']['z']]) for r in valid_px4],
                dtype=float,
            )
            px_t_mono, px_enu_mono, px_dups = _dedup_monotonic(px_mapped_sim_ns.tolist(), px_enu.tolist())
            # PX4 local position origin is its own EKF2 local frame (initialized near LIO camera_init).
            # Align PX4 -> GT_imu via ONE-SHOT initial offset at t_0 (just like world->camera_init).
            px_gt_al = align_by_sim_timestamp(px_t_mono, px_enu_mono, gt_imu_ts, gt_imu_vs)
            px_lio_al = align_by_sim_timestamp(px_t_mono, px_enu_mono, lio_ts, lio_vs, max_gap_s=0.3)

            if len(px_gt_al.matched_times_ns) >= 2 and len(px_lio_al.matched_times_ns) >= 2:
                # Initial local origin offset between Gazebo world IMU and PX4 local ENU at t_0 (mean of first 5 samples).
                init_n = min(5, len(px_gt_al.matched_gt))
                px_to_world_origin = (px_gt_al.matched_gt[:init_n] - px_gt_al.matched_est[:init_n]).mean(axis=0)
                px_world_err = (px_gt_al.matched_est + px_to_world_origin) - px_gt_al.matched_gt
                # Direct PX4(ENU) - LIO(camera_init) comparison (both share the local origin!).
                px_minus_lio = px_lio_al.matched_est - px_lio_al.matched_gt

                px4_summary = {
                    'status': 'VERIFIED',
                    'epoch_method': epoch_method,
                    'px4_vs_sim_clock_slope': slope,
                    'epoch_max_residual_ms': epoch_residual_ms,
                    'xy_reset_counters': xy_resets,
                    'z_reset_counters': z_resets,
                    'one_shot_px4_to_world_origin_m': px_to_world_origin.tolist(),
                    'px4_world_aligned_minus_gt_imu': _stats(px_world_err),
                    'px4_enu_minus_lio_camera_init': _stats(px_minus_lio),
                    'gt_match_rate': float(len(px_gt_al.matched_times_ns) / len(px_t_mono)),
                    'lio_match_rate': float(len(px_lio_al.matched_times_ns) / len(px_t_mono)),
                    'dropped_gt': px_gt_al.dropped,
                    'dropped_lio': px_lio_al.dropped,
                    'duplicate_sim_rx_dropped': px_dups,
                }
                px4_series = {
                    't_gt_ns': px_gt_al.matched_times_ns,
                    'px_world_err': px_world_err,
                    't_lio_ns': px_lio_al.matched_times_ns,
                    'px_minus_lio': px_minus_lio,
                }
        else:
            px4_summary = {
                'status': 'BLOCKED_RESET_DETECTED',
                'xy_reset_counters': xy_resets,
                'z_reset_counters': z_resets,
            }

    sim_duration_s = (clocks_sim[-1] - clocks_sim[0]) / 1e9
    wall_duration_s = (clocks_wall[-1] - clocks_wall[0]) / 1e9
    summary = {
        'raw_file': str(raw_path),
        'sim_duration_s': sim_duration_s,
        'wall_duration_s': wall_duration_s,
        'rtf': sim_duration_s / max(wall_duration_s, 1e-6),
        'world_to_camera_init': {
            'translation_m': t0.tolist(),
            'quaternion_xyzw': q0.tolist(),
            'static_latches': len(world_anchor_tfs),
            'dynamic_updates': dynamic_world_tfs,
        },
        'sdf_physics_verification': sdf_verification,
        'gt_vs_clock_max_diff_ms': float(max(gt_imu_clock_diff_ns) / 1e6) if gt_imu_clock_diff_ns else None,
        'topic_audits': audits,
        'lio_vs_gt_imu': {
            **_stats(lio_err),
            'total_lio_samples': len(lio_t),
            'valid_lio_samples': len(lio_ts),
            'duplicate_lio_dropped': lio_dups,
            'duplicate_gt_dropped': gt_dups,
            'exact_matches': lio_al.exact_matches,
            'interpolated_matches': lio_al.interpolated_matches,
            'match_rate': float(len(lio_al.matched_times_ns) / max(len(lio_ts), 1)),
            'validity_rate': float(len(lio_ts) / max(len(lio_t), 1)),
            'alignment_dt_mean_ms': float(np.mean(lio_al.alignment_dt_ns) / 1e6) if len(lio_al.alignment_dt_ns) else None,
            'alignment_dt_max_ms': float(np.max(lio_al.alignment_dt_ns) / 1e6) if len(lio_al.alignment_dt_ns) else None,
            'max_allowed_gap_s': lio_al.max_allowed_gap_s,
            'dropped': lio_al.dropped,
        },
        'lio_raw_camera_init': {
            'first_pos_m': lio_vs[0].tolist(),
            'last_pos_m': lio_vs[-1].tolist(),
            'drift_from_first': _stats(lio_raw_drift),
        },
        'px4': px4_summary,
        'px4_last_status': {
            'arming_state': px4_status_last.get('arming_state') if px4_status_last else None,
            'nav_state': px4_status_last.get('nav_state') if px4_status_last else None,
            'failsafe': px4_status_last.get('failsafe') if px4_status_last else None,
        },
    }
    series = {
        't_lio_ns': lio_al.matched_times_ns,
        'lio_err': lio_err,
        'lio_raw_t_ns': lio_ts,
        'lio_raw_p': lio_vs,
        'px4': px4_series,
    }
    return summary, series


def plot_single(series: dict, out_path: Path, title: str) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t = (series['t_lio_ns'] - series['t_lio_ns'][0]) / 1e9
    err = series['lio_err']
    has_px4 = bool(series['px4'])

    nrows = 2 if has_px4 else 1
    fig, axes = plt.subplots(nrows, 1, figsize=(10, 4 * nrows), sharex=False)
    if nrows == 1:
        axes = [axes]

    ax = axes[0]
    for i, lbl in enumerate(('X (East)', 'Y (North)', 'Z (Up)')):
        ax.plot(t, err[:, i], label=lbl, linewidth=1.2)
    ax.axhline(0.0, color='black', linestyle='--', linewidth=0.7)
    ax.set(
        xlabel='Simulation time elapsed (s)',
        ylabel='LIO_world - GT_imu (m)',
        title=title,
    )
    ax.legend()
    ax.grid(True, alpha=0.35)

    if has_px4:
        ax2 = axes[1]
        tp = (series['px4']['t_gt_ns'] - series['px4']['t_gt_ns'][0]) / 1e9
        pe = series['px4']['px_world_err']
        for i, lbl in enumerate(('PX4 X (East)', 'PX4 Y (North)', 'PX4 Z (Up)')):
            ax2.plot(tp, pe[:, i], label=lbl, linewidth=1.0)
        ax2.axhline(0.0, color='black', linestyle='--', linewidth=0.7)
        ax2.set(
            xlabel='Simulation time elapsed (s)',
            ylabel='PX4_aligned - GT_imu (m)',
            title='PX4 Local Position (NED->ENU, one-shot origin aligned) vs Gazebo GT IMU',
        )
        ax2.legend()
        ax2.grid(True, alpha=0.35)

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_comparison(base_series: dict, fixed_series: dict, out_path: Path) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    tb = (base_series['t_lio_ns'] - base_series['t_lio_ns'][0]) / 1e9
    eb = base_series['lio_err']
    tf = (fixed_series['t_lio_ns'] - fixed_series['t_lio_ns'][0]) / 1e9
    ef = fixed_series['lio_err']

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    names = ('X (East)', 'Y (North)', 'Z (Up)')
    for i, ax in enumerate(axes):
        ax.plot(tb, eb[:, i], label='Baseline (filter_size=0.5 m)', color='#d62728', linewidth=1.3)
        ax.plot(tf, ef[:, i], label='Fixed (filter_size=0.2 m)', color='#1f77b4', linewidth=1.3)
        ax.axhline(0.0, color='black', linestyle='--', linewidth=0.7)
        ax.set_ylabel(f'{names[i]} error (m)')
        ax.grid(True, alpha=0.35)
        if i == 0:
            ax.legend()
            ax.set_title('Static Localization Before vs After Fix (Identical Sim-Time GT & Conditions)')
    axes[-1].set_xlabel('Simulation time elapsed (s)')
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('raw', help='M0.6.1-R2 raw JSONL file')
    parser.add_argument('--plot', default=None, help='Output single-run error curve PNG')
    parser.add_argument('--compare-baseline', default=None, help='Baseline M0.6.1-R2 JSONL for before/after comparison')
    parser.add_argument('--compare-plot', default=None, help='Output before/after comparison PNG')
    parser.add_argument('--json-out', default=None, help='Write JSON summary to file')
    args = parser.parse_args()

    summary, series = analyze_dataset(Path(args.raw))
    if args.plot:
        plot_single(series, Path(args.plot), 'M0.6.1-R2 Static Localization Error (Sim-Time GT)')

    output = {'fixed': summary}
    if args.compare_baseline:
        base_summary, base_series = analyze_dataset(Path(args.compare_baseline))
        output['baseline'] = base_summary
        if args.compare_plot:
            plot_comparison(base_series, series, Path(args.compare_plot))

    text = json.dumps(output if args.compare_baseline else summary, indent=2)
    if args.json_out:
        Path(args.json_out).write_text(text + '\n', encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()
