"""Automated tests for M0.6.2 real-data HealthMonitor (timeouts, invalid data, reset, pause, conflicts)."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

PKG_SRC = Path(__file__).resolve().parents[2] / 'drone_ws/src/sky_sentinel_motion'
if str(PKG_SRC) not in sys.path:
    sys.path.insert(0, str(PKG_SRC))

from sky_sentinel_motion.core.health_monitor import HealthLevel, HealthMonitor, HealthMonitorConfig


def _feed_healthy(hm: HealthMonitor, sim_t: float, wall_t: float, on_ground_disarmed: bool = False) -> None:
    hm.update_clock(sim_t, wall_t)
    hm.update_lidar(sim_t, wall_t, 1500)
    hm.update_imu(sim_t, wall_t, (0.0, 0.0, 0.0), (0.0, 0.0, 9.81))
    hm.update_lio(sim_t, wall_t, (4.0, 14.0, 0.1), (0.0, 0.0, 0.0, 1.0))
    hm.update_tf_status(True, wall_t)
    hm.update_px4_status(sim_t, wall_t, nav_state=2, failsafe=False, gcs_connection_lost=False)
    hm.update_px4_local_position(
        sim_t, wall_t,
        xy_valid=True, z_valid=True,
        position_ned=(0.0, 0.0, 0.0),
        dead_reckoning=False,
        xy_reset_counter=0, z_reset_counter=0, heading_reset_counter=0,
        on_ground_disarmed=on_ground_disarmed,
    )
    hm.update_control_publishers({}, wall_t)


class TestHealthMonitor(unittest.TestCase):
    def test_all_healthy_baseline(self):
        hm = HealthMonitor()
        _feed_healthy(hm, 10.0, 100.0)
        snap = hm.evaluate(100.1)
        self.assertTrue(snap.overall_healthy)
        self.assertEqual(snap.active_failures, [])

    def test_sensor_and_px4_timeouts(self):
        hm = HealthMonitor(HealthMonitorConfig(
            lidar_timeout_wall_s=1.0,
            imu_timeout_wall_s=0.5,
            lio_timeout_wall_s=0.8,
            px4_status_timeout_wall_s=1.0,
            px4_local_pos_timeout_wall_s=1.0,
            clock_pause_wall_s=1.0,
        ))
        _feed_healthy(hm, 10.0, 100.0)
        snap = hm.evaluate(102.0)
        self.assertFalse(snap.overall_healthy)
        for expected in ('lidar_timeout', 'imu_timeout', 'lio_timeout', 'px4_timeout', 'clock_paused'):
            self.assertIn(expected, snap.active_failures)

    def test_clock_paused_detected_via_wall_clock(self):
        hm = HealthMonitor(HealthMonitorConfig(clock_pause_wall_s=1.0))
        _feed_healthy(hm, 10.0, 100.0)
        # Sim time stays stuck at 10.0 while wall time advances by 1.5s
        hm.update_clock(10.0, 101.5)
        snap = hm.evaluate(101.5)
        self.assertIn('clock_paused', snap.active_failures)
        self.assertEqual(snap.sources['clock'].status, HealthLevel.FAULT)

    def test_clock_reversal_and_sim_reset(self):
        hm = HealthMonitor()
        _feed_healthy(hm, 10.0, 100.0)
        hm.update_clock(0.1, 100.2)
        snap = hm.evaluate(100.2)
        self.assertIn('clock_reversed', snap.active_failures)
        self.assertIn('sim_reset_detected', snap.active_failures)

    def test_invalid_position_and_px4_reset_counter(self):
        hm = HealthMonitor()
        _feed_healthy(hm, 10.0, 100.0)
        hm.update_px4_local_position(
            10.2, 100.2,
            xy_valid=False, z_valid=True,
            position_ned=(math.nan, 0.0, 0.0),
            dead_reckoning=True,
            xy_reset_counter=1, z_reset_counter=0, heading_reset_counter=0,
        )
        snap = hm.evaluate(100.2)
        self.assertIn('px4_invalid_local_position', snap.active_failures)
        self.assertIn('px4_ev_fusion_inactive', snap.active_failures)
        self.assertIn('px4_local_position_reset', snap.active_failures)

    def _px4_pos(self, hm, sim_t, wall_t, resets, **kw):
        hm.update_px4_local_position(
            sim_t, wall_t,
            xy_valid=True, z_valid=True,
            position_ned=(0.0, 0.0, 0.0),
            dead_reckoning=False,
            xy_reset_counter=resets[0], z_reset_counter=resets[1], heading_reset_counter=resets[2],
            **kw,
        )

    def test_px4_reset_on_ground_before_arm_does_not_latch(self):
        hm = HealthMonitor()
        _feed_healthy(hm, 10.0, 100.0, on_ground_disarmed=True)
        self._px4_pos(hm, 10.0, 100.0, (1, 1, 0), on_ground_disarmed=True)
        self._px4_pos(hm, 10.1, 100.1, (2, 2, 1), on_ground_disarmed=True)
        snap = hm.evaluate(100.1)
        self.assertNotIn("px4_local_position_reset", snap.active_failures)

    def test_px4_reset_when_armed_or_after_ground_phase_latches(self):
        hm = HealthMonitor()
        _feed_healthy(hm, 10.0, 100.0, on_ground_disarmed=True)
        self._px4_pos(hm, 10.0, 100.0, (1, 1, 0), on_ground_disarmed=True)
        self._px4_pos(hm, 10.1, 100.1, (2, 1, 0), on_ground_disarmed=False)
        self.assertIn("px4_local_position_reset", hm.evaluate(100.1).active_failures)
        hm2 = HealthMonitor()
        _feed_healthy(hm2, 10.0, 100.0, on_ground_disarmed=True)
        self._px4_pos(hm2, 10.0, 100.0, (1, 1, 0), on_ground_disarmed=True)
        self._px4_pos(hm2, 10.1, 100.1, (1, 1, 0), on_ground_disarmed=False)
        self._px4_pos(hm2, 10.2, 100.2, (1, 1, 0), on_ground_disarmed=True)
        self._px4_pos(hm2, 10.3, 100.3, (2, 1, 0), on_ground_disarmed=True)
        self.assertIn("px4_local_position_reset", hm2.evaluate(100.3).active_failures)

    def test_lio_jump_and_timestamp_reversal(self):
        hm = HealthMonitor(HealthMonitorConfig(lio_max_jump_m=0.5))
        _feed_healthy(hm, 10.0, 100.0)
        hm.update_lio(9.5, 100.1, (6.0, 14.0, 0.1), (0.0, 0.0, 0.0, 1.0))
        snap = hm.evaluate(100.1)
        self.assertIn('lio_timestamp_reversed', snap.active_failures)
        self.assertTrue(any(f.startswith('lio_position_jump') for f in snap.active_failures))

    def test_duplicate_control_source_detected(self):
        hm = HealthMonitor()
        _feed_healthy(hm, 10.0, 100.0)
        hm.update_control_publishers({'/fmu/in/trajectory_setpoint': ['rogue_controller']}, 100.1)
        snap = hm.evaluate(100.1)
        self.assertIn('control_source_conflict', snap.active_failures)
        self.assertEqual(snap.sources['control_ownership'].status, HealthLevel.FAULT)


if __name__ == '__main__':
    unittest.main()
