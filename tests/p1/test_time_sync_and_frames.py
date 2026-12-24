"""L1 unit tests for unified time-domain sync and FrameTransformRegistry (P1)."""
from __future__ import annotations

import math
import numpy as np

from sky_sentinel_exploration.core.tunnel_zones import WorldAnchor
from sky_sentinel_mapping.core.time_sync import (
    TimeDomain,
    TimeDomainManager,
    compute_alignment_error_stats,
)
from sky_sentinel_mapping.core.transforms import (
    FrameTransformRegistry,
    planar_anchor_to_world,
    world_to_planar_anchor,
)


def test_time_domain_epochs_pause_jump_and_2hop_mapping():
    mgr = TimeDomainManager(backward_jump_tol_s=1e-4, forward_jump_tol_s=10.0, pause_wall_tol_s=0.5)
    assert mgr.epoch_id == 0

    s1 = mgr.observe(TimeDomain.SIM_TIME, 10.0, 100.0)
    assert s1.epoch_id == 0 and not s1.paused and not s1.jumped

    # Same sim_time while wall monotonic advances >= 0.5s -> paused=True
    s2 = mgr.observe(TimeDomain.SIM_TIME, 10.0, 100.8)
    assert s2.paused is True and s2.jumped is False

    # Unanchored cross-domain conversion must return None (N/A)
    assert mgr.convert(10.0, TimeDomain.SIM_TIME, TimeDomain.PX4_BOOT_TIME) is None

    # Register 2-hop anchors via HOST_MONOTONIC
    mgr.register_anchor(TimeDomain.SIM_TIME, 10.0, TimeDomain.HOST_MONOTONIC, 100.0)
    mgr.register_anchor(TimeDomain.PX4_BOOT_TIME, 5.0, TimeDomain.HOST_MONOTONIC, 100.0)
    assert math.isclose(mgr.convert(12.5, TimeDomain.SIM_TIME, TimeDomain.PX4_BOOT_TIME), 7.5)
    assert math.isclose(mgr.convert(7.5, TimeDomain.PX4_BOOT_TIME, TimeDomain.SIM_TIME), 12.5)

    # Backward jump advances epoch and invalidates old anchors
    old_epoch = mgr.epoch_id
    s3 = mgr.observe(TimeDomain.SIM_TIME, 1.0, 101.0)
    assert s3.jumped is True
    assert s3.epoch_id == old_epoch + 1
    assert mgr.convert(10.0, TimeDomain.SIM_TIME, TimeDomain.HOST_MONOTONIC, sample_epoch=old_epoch) is None
    assert mgr.convert(10.0, TimeDomain.SIM_TIME, TimeDomain.PX4_BOOT_TIME) is None


def test_alignment_error_stats():
    stats = compute_alignment_error_stats([0.001, -0.003, 0.005, 0.002])
    assert stats.matched_count == 4
    assert math.isclose(stats.max_abs_error_ms, 5.0)
    assert math.isclose(stats.mean_abs_error_ms, 2.75)
    empty = compute_alignment_error_stats([])
    assert empty.matched_count == 0 and empty.max_abs_error_ms is None


def test_frame_transform_registry_and_planar_anchor_ssot():
    reg = FrameTransformRegistry()
    # world -> camera_init (translation + identity), camera_init -> base_link, base_link -> mid360_link
    reg.register_se3('world', 'camera_init', [4.0, 14.0, 0.055], [0.0, 0.0, 0.0, 1.0])
    reg.register_se3('camera_init', 'base_link', [1.0, 2.0, 1.5], [0.0, 0.0, 0.0, 1.0])
    reg.register_se3('base_link', 'mid360_link', [0.0, 0.0, 0.16], [0.0, 0.0, 0.0, 1.0])

    pt_world = reg.transform_point('world', 'mid360_link', [0.0, 0.0, 0.0])
    assert np.allclose(pt_world, [5.0, 16.0, 1.715])
    pt_back = reg.transform_point('mid360_link', 'world', pt_world)
    assert np.allclose(pt_back, [0.0, 0.0, 0.0])

    anchor = WorldAnchor(origin_x=4.0, origin_y=14.0, origin_z=0.055, yaw_rad=0.3)
    wx, wy, wz = anchor.camera_init_to_world(1.5, -2.0, 1.2)
    assert np.allclose(
        (wx, wy, wz),
        planar_anchor_to_world(1.5, -2.0, 1.2, 4.0, 14.0, 0.055, 0.3),
    )
    assert np.allclose(
        anchor.world_to_camera_init(wx, wy, wz),
        world_to_planar_anchor(wx, wy, wz, 4.0, 14.0, 0.055, 0.3),
    )
    assert np.allclose(anchor.world_to_camera_init(wx, wy, wz), (1.5, -2.0, 1.2))
