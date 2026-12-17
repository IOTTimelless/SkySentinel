"""Simulation-only calibration: world/model ground truth vs LIO IMU pose."""
import numpy as np
from scipy.spatial.transform import Rotation

def anchor_from_sample(world_xyz, world_q, lio_xyz, lio_q, imu_z):
    rw = Rotation.from_quat(world_q)
    rl = Rotation.from_quat(lio_q)
    transform = rw * rl.inv()
    position = np.array(world_xyz) + rw.apply([0., 0., imu_z]) - transform.apply(lio_xyz)
    return position, transform.as_quat()

def stable_anchor(samples, tolerance):
    if len(samples) < 2:
        raise ValueError('insufficient calibration samples')
    positions = np.array([s[0] for s in samples])
    rotations = Rotation.from_quat([s[1] for s in samples])
    if np.max(np.linalg.norm(positions - positions[0], axis=1)) > tolerance:
        raise ValueError('alignment is not stable')
    if np.max((rotations[0].inv() * rotations).magnitude()) > .03:
        raise ValueError('alignment orientation is not stable')
    return positions.mean(axis=0), rotations.mean().as_quat()
