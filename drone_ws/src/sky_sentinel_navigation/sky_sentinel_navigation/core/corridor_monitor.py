"""Detect new obstacle returns inside the remaining swept corridor without spawn metadata."""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree


def detect_corridor_obstruction(
    points: np.ndarray,
    path,
    radius: float,
    *,
    lookahead_m: float = 2.4,
    sample_step_m: float = 0.05,
    corridor_margin_m: float = 0.03,
    min_cluster_points: int = 3,
    cluster_radius_m: float = 0.6,
):
    """Return median cluster xyz if >= min_cluster_points intrude into remaining swept corridor."""
    if len(path) < 2:
        return None
    start = np.asarray(path[0], dtype=float)
    nearby = points[np.linalg.norm(points - start, axis=1) < lookahead_m]
    if len(nearby) < min_cluster_points:
        return None
    samples = []
    for a, b in zip(path, path[1:]):
        steps = 1 + max(1, int(np.ceil(np.linalg.norm(np.subtract(a, b)) / sample_step_m)))
        samples.extend(np.linspace(a, b, steps))
    bound = radius + corridor_margin_m
    hits = nearby[cKDTree(samples).query(nearby, distance_upper_bound=bound)[0] < bound]
    if len(hits) < min_cluster_points:
        return None
    pivot = hits[np.linalg.norm(hits - start, axis=1).argmin()]
    cluster = hits[np.linalg.norm(hits - pivot, axis=1) < cluster_radius_m]
    if len(cluster) < min_cluster_points:
        return None
    return np.median(cluster, axis=0)


obstruction = detect_corridor_obstruction
