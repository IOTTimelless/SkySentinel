"""Bounded horizontal dogleg local recovery after a stalled APF rollout."""
from __future__ import annotations

import numpy as np


def recover(volume, position, goal, radius: float = 2.4):
    """Search bounded symmetric horizontal dogleg detours certified by Volume.segment()."""
    p, g = np.asarray(position, float), np.asarray(goal, float)
    displacement = g - p
    length = float(np.linalg.norm(displacement[:2]))
    if length < 0.01 or float(np.linalg.norm(displacement)) > 2.0 * radius:
        return None
    # A stall between opposing walls may still have a clear straight corridor.
    if volume.segment(p, g) > 0:
        return [p.tolist(), g.tolist()]

    lateral = np.array([-displacement[1], displacement[0], 0.0]) / length
    candidates = []
    for width in (0.6, 0.9, 1.2, 1.5):
        for side in (-1, 1):
            shift = lateral * side * width
            route = [p, p + shift, (p + g) / 2.0 + shift, g + shift, g]
            if any(np.linalg.norm(q - (p + g) / 2.0) > radius for q in route):
                continue
            clearance = min(volume.segment(a, b) for a, b in zip(route, route[1:]))
            if clearance > 0:
                candidates.append((width, -clearance, [q.tolist() for q in route]))
    return min(candidates)[2] if candidates else None
