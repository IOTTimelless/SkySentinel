"""Compatibility shim: canonical implementation lives in sky_sentinel_mapping.core.geometry."""
from sky_sentinel_mapping.core.geometry import (
    aabb,
    audit,
    compose,
    gap,
    geometry_half,
    main,
    pose,
    vehicle_radius,
)

__all__ = [
    "aabb",
    "audit",
    "compose",
    "gap",
    "geometry_half",
    "main",
    "pose",
    "vehicle_radius",
]

if __name__ == "__main__":
    main()
