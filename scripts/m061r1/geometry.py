"""Compatibility shim: canonical implementation lives in sky_sentinel_mapping.geometry."""
from sky_sentinel_mapping.geometry import (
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
