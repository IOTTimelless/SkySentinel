#!/usr/bin/env python3
"""Compatibility launcher: canonical implementation lives in sky_sentinel_mapping.ros_interface.world_anchor_node."""
from sky_sentinel_mapping.ros_interface.world_anchor_node import WorldAnchor, _stamp_ns, main

__all__ = ["WorldAnchor", "_stamp_ns", "main"]

if __name__ == "__main__":
    main()
