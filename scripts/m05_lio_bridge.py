#!/usr/bin/env python3
"""Compatibility launcher: canonical implementation lives in sky_sentinel_motion.lio_px4_bridge_node."""
from sky_sentinel_motion.lio_px4_bridge_node import SimBridge, main

__all__ = ['SimBridge', 'main']

if __name__ == '__main__':
    main()
