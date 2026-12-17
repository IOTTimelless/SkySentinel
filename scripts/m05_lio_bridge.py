#!/usr/bin/env python3
"""Compatibility launcher: canonical implementation lives in sky_sentinel_motion.backends.px4_sitl.lio_px4_bridge."""
from sky_sentinel_motion.backends.px4_sitl.lio_px4_bridge import SimBridge, main

__all__ = ['SimBridge', 'main']

if __name__ == '__main__':
    main()
