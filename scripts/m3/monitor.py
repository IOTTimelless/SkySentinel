"""Compatibility shim: canonical implementation lives in sky_sentinel_navigation.core.corridor_monitor."""
from sky_sentinel_navigation.core.corridor_monitor import (
    detect_corridor_obstruction,
    obstruction,
)

__all__ = ['detect_corridor_obstruction', 'obstruction']
