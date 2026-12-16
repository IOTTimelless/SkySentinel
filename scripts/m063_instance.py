"""Compatibility shim: canonical implementation lives in sky_sentinel_motion.sitl_instance."""
from sky_sentinel_motion.sitl_instance import (
    BASE,
    BIN,
    Instance,
    PX4,
    ROOT,
    TRAJ,
    connections,
    digest,
    fields,
    require,
    sockets,
)

__all__ = [
    'ROOT',
    'PX4',
    'BIN',
    'BASE',
    'TRAJ',
    'require',
    'digest',
    'sockets',
    'connections',
    'fields',
    'Instance',
]
