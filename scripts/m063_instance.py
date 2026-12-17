"""Compatibility shim: canonical implementation lives in sky_sentinel_motion.backends.px4_sitl.instance."""
from sky_sentinel_motion.backends.px4_sitl.instance import (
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
