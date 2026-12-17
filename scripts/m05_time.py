"""Compatibility shim: canonical implementation lives in sky_sentinel_motion.core.dds_time."""
from sky_sentinel_motion.core.dds_time import dds_sample_us, epoch_sample_us

__all__ = ['epoch_sample_us', 'dds_sample_us']
