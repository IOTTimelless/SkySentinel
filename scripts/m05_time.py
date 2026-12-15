"""Translate sample age in simulation time into DDS companion clock time."""
def epoch_sample_us(sample_us, sim_now_us, wall_now_us):
    age = sim_now_us - sample_us
    if sim_now_us <= 0 or sample_us <= 0 or age < 0 or age > 1_000_000:
        raise ValueError('invalid, future, or stale simulation timestamp')
    return wall_now_us - age

def dds_sample_us(sample_us, sim_now_us, monotonic_now_us, estimated_offset_us, sync_sim_us, sync_monotonic_us):
    """Invert PX4's DDS time offset, extrapolating between sync samples."""
    age = sim_now_us - sample_us
    elapsed = monotonic_now_us - sync_monotonic_us
    if sample_us <= 0 or sim_now_us <= 0 or age < 0 or age > 1_000_000 or elapsed < 0 or elapsed > 3_000_000 or sync_sim_us <= 0 or sim_now_us < sync_sim_us:
        raise ValueError('stale, future, or uninitialized simulation or synchronization')
    offset_now = estimated_offset_us + (sim_now_us - sync_sim_us) - elapsed
    return sample_us - offset_now
