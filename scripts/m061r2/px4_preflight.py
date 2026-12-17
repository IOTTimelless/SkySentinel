"""Compatibility shim: canonical implementation lives in sky_sentinel_motion.backends.px4_sitl.preflight."""
from sky_sentinel_motion.backends.px4_sitl.preflight import (
    PreflightVerdict,
    evaluate_preflight,
    inspect_local_px4,
    main,
    parse_build_git_version_h,
    parse_px4_param_show,
    parse_px4_ver_all,
    query_px4_command,
    run_live_preflight,
    sha256_file,
)

__all__ = [
    'PreflightVerdict',
    'sha256_file',
    'parse_build_git_version_h',
    'parse_px4_ver_all',
    'parse_px4_param_show',
    'query_px4_command',
    'evaluate_preflight',
    'inspect_local_px4',
    'run_live_preflight',
    'main',
]

if __name__ == '__main__':
    main()
