#!/usr/bin/env python3
"""SkySentinel PX4 binary verification and read-only runtime safety preflight.

Rules:
- NEVER writes or modifies any PX4 parameter.
- NEVER arms, takes off, enters Offboard, or publishes control setpoints.
- Fail-closed: any unverified binary, unreadable/unknown parameter, or
  unapproved (null) safety parameter MUST block real control.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
import re
import subprocess


@dataclass
class PreflightVerdict:
    allow_real_control: bool
    enable_real_control_config: bool
    binary_verified: bool
    runtime_version_verified: bool
    parameters_verified: bool
    blocking_reasons: list[str] = field(default_factory=list)
    binary_info: dict = field(default_factory=dict)
    runtime_version: dict = field(default_factory=dict)
    observed_parameters: dict = field(default_factory=dict)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def parse_build_git_version_h(header_path: Path) -> dict[str, str]:
    info: dict[str, str] = {}
    if not header_path.is_file():
        return info
    text = header_path.read_text(encoding='utf-8', errors='replace')
    for key in ('PX4_GIT_VERSION_STR', 'PX4_GIT_TAG_STR', 'MAVLINK_LIB_GIT_VERSION_STR'):
        m = re.search(rf'#define\s+{key}\s+"([^"]*)"', text)
        if m:
            info[key] = m.group(1)
    return info


def parse_px4_ver_all(output: str) -> dict[str, str]:
    parsed: dict[str, str] = {}
    for line in output.splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            parsed[k.strip()] = v.strip()
    return parsed


def parse_px4_param_show(output: str) -> dict[str, float | int]:
    """Parse read-only `px4-param show <NAME>` output into numeric values."""
    params: dict[str, float | int] = {}
    # Example line: "+   COM_OF_LOSS_T [225,356] : 1.0000" or "  COM_OBL_RC_ACT [223,354] : 0"
    pattern = re.compile(r'([A-Z0-9_]+)\s+\[\d+,\d+\]\s*:\s*([-+]?\d+(?:\.\d+)?)')
    for line in output.splitlines():
        m = pattern.search(line)
        if not m:
            continue
        name, raw = m.group(1), m.group(2)
        params[name] = float(raw) if '.' in raw else int(raw)
    return params


def query_px4_command(px4_bin_dir: Path, module_cmd: str, args: list[str], cwd: Path | None = None, timeout: float = 5.0) -> str:
    cmd = [str(px4_bin_dir / module_cmd), *args]
    res = subprocess.run(
        cmd,
        cwd=str(cwd) if cwd else None,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout,
        check=True,
    )
    return res.stdout


def evaluate_preflight(
    policy: dict,
    binary_info: dict,
    runtime_version: dict | None,
    observed_params: dict[str, float | int | None],
) -> PreflightVerdict:
    """Pure fail-closed safety preflight evaluator (never writes PX4 params)."""
    reasons: list[str] = []
    enable_cfg = bool(policy.get('enable_real_control', False))
    if not enable_cfg:
        reasons.append('enable_real_control is false in SkySentinel policy')

    expected_bin = policy.get('expected_binary', {})
    bin_ok = True
    if not binary_info.get('exists', False):
        bin_ok = False
        reasons.append('PX4 binary missing')
    if expected_bin.get('sha256') and binary_info.get('sha256') != expected_bin['sha256']:
        bin_ok = False
        reasons.append(
            f"PX4 binary SHA256 mismatch: got {binary_info.get('sha256')}, expected {expected_bin['sha256']}"
        )
    if expected_bin.get('git_commit') and binary_info.get('git_commit') != expected_bin['git_commit']:
        bin_ok = False
        reasons.append(
            f"PX4 git commit mismatch: got {binary_info.get('git_commit')}, expected {expected_bin['git_commit']}"
        )

    # Reject relying solely on 'v1.14.3-dirty' tag without commit + SHA256 proof.
    if not binary_info.get('sha256') or not binary_info.get('git_commit'):
        bin_ok = False
        reasons.append('binary version requires both SHA256 and full git commit, not tag string alone')

    rt_ok = False
    if runtime_version:
        fw_git = runtime_version.get('PX4 git-hash') or runtime_version.get('FW git-hash', '')
        expected_commit = expected_bin.get('git_commit', '')
        if expected_commit and fw_git and expected_commit.startswith(fw_git):
            rt_ok = True
        else:
            reasons.append(f'runtime PX4 ver git-hash {fw_git!r} does not match expected commit {expected_commit!r}')
    else:
        reasons.append('runtime PX4 version (px4-ver all) not verified')

    required_params: dict = policy.get('required_safety_parameters', {})
    params_ok = True
    if not required_params:
        params_ok = False
        reasons.append('no required_safety_parameters defined in policy')

    for name, expected_val in required_params.items():
        if name not in observed_params or observed_params[name] is None:
            params_ok = False
            reasons.append(f'required safety parameter {name} is unreadable or unknown')
            continue
        if expected_val is None:
            params_ok = False
            reasons.append(f'safety parameter {name} has unapproved (null) policy value; real control blocked')
            continue
        actual = observed_params[name]
        if isinstance(expected_val, (int, float)):
            if abs(float(actual) - float(expected_val)) > 1e-6:
                params_ok = False
                reasons.append(f'safety parameter {name}={actual} does not match approved value {expected_val}')
        elif actual != expected_val:
            params_ok = False
            reasons.append(f'safety parameter {name}={actual!r} does not match approved value {expected_val!r}')

    allow = enable_cfg and bin_ok and rt_ok and params_ok and len(reasons) == 0
    return PreflightVerdict(
        allow_real_control=allow,
        enable_real_control_config=enable_cfg,
        binary_verified=bin_ok,
        runtime_version_verified=rt_ok,
        parameters_verified=params_ok,
        blocking_reasons=reasons,
        binary_info=binary_info,
        runtime_version=runtime_version or {},
        observed_parameters=observed_params,
    )


def inspect_local_px4(px4_root: Path) -> dict:
    build_dir = px4_root / 'build/px4_sitl_default'
    bin_path = build_dir / 'bin/px4'
    header_info = parse_build_git_version_h(build_dir / 'src/lib/version/build_git_version.h')
    info = {
        'binary_path': str(bin_path),
        'exists': bin_path.is_file(),
        'build_config': 'px4_sitl_default',
        'sha256': sha256_file(bin_path) if bin_path.is_file() else None,
        'git_commit': header_info.get('PX4_GIT_VERSION_STR'),
        'git_tag': header_info.get('PX4_GIT_TAG_STR'),
        'mavlink_git_commit': header_info.get('MAVLINK_LIB_GIT_VERSION_STR'),
    }
    return info


def run_live_preflight(policy_path: Path, px4_root: Path, px4_workdir: Path | None = None) -> PreflightVerdict:
    policy = json.loads(policy_path.read_text(encoding='utf-8'))
    binary_info = inspect_local_px4(px4_root)
    px4_bin_dir = px4_root / 'build/px4_sitl_default/bin'

    runtime_ver: dict[str, str] = {}
    observed: dict[str, float | int | None] = {}
    if px4_workdir and px4_workdir.is_dir():
        try:
            ver_out = query_px4_command(px4_bin_dir, 'px4-ver', ['all'], cwd=px4_workdir)
            runtime_ver = parse_px4_ver_all(ver_out)
        except (OSError, subprocess.SubprocessError):
            runtime_ver = {}

        for name in policy.get('required_safety_parameters', {}):
            try:
                out = query_px4_command(px4_bin_dir, 'px4-param', ['show', name], cwd=px4_workdir)
                parsed = parse_px4_param_show(out)
                observed[name] = parsed.get(name)
            except (OSError, subprocess.SubprocessError):
                observed[name] = None

    return evaluate_preflight(policy, binary_info, runtime_ver or None, observed)


def main() -> None:
    from sky_sentinel_motion.common import UNDERLAY_ROOT, get_motion_config_dir

    parser = argparse.ArgumentParser()
    parser.add_argument('--policy', default=str(get_motion_config_dir() / 'px4_safety_policy.json'))
    parser.add_argument('--px4-root', default=str(UNDERLAY_ROOT / 'PX4-Autopilot'))
    parser.add_argument('--px4-workdir', default=None, help='Running PX4 SITL instance working directory')
    args = parser.parse_args()

    verdict = run_live_preflight(
        Path(args.policy),
        Path(args.px4_root),
        Path(args.px4_workdir) if args.px4_workdir else None,
    )
    print(json.dumps(verdict.__dict__, indent=2))


if __name__ == '__main__':
    main()
