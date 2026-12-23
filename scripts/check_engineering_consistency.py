#!/usr/bin/env python3
"""Fail-fast checks for engineering boundaries, configs, safety gates, and documentation links."""
from __future__ import annotations

import json
from pathlib import Path
import re
import sys

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'drone_ws' / 'src'
errors: list[str] = []

# 1. Formal package boundary checks: no sys.path injection, no reverse imports of scripts/.
for path in sorted(SRC.rglob('*.py')):
    if '__pycache__' in path.parts or 'test' in path.parts:
        continue
    text = path.read_text(encoding='utf-8')
    if 'sys.path.insert' in text:
        errors.append(f'{path.relative_to(ROOT)}: formal package must not inject sys.path')
    if re.search(r'(^|\n)\s*(from|import)\s+scripts\b', text):
        errors.append(f'{path.relative_to(ROOT)}: formal package imports scripts')

# 2. Mission must not publish direct /planning/pos_cmd.
mission = SRC / 'sky_sentinel_mission' / 'sky_sentinel_mission' / 'ros_interface' / 'inspection_mission_node.py'
mission_text = mission.read_text(encoding='utf-8')
if '/planning/pos_cmd' in mission_text and 'retired' not in mission_text:
    errors.append(f'{mission.relative_to(ROOT)}: Mission contains an active direct position-command path')

# 3. Validate JSON & YAML config syntax and fail-closed safety defaults.
for cfg_root in (ROOT / 'config', SRC):
    for json_path in sorted(cfg_root.rglob('*.json')):
        if '__pycache__' in json_path.parts:
            continue
        try:
            data = json.loads(json_path.read_text(encoding='utf-8'))
        except Exception as exc:
            errors.append(f'{json_path.relative_to(ROOT)}: invalid JSON ({exc})')
            continue
        if isinstance(data, dict) and 'enable_real_control' in data and data['enable_real_control'] is not False:
            errors.append(f'{json_path.relative_to(ROOT)}: enable_real_control must remain false')

    if yaml is not None:
        for yaml_path in sorted(cfg_root.rglob('*.yaml')):
            if '__pycache__' in yaml_path.parts:
                continue
            try:
                data = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
            except Exception as exc:
                errors.append(f'{yaml_path.relative_to(ROOT)}: invalid YAML ({exc})')
                continue
            if isinstance(data, dict):
                # Recursively check enable_real_control is never enabled by default in repo configs.
                stack = [data]
                while stack:
                    cur = stack.pop()
                    for k, v in cur.items():
                        if k == 'enable_real_control' and v is True:
                            errors.append(f'{yaml_path.relative_to(ROOT)}: enable_real_control must remain false')
                        elif isinstance(v, dict):
                            stack.append(v)

# 4. Enforce internal layering rules: core/ must remain ROS2/platform-agnostic,
#    and sky_sentinel_perception must never reference Ground Truth.
CORE_FORBIDDEN_IMPORTS = (
    'rclpy',
    'px4_msgs',
    'gazebo_msgs',
    'sensor_msgs',
    'geometry_msgs',
    'std_msgs',
)
# Message types allowed only via lazy function-local import (e.g. Volume.layers()).
CORE_TOP_LEVEL_FORBIDDEN_IMPORTS = ('nav_msgs',)
for core_dir in sorted(SRC.glob('sky_sentinel_*/sky_sentinel_*/core')):
    for py_path in sorted(core_dir.rglob('*.py')):
        if '__pycache__' in py_path.parts:
            continue
        text = py_path.read_text(encoding='utf-8')
        for forbidden in CORE_FORBIDDEN_IMPORTS:
            if re.search(rf'(^|\n)\s*(from|import)\s+{forbidden}\b', text):
                errors.append(
                    f'{py_path.relative_to(ROOT)}: core/ layer must not import platform/ROS2 module {forbidden}'
                )
        for forbidden in CORE_TOP_LEVEL_FORBIDDEN_IMPORTS:
            if re.search(rf'(^|\n)(from|import)\s+{forbidden}\b', text):
                errors.append(
                    f'{py_path.relative_to(ROOT)}: core/ layer must not import ROS2 module {forbidden} at module level'
                )

perception_dir = SRC / 'sky_sentinel_perception' / 'sky_sentinel_perception'
for py_path in sorted(perception_dir.rglob('*.py')):
    if '__pycache__' in py_path.parts:
        continue
    text = py_path.read_text(encoding='utf-8')
    if '/sky_sentinel/gt/' in text or 'sky_sentinel_gt_plugin' in text:
        errors.append(f'{py_path.relative_to(ROOT)}: perception must never depend on Ground Truth')

# 5. Every formal ROS 2 package must have a README.md.
pkg_readmes = []
for pkg_xml in sorted(SRC.glob('*/package.xml')):
    pkg_readme = pkg_xml.parent / 'README.md'
    if not pkg_readme.is_file():
        errors.append(f'{pkg_xml.parent.relative_to(ROOT)}: missing package README.md')
    else:
        pkg_readmes.append(pkg_readme)

# 6. Validate relative Markdown links in README.md, AGENTS.md, docs/, and package READMEs.
link_re = re.compile(r'\[[^\]]+\]\(([^)]+)\)')
md_files = [ROOT / 'README.md', ROOT / 'AGENTS.md'] + sorted((ROOT / 'docs').rglob('*.md')) + pkg_readmes
for md in md_files:
    if not md.is_file():
        continue
    text = md.read_text(encoding='utf-8')
    # Strip fenced code blocks so code examples are not mistaken for markdown links.
    cleaned = re.sub(r'```.*?```', '', text, flags=re.S)
    for match in link_re.finditer(cleaned):
        target = match.group(1).strip()
        if not target or target.startswith(('http://', 'https://', 'mailto:', '#')):
            continue
        rel_part = target.split('#', 1)[0]
        if not rel_part:
            continue
        resolved = (md.parent / rel_part).resolve()
        if not resolved.exists():
            errors.append(f'{md.relative_to(ROOT)}: broken relative link -> {target}')

if errors:
    print('\n'.join(errors), file=sys.stderr)
    raise SystemExit(1)
print('engineering consistency checks passed')
