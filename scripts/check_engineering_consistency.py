#!/usr/bin/env python3
"""Fail-fast checks for boundaries that are easy to regress in formal packages."""
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'drone_ws' / 'src'
errors = []

for path in SRC.rglob('*.py'):
    if '__pycache__' in path.parts or 'test' in path.parts:
        continue
    text = path.read_text(encoding='utf-8')
    if 'sys.path.insert' in text:
        errors.append(f'{path.relative_to(ROOT)}: formal package must not inject sys.path')
    if re.search(r'(^|\n)\s*(from|import)\s+scripts\b', text):
        errors.append(f'{path.relative_to(ROOT)}: formal package imports scripts')

mission = SRC / 'sky_sentinel_mission' / 'sky_sentinel_mission' / 'inspection_mission_node.py'
mission_text = mission.read_text(encoding='utf-8')
if '/planning/pos_cmd' in mission_text and 'retired' not in mission_text:
    errors.append(f'{mission.relative_to(ROOT)}: Mission contains an active direct position-command path')

if errors:
    print('\n'.join(errors), file=sys.stderr)
    raise SystemExit(1)
print('engineering consistency checks passed')
