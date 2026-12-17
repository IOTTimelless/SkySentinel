#!/usr/bin/env python3
"""Export reusable standalone Gazebo model library from SkySentinel industrial asset builders."""
from pathlib import Path
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

from generate_assets import cabinet, gauge, valve

ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = ROOT / 'models'

CATALOG = [
    (
        'industrial_valve_normal',
        'Industrial Valve (Normal)',
        'Standalone industrial pipeline valve in normal state (no leak).',
        valve,
        {'id': 'V0', 'type': 'valve', 'position': [0.0, 0.0, 1.35], 'leak': False},
    ),
    (
        'industrial_valve_leak',
        'Industrial Valve (Leak Anomaly)',
        'Standalone industrial pipeline valve with simulated emissive leak markers.',
        valve,
        {'id': 'V1', 'type': 'valve', 'position': [0.0, 0.0, 1.35], 'leak': True},
    ),
    (
        'pressure_gauge_normal',
        'Pressure Gauge (Normal)',
        'Standalone industrial pressure gauge with needle in normal range (-45 deg / 3.33 MPa).',
        gauge,
        {'id': 'G0', 'type': 'gauge', 'position': [0.0, 0.0, 1.60], 'needle_degrees': -45},
    ),
    (
        'pressure_gauge_high',
        'Pressure Gauge (Over-Pressure Anomaly)',
        'Standalone industrial pressure gauge with needle in red/orange over-pressure zone (95 deg / 8.52 MPa).',
        gauge,
        {'id': 'G1', 'type': 'gauge', 'position': [0.0, 0.0, 1.60], 'needle_degrees': 95},
    ),
    (
        'electrical_cabinet_normal',
        'Electrical Cabinet (Normal)',
        'Standalone industrial electrical cabinet with closed door (0 deg) and green status beacon.',
        cabinet,
        {'id': 'C0', 'type': 'cabinet', 'position': [0.0, 0.0, 1.50], 'door_degrees': 0, 'red': False},
    ),
    (
        'electrical_cabinet_alarm',
        'Electrical Cabinet (Door Open & Red Alarm)',
        'Standalone industrial electrical cabinet with open door (65 deg) and red alarm beacon.',
        cabinet,
        {'id': 'C1', 'type': 'cabinet', 'position': [0.0, 0.0, 1.50], 'door_degrees': 65, 'red': True},
    ),
]


def _model_config_xml(display_name: str, description: str) -> str:
    return (
        '<?xml version="1.0"?>\n'
        '<model>\n'
        f'  <name>{escape(display_name)}</name>\n'
        '  <version>1.0</version>\n'
        '  <sdf version="1.6">model.sdf</sdf>\n'
        '  <author>\n'
        '    <name>SkySentinel Team</name>\n'
        '    <email>2750893695@qq.com</email>\n'
        '  </author>\n'
        f'  <description>{escape(description)}</description>\n'
        '</model>\n'
    )


def export_all(output_root: Path = MODELS_DIR) -> list[Path]:
    exported: list[Path] = []
    for folder_name, display_name, description, builder, spec in CATALOG:
        model_dir = output_root / folder_name
        meshes_dir = model_dir / 'meshes'
        meshes_dir.mkdir(parents=True, exist_ok=True)

        sdf = ET.Element('sdf', version='1.6')
        model = ET.SubElement(sdf, 'model', name=folder_name)
        ET.SubElement(model, 'static').text = 'true'
        link = ET.SubElement(model, 'link', name='body')
        builder(link, spec)
        ET.indent(sdf, space='  ')

        (model_dir / 'model.config').write_text(
            _model_config_xml(display_name, description), encoding='utf-8'
        )
        (model_dir / 'model.sdf').write_text(
            '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n',
            encoding='utf-8',
        )
        (meshes_dir / 'README.md').write_text(
            f'# Meshes for `{folder_name}`\n\n'
            'Place optional visual `.dae`/`.stl` meshes here while preserving simplified '
            'box/cylinder `<collision>` geometry in `model.sdf`.\n',
            encoding='utf-8',
        )
        exported.append(model_dir)
    return exported


def main() -> int:
    dirs = export_all()
    print(f'Exported {len(dirs)} standalone Gazebo industrial models into {MODELS_DIR}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
