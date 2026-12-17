"""Tests for SkySentinel robot URDF/Xacro description and standalone industrial model library."""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

ROOT = Path(__file__).resolve().parents[2]
DESC = ROOT / 'drone_ws/src/sky_sentinel_description'
WORLD_PKG = ROOT / 'drone_ws/src/sky_sentinel_world'


def test_iris_mid360_urdf_matches_sensor_extrinsics():
    extrinsics = yaml.safe_load((DESC / 'config/sensor_extrinsics.yaml').read_text(encoding='utf-8'))
    urdf_root = ET.parse(DESC / 'urdf/iris_mid360.urdf').getroot()
    assert urdf_root.attrib['name'] == extrinsics['robot_name']

    joints = {}
    for joint in urdf_root.findall('joint'):
        child = joint.find('child').attrib['link']
        parent = joint.find('parent').attrib['link']
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.attrib.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in origin.attrib.get('rpy', '0 0 0').split()]
        joints[child] = (parent, xyz, rpy)

    for frame_name, spec in extrinsics['frames'].items():
        assert frame_name in joints, f'Missing joint for {frame_name}'
        parent, xyz, rpy = joints[frame_name]
        assert parent == spec['parent']
        for got, exp in zip(xyz, spec['xyz']):
            assert abs(got - exp) < 1e-6
        for got, exp in zip(rpy, spec['rpy']):
            assert abs(got - exp) < 1e-6


def test_iris_mid360_xacro_is_well_formed():
    root = ET.parse(DESC / 'urdf/iris_mid360.urdf.xacro').getroot()
    assert root.attrib['name'] == 'iris_mid360'


def test_standalone_industrial_model_library_structure():
    expected_models = [
        'industrial_valve_normal',
        'industrial_valve_leak',
        'pressure_gauge_normal',
        'pressure_gauge_high',
        'electrical_cabinet_normal',
        'electrical_cabinet_alarm',
    ]
    models_root = WORLD_PKG / 'models'
    for name in expected_models:
        mdir = models_root / name
        cfg = mdir / 'model.config'
        sdf = mdir / 'model.sdf'
        assert cfg.is_file(), f'Missing {cfg}'
        assert sdf.is_file(), f'Missing {sdf}'
        assert (mdir / 'meshes/README.md').is_file()

        cfg_root = ET.parse(cfg).getroot()
        assert cfg_root.findtext('sdf') == 'model.sdf'

        sdf_text = sdf.read_text(encoding='utf-8')
        assert '/home/' not in sdf_text and '/data/' not in sdf_text
        sdf_root = ET.parse(sdf).getroot()
        model = sdf_root.find('model')
        assert model is not None and model.attrib['name'] == name
        visuals = model.findall('./link/visual')
        collisions = model.findall('./link/collision')
        assert len(visuals) >= 5
        assert len(collisions) >= 1


def test_material_library_exists_and_nonempty():
    mat = WORLD_PKG / 'materials/scripts/sky_sentinel_industrial.material'
    text = mat.read_text(encoding='utf-8')
    for token in (
        'material SkySentinel/DarkMetal',
        'material SkySentinel/WarningOrange',
        'material SkySentinel/IndicatorRedOn',
        'material SkySentinel/LeakBlueEmissive',
    ):
        assert token in text
