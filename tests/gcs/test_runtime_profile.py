import importlib.util
import pathlib
import unittest

_runtime_path = pathlib.Path(__file__).parents[2] / "scripts" / "skysentinel_runtime.py"
_runtime_spec = importlib.util.spec_from_file_location("skysentinel_runtime", _runtime_path)
_runtime = importlib.util.module_from_spec(_runtime_spec)
assert _runtime_spec and _runtime_spec.loader
_runtime_spec.loader.exec_module(_runtime)
manifest_required_service_names = _runtime.manifest_required_service_names
runtime_environment = _runtime.runtime_environment
writable_directory_probe = _runtime.writable_directory_probe


class RuntimeProfileTests(unittest.TestCase):
    def test_legacy_mission_manifest_gets_profile_service_gate(self):
        names = manifest_required_service_names({'profile': 'zone_c_inspection'})
        self.assertEqual(names, ('motion_command', 'execute_path', 'plan_route', 'mission_trigger', 'inspect_device'))

    def test_legacy_exploration_manifest_gets_profile_service_gate(self):
        names = manifest_required_service_names({'profile': 'zone_a_exploration'})
        self.assertEqual(names, ('motion_command', 'execute_path', 'plan_route', 'exploration_command'))

    def test_current_manifest_values_take_precedence(self):
        names = manifest_required_service_names({'profile': 'zone_c_inspection', 'required_services': ('motion_command',)})
        self.assertEqual(names, ('motion_command',))

    def test_runtime_environment_uses_profile_owned_archive_and_evidence_dirs(self):
        root = pathlib.Path('/tmp/skysentinel-runtime-profile-test')
        profile = {
            'archive_dir': 'archive',
            'evidence_dir': 'evidence',
            'ros_domain_id': 214,
            'gazebo_master_uri': 'http://127.0.0.1:11621',
            'gcs_port': 8811,
        }
        env = runtime_environment(root, profile, root / 'run')
        self.assertEqual(env['GCS_ARCHIVE_DIR'], str((root / 'archive').resolve()))
        self.assertEqual(env['GCS_EVIDENCE_DIR'], str((root / 'evidence').resolve()))
        self.assertTrue((root / 'archive').is_dir())
        self.assertTrue((root / 'evidence').is_dir())

    def test_writable_directory_probe_rejects_regular_file(self):
        root = pathlib.Path('/tmp/skysentinel-runtime-profile-file-test')
        root.mkdir(parents=True, exist_ok=True)
        target = root / 'archive'
        target.write_text('occupied')
        self.assertIn('not a directory', writable_directory_probe(target))

    def test_writable_directory_probe_uses_real_write(self):
        root = pathlib.Path('/tmp/skysentinel-runtime-profile-write-test')
        root.mkdir(parents=True, exist_ok=True)
        self.assertIsNone(writable_directory_probe(root))
