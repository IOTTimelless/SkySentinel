import unittest

from scripts.skysentinel_runtime import manifest_required_service_names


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
