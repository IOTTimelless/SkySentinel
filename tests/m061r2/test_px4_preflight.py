import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'm061r2'))

from px4_preflight import (
    evaluate_preflight,
    parse_px4_param_show,
    parse_px4_ver_all,
)


class Px4PreflightTests(unittest.TestCase):
    def _base_policy(self):
        return {
            'enable_real_control': True,
            'expected_binary': {
                'sha256': 'abc123',
                'git_commit': '1dacb4cdef2d7145754fc788fa8dc482eed74b40',
            },
            'required_safety_parameters': {
                'COM_OF_LOSS_T': 1.0,
                'COM_OBL_RC_ACT': 4,
            },
        }

    def _base_binary(self):
        return {
            'exists': True,
            'sha256': 'abc123',
            'git_commit': '1dacb4cdef2d7145754fc788fa8dc482eed74b40',
            'git_tag': 'v1.14.3-dirty',
        }

    def _base_runtime(self):
        return {'PX4 git-hash': '1dacb4cdef2d7145754fc788fa8dc482eed74b40'}

    def test_policy_file_keeps_real_control_disabled_and_no_auto_write(self):
        policy = json.loads((ROOT / 'drone_ws/src/sky_sentinel_motion/config/px4_safety_policy.json').read_text())
        self.assertFalse(policy['enable_real_control'])
        self.assertFalse(policy['auto_write_px4_parameters'])
        self.assertTrue(all(v is None for v in policy['required_safety_parameters'].values()))

    def test_tag_alone_without_sha256_or_commit_blocks_real_control(self):
        verdict = evaluate_preflight(
            self._base_policy(),
            {'exists': True, 'git_tag': 'v1.14.3-dirty'},
            self._base_runtime(),
            {'COM_OF_LOSS_T': 1.0, 'COM_OBL_RC_ACT': 4},
        )
        self.assertFalse(verdict.allow_real_control)
        self.assertFalse(verdict.binary_verified)

    def test_unknown_or_unapproved_param_blocks_real_control(self):
        # Unknown/unreadable param (None)
        verdict = evaluate_preflight(
            self._base_policy(),
            self._base_binary(),
            self._base_runtime(),
            {'COM_OF_LOSS_T': 1.0, 'COM_OBL_RC_ACT': None},
        )
        self.assertFalse(verdict.allow_real_control)
        self.assertFalse(verdict.parameters_verified)

        # Unapproved (null) policy value
        pol = self._base_policy()
        pol['required_safety_parameters']['COM_OBL_RC_ACT'] = None
        verdict2 = evaluate_preflight(
            pol,
            self._base_binary(),
            self._base_runtime(),
            {'COM_OF_LOSS_T': 1.0, 'COM_OBL_RC_ACT': 0},
        )
        self.assertFalse(verdict2.allow_real_control)
        self.assertFalse(verdict2.parameters_verified)

    def test_enable_real_control_false_always_blocks(self):
        pol = self._base_policy()
        pol['enable_real_control'] = False
        verdict = evaluate_preflight(
            pol,
            self._base_binary(),
            self._base_runtime(),
            {'COM_OF_LOSS_T': 1.0, 'COM_OBL_RC_ACT': 4},
        )
        self.assertFalse(verdict.allow_real_control)
        self.assertTrue(verdict.binary_verified)
        self.assertTrue(verdict.runtime_version_verified)
        self.assertTrue(verdict.parameters_verified)

    def test_fully_verified_and_approved_passes(self):
        verdict = evaluate_preflight(
            self._base_policy(),
            self._base_binary(),
            self._base_runtime(),
            {'COM_OF_LOSS_T': 1.0, 'COM_OBL_RC_ACT': 4},
        )
        self.assertTrue(verdict.allow_real_control)
        self.assertEqual(verdict.blocking_reasons, [])

    def test_parsers(self):
        ver = parse_px4_ver_all('HW arch: PX4_SITL\nFW git-hash: 1dacb4cdef2d7145\nFW version: 1.14.3 0\n')
        self.assertEqual(ver['FW git-hash'], '1dacb4cdef2d7145')
        params = parse_px4_param_show('+   COM_OF_LOSS_T [225,356] : 1.0000\n  COM_OBL_RC_ACT [223,354] : 0\n')
        self.assertEqual(params['COM_OF_LOSS_T'], 1.0)
        self.assertEqual(params['COM_OBL_RC_ACT'], 0)


if __name__ == '__main__':
    unittest.main()
