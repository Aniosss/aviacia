from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = ROOT / "config" / "pid_profiles" / "g011_stabilizer_shared_capture_damping_screen_v2.json"
BASE_CONFIG_PATH = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


class StabilizerSharedCaptureDampingScreenTests(unittest.TestCase):
    def test_screen_is_shared_diagnostic_and_only_changes_vertical_capture(self) -> None:
        manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
        self.assertEqual(manifest["selection_contract"]["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(manifest["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertLessEqual(manifest["selection_contract"]["tunable_pid_parameter_count"], 12)
        self.assertEqual(len(manifest["required_training_scenarios"]), 3)
        self.assertEqual(manifest["selection_artifact"], "scripts/select_shared_pid_profile.py")

        profiles = {profile["name"]: profile for profile in manifest["profiles"]}
        damped = profiles["k04_intercept_soft_damped"]["overrides"]
        guarded = profiles["k04_intercept_soft_damped_oversink_guard"]["overrides"]
        self.assertTrue(damped["intercept_vertical_damping_enabled"])
        self.assertLess(damped["altitude_hold_kp"], 0.015)
        self.assertLess(damped["altitude_hold_vs_gain"], 0.12)
        self.assertEqual(guarded["altitude_hold_kp"], damped["altitude_hold_kp"])
        self.assertEqual(guarded["altitude_hold_vs_gain"], damped["altitude_hold_vs_gain"])
        self.assertTrue(guarded["intercept_geometric_oversink_guard_enabled"])
        self.assertEqual(guarded["intercept_geometric_oversink_guard_max_descent_mps"], 5.0)
        self.assertNotIn("roll_heading_gain", damped)
        self.assertNotIn("speed_target_mps", damped)

    def test_runner_materializes_the_expected_shared_damping_values(self) -> None:
        profiles = _load_profiles(MANIFEST_PATH)
        base_config = json.loads(BASE_CONFIG_PATH.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, {}, Path(tmp))
            result = {
                profile["name"]: json.loads(profile["config"].read_text(encoding="utf-8"))
                for profile in materialized
            }
        self.assertEqual(result["k04_current_reference"], base_config)
        self.assertEqual(result["k04_intercept_soft_damped"]["altitude_hold_kp"], 0.01)
        self.assertEqual(result["k04_intercept_soft_damped"]["pitch_rate_damping_gain"], 0.42)
        self.assertTrue(result["k04_intercept_soft_damped_oversink_guard"]["intercept_geometric_oversink_guard_enabled"])


if __name__ == "__main__":
    unittest.main()
