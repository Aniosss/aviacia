from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCREEN = ROOT / "config/pid_profiles/g011_headwind_vertical_damped_recovery_screen_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class HeadwindVerticalDampedRecoveryScreenTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_frozen_base_isolated(self) -> None:
        payload = json.loads(SCREEN.read_text(encoding="utf-8"))

        self.assertEqual(payload["schema_version"], 1)
        self.assertEqual(payload["base_profile"], "headwind_vertical_damped_recovery_045")
        self.assertEqual(len(payload["profiles"]), 1)
        profile = payload["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], FROZEN)

    def test_recovery_is_narrow_and_bounded(self) -> None:
        payload = json.loads(SCREEN.read_text(encoding="utf-8"))
        overrides = payload["profiles"][0]["overrides"]

        self.assertEqual(overrides["above_profile_capture_distance_m"], 9000.0)
        self.assertEqual(overrides["above_profile_capture_error_m"], 15.0)
        self.assertTrue(overrides["intercept_capture_high_path_recovery_enabled"])
        self.assertTrue(overrides["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertEqual(overrides["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.45)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.25)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_oversink_limit_mps"], 5.0)
        self.assertNotIn("speed_target_mps", overrides)
        self.assertNotIn("geometric_profile_ils_blend", overrides)
        self.assertNotIn("roll_heading_gain", overrides)


if __name__ == "__main__":
    unittest.main()
