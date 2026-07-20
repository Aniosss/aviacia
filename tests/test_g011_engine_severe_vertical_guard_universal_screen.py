"""Contract for the diagnostic severe-engine vertical guard screen."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_severe_vertical_guard_universal_screen_v1.json"
BASE = "config/pid_profiles/g011_library_v1/engine_asymmetry_severe_k04_smooth_guard.json"
GUARD_KEYS = {
    "final_above_profile_guard_distance_m",
    "final_above_profile_guard_error_m",
    "final_above_profile_target_vs_mps",
    "final_above_profile_guard_blend_width_m",
}


class G011EngineSevereVerticalGuardUniversalScreenTests(unittest.TestCase):
    def test_screen_is_bounded_universal_and_diagnostic_only(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        selection = payload["selection_contract"]

        self.assertTrue(selection["diagnostic_only"])
        self.assertFalse(selection["training_label_allowed"])
        self.assertFalse(selection["library_promotion_allowed"])
        self.assertTrue(selection["per_scenario_pid_forbidden"])
        self.assertTrue(selection["requires_both_engine_sides_offline"])
        self.assertEqual(
            [profile["name"] for profile in payload["profiles"]],
            ["severe_guard_control", "severe_guard_early_smooth", "severe_guard_early_deeper"],
        )
        for profile in payload["profiles"]:
            self.assertEqual(profile["base_config"], BASE)
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(set(profile["overrides"]).issubset(GUARD_KEYS))

    def test_guard_variants_are_smooth_and_bounded(self) -> None:
        profiles = {
            profile["name"]: profile["overrides"]
            for profile in json.loads(MANIFEST.read_text(encoding="utf-8"))["profiles"]
        }
        early_smooth = profiles["severe_guard_early_smooth"]
        early_deeper = profiles["severe_guard_early_deeper"]

        self.assertGreater(early_smooth["final_above_profile_guard_blend_width_m"], 0.0)
        self.assertGreater(early_deeper["final_above_profile_guard_blend_width_m"], 0.0)
        self.assertLessEqual(early_smooth["final_above_profile_target_vs_mps"], -4.9)
        self.assertGreaterEqual(early_deeper["final_above_profile_target_vs_mps"], -5.0)
        self.assertGreater(early_smooth["final_above_profile_guard_distance_m"], early_deeper["final_above_profile_guard_distance_m"])


if __name__ == "__main__":
    unittest.main()
