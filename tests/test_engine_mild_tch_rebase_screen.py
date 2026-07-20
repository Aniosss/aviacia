from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_rebase_k01_screen_v1.json"


class EngineMildTchRebaseScreenTests(unittest.TestCase):
    def test_rebase_keeps_tch_baseline_and_changes_only_allowed_k_coordinates(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertTrue(contract["requires_strict_tz"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])

        overrides = payload["profiles"][0]["overrides"]
        self.assertEqual(overrides["threshold_crossing_height_m"], 16.75)
        self.assertEqual(overrides["geometric_profile_ils_blend"], 0.5)
        self.assertEqual(overrides["geometric_profile_ils_final_blend_start_distance_m"], 4000.0)
        self.assertEqual(overrides["geometric_profile_ils_final_blend_full_distance_m"], 1500.0)
        self.assertEqual(overrides["localizer_intercept_deg_per_dot"], 7.11967042997618)
        self.assertEqual(overrides["pid.speed.kp"], 0.019086553172399143)


if __name__ == "__main__":
    unittest.main()
