"""Contract for the diagnostic-only smooth high-engine vertical guard screen."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_final_vertical_smooth_guard_screen_v2.json"


class G011EngineFinalSmoothGuardManifestTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_changes_only_vertical_guard_schedule(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(profile["base_config"], "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_04.json")
        self.assertGreater(overrides["final_above_profile_guard_blend_width_m"], 0.0)
        self.assertGreater(overrides["final_above_profile_guard_distance_m"], 0.0)
        self.assertGreater(overrides["final_above_profile_guard_error_m"], 0.0)
        self.assertLess(overrides["final_above_profile_target_vs_mps"], 0.0)


if __name__ == "__main__":
    unittest.main()
