from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_mild_crosswind_final_highpath_guard_screen_v25.json"


class EngineMildCrosswindFinalHighpathGuardV25Tests(unittest.TestCase):
    def test_candidate_is_a_bounded_terminal_guard_only(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["pid_gain_change_allowed"])

        candidate = {profile["name"]: profile for profile in payload["profiles"]}["engine_mild_crosswind_v25_final_highpath_guard"]
        self.assertEqual(
            candidate["overrides"],
            {
                "final_above_profile_guard_distance_m": 1200.0,
                "final_above_profile_guard_error_m": 6.0,
                "final_above_profile_target_vs_mps": -5.5,
                "final_above_profile_guard_blend_width_m": 8.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
