from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "reduced_crosswind_early_ils_handoff_screen_v1.json"
)


class ReducedCrosswindEarlyIlsHandoffScreenTests(unittest.TestCase):
    def test_screen_changes_only_the_predeclared_ils_handoff_timing(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["pid_gain_change_allowed"])

        profile = payload["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["overrides"],
            {
                "geometric_profile_ils_final_blend_start_distance_m": 6000.0,
                "geometric_profile_ils_final_blend_full_distance_m": 3000.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
