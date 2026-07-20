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
    / "reduced_crosswind_terminal_geometry_guard_screen_v1.json"
)


class ReducedCrosswindTerminalGeometryGuardScreenTests(unittest.TestCase):
    def test_screen_changes_only_the_prechecked_bounded_geometry_guard(self) -> None:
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
                "final_above_profile_guard_distance_m": 1200.0,
                "final_above_profile_guard_error_m": 10.0,
                "final_above_profile_target_vs_mps": -5.2,
                "final_above_profile_guard_blend_width_m": 20.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
