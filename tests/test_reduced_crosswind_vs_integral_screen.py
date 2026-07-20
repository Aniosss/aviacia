from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "reduced_crosswind_vs_integral_screen_v1.json"
)


class ReducedCrosswindVsIntegralScreenTests(unittest.TestCase):
    def test_screen_changes_only_the_bounded_vertical_integral_contract(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(
            profile["base_config"],
            "runs/reduced_crosswind_revalidation_live_20260717/sweep/profile_configs/"
            "calibrated_headwind_120_reduced_crosswind.json",
        )
        self.assertEqual(
            profile["overrides"],
            {
                "approach_vs_integral_enabled": True,
                "approach_vs_integral_start_distance_m": 3000.0,
                "approach_vs_integral_stop_distance_m": 800.0,
                "approach_vs_integral_gain_deg_per_m": 0.025,
                "approach_vs_integral_limit_m": 12.0,
                "approach_vs_integral_max_abs_pitch_deg": 0.3,
                "approach_vs_integral_deadband_mps": 0.08,
            },
        )


if __name__ == "__main__":
    unittest.main()
