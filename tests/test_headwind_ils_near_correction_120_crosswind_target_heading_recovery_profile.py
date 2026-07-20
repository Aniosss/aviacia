from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindTargetHeadingRecoveryProfileTests(
    unittest.TestCase
):
    def test_profile_changes_only_bounded_heading_target_recovery(self) -> None:
        latch = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_crab_relative_latch_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if latch["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            changed,
            {
                "unstable_approach_allow_converging_heading_target_recovery": True,
                "unstable_approach_heading_target_recovery_min_distance_m": 1000.0,
                "unstable_approach_heading_target_recovery_max_lateral_m": 12.0,
                "unstable_approach_heading_target_recovery_max_error_deg": 5.0,
                "unstable_approach_heading_target_recovery_min_improvement_deg_s": 0.5,
            },
        )


if __name__ == "__main__":
    unittest.main()
