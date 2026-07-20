from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindTargetHeadingRecoverySmoothVerticalTerminalHighpathGuardProfileTests(
    unittest.TestCase
):
    def test_profile_changes_only_the_late_high_path_director(self) -> None:
        smooth = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_smooth_vertical_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_smooth_vertical_terminal_highpath_guard_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if smooth["overrides"].get(key) != value
        }
        self.assertEqual(
            changed,
            {
                "final_above_profile_guard_distance_m": 1200.0,
                "final_above_profile_guard_error_m": 6.0,
                "final_above_profile_target_vs_mps": -5.5,
                "final_above_profile_guard_blend_width_m": 8.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
