from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindTargetHeadingRecoverySmoothVerticalHandoffProfileTests(
    unittest.TestCase
):
    def test_profile_changes_only_the_observed_handoff_bottleneck(self) -> None:
        smooth = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_smooth_vertical_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_smooth_vertical_handoff_screen_v1.json"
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
                "geometric_profile_ils_final_blend_full_distance_m": 400.0,
                "max_pitch_command_rate_deg_s": 0.85,
            },
        )


if __name__ == "__main__":
    unittest.main()
