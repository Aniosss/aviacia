from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindTargetHeadingRecoverySmoothVerticalProfileTests(
    unittest.TestCase
):
    def test_profile_changes_only_the_measured_vertical_response_terms(self) -> None:
        recovery = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_target_heading_recovery_smooth_vertical_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if recovery["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(
            changed,
            {
                "max_pitch_command_rate_deg_s": 0.7,
                "glideslope_vs_gain": 0.55,
                "glideslope_vs_error_gain_near_mps_per_dot": 0.95,
            },
        )


if __name__ == "__main__":
    unittest.main()
