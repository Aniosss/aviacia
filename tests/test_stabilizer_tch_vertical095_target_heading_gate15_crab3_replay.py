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
    / "stabilizer_tch_vertical095_target_heading_gate15_crab3_replay_v1.json"
)


class StabilizerTchVertical095TargetHeadingGate15Crab3ReplayTests(unittest.TestCase):
    def test_screen_changes_only_release_and_single_owner_crab_policy(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["stabilizer_tch_vertical095_lateral_capture_gate35_crab_ff_soft"]
        candidate = profiles["stabilizer_tch_vertical095_target_heading_gate15_crab2_filtered"]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(
            changed,
            {
                "intercept_target_heading_arm_deg": 1.5,
                "drift_compensation_wind_triangle_scale": 0.5,
                "drift_compensation_max_correction_deg": 2.0,
                "drift_compensation_crosswind_filter_tau_s": 3.0,
            },
        )
        self.assertEqual(candidate["overrides"]["glideslope_vs_gain"], 0.95)
        self.assertLessEqual(candidate["overrides"]["drift_compensation_max_correction_deg"], 2.0)
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
