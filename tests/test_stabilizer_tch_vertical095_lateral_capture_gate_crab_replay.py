from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_lateral_capture_gate_crab_replay_v1.json"


class StabilizerTchVertical095LateralCaptureGateCrabReplayTests(unittest.TestCase):
    def test_candidate_keeps_phase_gate_and_adds_only_bounded_crab_policy(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["stabilizer_tch_vertical095_lateral_capture_gate35"]
        candidate = profiles["stabilizer_tch_vertical095_lateral_capture_gate35_crab_ff_soft"]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertNotIn("intercept_lateral_arm_m", changed)
        self.assertNotIn("glideslope_vs_gain", changed)
        self.assertEqual(candidate["overrides"]["drift_compensation_max_correction_deg"], 1.0)
        self.assertEqual(candidate["overrides"]["drift_compensation_wind_triangle_scale"], 0.25)
        self.assertTrue(candidate["overrides"]["drift_compensation_intercept_enabled"])
        self.assertTrue(candidate["overrides"]["drift_compensation_geometric_wind_feedforward_enabled"])
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
