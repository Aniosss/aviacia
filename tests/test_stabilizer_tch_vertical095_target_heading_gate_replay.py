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
    / "stabilizer_tch_vertical095_target_heading_gate_replay_v1.json"
)


class StabilizerTchVertical095TargetHeadingGateReplayTests(unittest.TestCase):
    def test_screen_varies_only_target_heading_release_gate(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["stabilizer_tch_vertical095_lateral_capture_gate35_crab_ff_soft"]
        candidate = profiles["stabilizer_tch_vertical095_target_heading_gate1"]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(changed, {"intercept_target_heading_arm_deg": 1.0})
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
