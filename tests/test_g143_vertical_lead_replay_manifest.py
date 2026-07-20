from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "config" / "pid_profiles" / "g143_k16_vertical_lead_offline_replay_manifest_v1.json"


class G143VerticalLeadReplayManifestTests(unittest.TestCase):
    def test_is_offline_only_and_adds_only_the_bounded_lead(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        for key in (
            "offline_replay_only",
            "per_scenario_pid_forbidden",
        ):
            self.assertTrue(contract[key])
        for key in (
            "training_label_allowed",
            "library_promotion_allowed",
            "live_runtime_allowed",
            "pid_gain_change_allowed",
        ):
            self.assertFalse(contract[key])

        self.assertEqual(len(payload["profiles"]), 1)
        overrides = payload["profiles"][0]["overrides"]
        self.assertTrue(overrides["approach_vs_lead_enabled"])
        self.assertEqual(overrides["approach_vs_lead_time_s"], 0.3)
        self.assertEqual(overrides["approach_vs_lead_max_correction_mps"], 0.5)
        self.assertNotIn("speed_target_mps", overrides)
        self.assertNotIn("pid.glideslope.kp", overrides)
        self.assertNotIn("pid.speed.kp", overrides)


if __name__ == "__main__":
    unittest.main()
