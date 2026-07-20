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
    / "crosswind_single_owner_v6_current_baseline_replay_v1.json"
)


class CrosswindSingleOwnerReplayTests(unittest.TestCase):
    def test_screen_is_lateral_only_and_cannot_admit_a_label(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["frozen_baseline"]
        candidate = profiles["crosswind_single_owner_v6_current_baseline"]

        self.assertEqual(control["overrides"], {})
        self.assertNotIn("pid", candidate["overrides"])
        self.assertNotIn("glideslope_vs_gain", candidate["overrides"])
        self.assertNotIn("speed_target_mps", candidate["overrides"])
        self.assertNotIn("flare_vs_gain", candidate["overrides"])
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
