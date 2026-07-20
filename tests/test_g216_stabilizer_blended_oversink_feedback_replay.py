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
    / "g216_stabilizer_blended_oversink_feedback_replay_v1.json"
)


class G216StabilizerBlendedOversinkFeedbackReplayTests(unittest.TestCase):
    def test_replay_is_offline_only_and_changes_only_the_blend_width(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["offline_only"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        for trace in ("g213", "g214"):
            self.assertEqual(profiles[f"{trace}_recorded_binary_bypass"]["overrides"], {})
            self.assertEqual(
                profiles[f"{trace}_blended_bypass_width_040"]["overrides"],
                {"approach_vs_feedback_filter_oversink_blend_width_mps": 0.4},
            )
            self.assertEqual(
                profiles[f"{trace}_blended_bypass_width_080"]["overrides"],
                {"approach_vs_feedback_filter_oversink_blend_width_mps": 0.8},
            )
        for profile in profiles.values():
            self.assertNotIn("pid", profile["overrides"])
            self.assertNotIn("glideslope_vs_gain", profile["overrides"])
            self.assertNotIn("geometric_profile_ils_blend", profile["overrides"])


if __name__ == "__main__":
    unittest.main()
