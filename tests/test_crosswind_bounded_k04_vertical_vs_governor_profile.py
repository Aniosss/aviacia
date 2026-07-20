from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "crosswind_bounded_k04_vertical_vs_governor_screen_v1.json"
)


class CrosswindBoundedK04VerticalVsGovernorProfileTests(unittest.TestCase):
    def test_profile_enables_only_bounded_existing_vs_governor(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]

        self.assertEqual(
            candidate["overrides"],
            {
                "approach_target_vs_governor_enabled": True,
                "approach_target_vs_rate_limit_mps2": 0.35,
            },
        )
        self.assertTrue(candidate["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
