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
    / "crosswind_bounded_k04_vertical_ils_midpoint_screen_v1.json"
)


class CrosswindBoundedK04VerticalIlsMidpointProfileTests(unittest.TestCase):
    def test_profile_changes_only_midpoint_vertical_ils_error_gain(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(
            candidate["overrides"],
            {"glideslope_vs_error_gain_mps_per_dot": 1.4},
        )
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
