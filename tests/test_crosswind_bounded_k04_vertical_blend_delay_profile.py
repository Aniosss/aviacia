from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONFIG = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "crosswind_adaptive_k_screen_v1"
    / "configs"
    / "bounded_k_04_vertical_ils_midpoint.json"
)
PROFILE = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "crosswind_bounded_k04_vertical_blend_delay_screen_v1.json"
)


class CrosswindBoundedK04VerticalBlendDelayProfileTests(unittest.TestCase):
    def test_midpoint_config_and_profile_each_have_one_explicit_purpose(self) -> None:
        config = json.loads(CONFIG.read_text(encoding="utf-8"))
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]

        self.assertEqual(config["glideslope_vs_error_gain_mps_per_dot"], 1.4)
        self.assertEqual(
            config["adaptive_gain_candidate"]["multipliers"]["glideslope_error_gain"],
            1.12,
        )
        self.assertEqual(
            candidate["overrides"],
            {"geometric_profile_ils_final_blend_full_distance_m": 400.0},
        )
        self.assertTrue(candidate["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])


if __name__ == "__main__":
    unittest.main()
