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
    / "baseline_headwind_gust_high_path_error_shaping_replay_v1.json"
)


class BaselineHeadwindGustHighPathErrorShapingReplayTests(unittest.TestCase):
    def test_screen_changes_only_capture_position_authority(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}

        self.assertEqual(
            profiles["baseline_physical_lateral_gate_100m"]["overrides"],
            {"intercept_lateral_arm_m": 100.0},
        )
        self.assertEqual(
            profiles["baseline_high_path_error_shaping_20m"]["overrides"],
            {
                "intercept_lateral_arm_m": 100.0,
                "intercept_geometric_high_path_error_limit_m": 20.0,
            },
        )
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
