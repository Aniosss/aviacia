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
    / "crosswind_vertical_fallback_blend_replay_v1.json"
)


class CrosswindVerticalFallbackBlendReplayTests(unittest.TestCase):
    def test_screen_changes_only_existing_vertical_blend_arming_gates(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["crosswind_single_owner_v6_current_baseline"]
        candidate = profiles["crosswind_vertical_fallback_blend_unaligned"]

        self.assertEqual(control["overrides"], {})
        self.assertEqual(
            candidate["overrides"],
            {
                "intercept_approach_vertical_blend_max_vs_error_mps": 999.0,
                "intercept_approach_vertical_blend_max_geometric_error_m": 999.0,
            },
        )
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
