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
    / "reduced_crosswind_terminal_geometry_guard_replay_v1.json"
)


class ReducedCrosswindTerminalGeometryGuardReplayTests(unittest.TestCase):
    def test_replay_is_offline_only_and_changes_one_bounded_geometry_guard(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))

        self.assertFalse(payload["selection_contract"]["live_approval_allowed"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])

        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["reduced_crosswind_control"]
        candidate = profiles["reduced_crosswind_terminal_geometry_guard"]

        self.assertEqual(control["config"], candidate["base_config"])
        self.assertEqual(
            candidate["overrides"],
            {
                "final_above_profile_guard_distance_m": 1200.0,
                "final_above_profile_guard_error_m": 10.0,
                "final_above_profile_target_vs_mps": -5.2,
                "final_above_profile_guard_blend_width_m": 20.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
