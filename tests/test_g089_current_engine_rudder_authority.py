from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g089_current_engine_rudder_authority_screen_v1.json"


class CurrentEngineRudderAuthorityTests(unittest.TestCase):
    def test_authority_increment_is_predeclared_and_does_not_open_pid_tuning(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        profiles = payload["profiles"]
        self.assertEqual(
            [profile["name"] for profile in profiles],
            payload["selection_contract"]["candidate_order"],
        )
        self.assertEqual([profile["overrides"]["rudder_heading_gain"] for profile in profiles], [0.18, 0.22])
        self.assertEqual(
            [profile["overrides"]["max_rudder_command_deg"] for profile in profiles],
            [3.0, 3.2],
        )
        self.assertTrue(all(profile["overrides"]["engine_asymmetry_throttle_compensation_enabled"] for profile in profiles))
        self.assertEqual(
            {profile["overrides"]["engine_asymmetry_weak_engine_command_scale"] for profile in profiles},
            {0.904},
        )


if __name__ == "__main__":
    unittest.main()
