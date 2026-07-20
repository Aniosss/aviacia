from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "level_intercept_direct_yoke_energy_hold_probe_v2.json"
)


class LevelInterceptDirectYokeEnergyHoldV2ManifestTests(unittest.TestCase):
    def test_is_interleaved_explicit_energy_hold_diagnostic(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))

        self.assertEqual(payload["supersedes"], "level_intercept_direct_yoke_energy_hold_probe_v1.json")
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])
        self.assertTrue(payload["selection_contract"]["requires_interleaved_negative_positive_zero_order"])
        self.assertTrue(payload["selection_contract"]["requires_full_window_energy_hold_delivery_check"])
        self.assertEqual(
            [profile["name"] for profile in payload["profiles"]],
            [
                "level_intercept_direct_yoke_energy_hold_negative_v2",
                "level_intercept_direct_yoke_energy_hold_positive_v2",
                "level_intercept_direct_yoke_energy_hold_zero_v2",
            ],
        )

    def test_all_arms_share_the_exact_energy_hold_contract(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            overrides = profile["overrides"]
            self.assertEqual(overrides["system_id_pitch_pulse_hold_pre_s"], 1.0)
            self.assertTrue(overrides["system_id_energy_hold_enabled"])
            self.assertEqual(overrides["system_id_energy_hold_throttle_norm"], 0.25)
            self.assertTrue(overrides["system_id_energy_hold_include_pulse_hold_window"])
            self.assertTrue(overrides["system_id_energy_hold_allow_altitude_priority_match"])
            self.assertTrue(profile["diagnostic_only"])


if __name__ == "__main__":
    unittest.main()
