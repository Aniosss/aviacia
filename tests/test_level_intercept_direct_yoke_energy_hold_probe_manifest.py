from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "level_intercept_direct_yoke_energy_hold_probe_v1.json"
)


class LevelInterceptDirectYokeEnergyHoldManifestTests(unittest.TestCase):
    def test_profiles_are_symmetric_and_diagnostic_only(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, zero, positive = payload["profiles"]

        contract = payload["selection_contract"]
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pid_gain_change_allowed"])
        self.assertTrue(contract["requires_three_replicas_per_arm"])
        self.assertTrue(contract["requires_energy_hold_delivery_check"])
        self.assertTrue(all(profile["diagnostic_only"] for profile in payload["profiles"]))
        self.assertEqual(
            [profile["overrides"]["system_id_direct_yoke_pulse_amplitude_ratio"] for profile in payload["profiles"]],
            [-0.04, 0.0, 0.04],
        )
        ignored = {
            "system_id_direct_yoke_pulse_amplitude_ratio",
            "system_id_direct_yoke_zero_control_enabled",
        }
        self.assertEqual(
            {key: value for key, value in negative["overrides"].items() if key not in ignored},
            {key: value for key, value in zero["overrides"].items() if key not in ignored},
        )
        self.assertEqual(
            {key: value for key, value in negative["overrides"].items() if key not in ignored},
            {key: value for key, value in positive["overrides"].items() if key not in ignored},
        )

    def test_keeps_fixed_energy_observable_and_low_speed_safety_untouched(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            overrides = profile["overrides"]
            self.assertEqual(overrides["speed_base_throttle"], 0.14)
            self.assertEqual(overrides["pid.speed.kp"], 0.0)
            self.assertEqual(overrides["pid.speed.ki"], 0.0)
            self.assertEqual(overrides["pid.speed.kd"], 0.0)
            self.assertEqual(overrides["max_airbrake_cmd_mm"], 0.0)
            self.assertNotIn("low_ias_guard_min_throttle", overrides)
            self.assertTrue(overrides["plugin.manual_test_direct_yoke_enabled"])


if __name__ == "__main__":
    unittest.main()
