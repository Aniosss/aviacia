from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "approach_closed_loop_pitch_energy_hold_probe_v1.json"
)


class ApproachClosedLoopPitchEnergyHoldManifestTests(unittest.TestCase):
    def test_three_arms_are_symmetric_and_diagnostic_only(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, zero, positive = payload["profiles"]

        contract = payload["selection_contract"]
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pid_gain_change_allowed"])
        self.assertTrue(contract["requires_three_replicas_per_arm"])
        self.assertTrue(contract["requires_offline_closed_loop_model_review"])
        self.assertTrue(all(profile["diagnostic_only"] for profile in payload["profiles"]))
        self.assertEqual(
            [profile["overrides"]["system_id_pitch_pulse_amplitude_deg"] for profile in payload["profiles"]],
            [-0.18, 0.0, 0.18],
        )
        ignored = {"system_id_pitch_pulse_amplitude_deg", "system_id_pitch_zero_control_enabled"}
        self.assertEqual(
            {key: value for key, value in negative["overrides"].items() if key not in ignored},
            {key: value for key, value in zero["overrides"].items() if key not in ignored},
        )
        self.assertEqual(
            {key: value for key, value in negative["overrides"].items() if key not in ignored},
            {key: value for key, value in positive["overrides"].items() if key not in ignored},
        )
        self.assertTrue(zero["overrides"]["system_id_pitch_zero_control_enabled"])

    def test_keeps_closed_loop_and_pulse_limited_energy_contract_explicit(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            overrides = profile["overrides"]
            self.assertTrue(overrides["system_id_pitch_pulse_allow_approach"])
            self.assertFalse(overrides["system_id_pitch_pulse_hold_base_demand_enabled"])
            self.assertTrue(overrides["system_id_energy_hold_enabled"])
            self.assertEqual(overrides["system_id_energy_hold_throttle_norm"], 0.21)
            self.assertTrue(overrides["system_id_energy_hold_allow_ils_centered_geometry_conflict"])
            self.assertEqual(overrides["system_id_energy_hold_max_abs_geometric_conflict_m"], 21.0)
            self.assertNotIn("speed_base_throttle", overrides)
            self.assertNotIn("pid.speed.kp", overrides)
            self.assertNotIn("max_airbrake_cmd_mm", overrides)
            self.assertNotIn("low_ias_guard_min_throttle", overrides)


if __name__ == "__main__":
    unittest.main()
