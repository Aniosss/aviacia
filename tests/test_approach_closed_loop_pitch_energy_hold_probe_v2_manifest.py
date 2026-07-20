from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "approach_closed_loop_pitch_energy_hold_probe_v2.json"
)


class ApproachClosedLoopPitchEnergyHoldV2ManifestTests(unittest.TestCase):
    def test_preserves_symmetric_diagnostic_contract_with_start_margin(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, zero, positive = payload["profiles"]

        self.assertEqual(payload["supersedes"], "approach_closed_loop_pitch_energy_hold_probe_v1.json")
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])
        self.assertTrue(payload["selection_contract"]["requires_full_active_pulse_energy_delivery"])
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

    def test_admission_has_margin_inside_the_fixed_energy_safety_envelope(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            overrides = profile["overrides"]
            self.assertEqual(overrides["system_id_pitch_pulse_max_abs_geometric_error_m"], 20.5)
            self.assertEqual(overrides["system_id_energy_hold_max_abs_geometric_conflict_m"], 21.0)
            self.assertLess(
                overrides["system_id_pitch_pulse_max_abs_geometric_error_m"],
                overrides["system_id_energy_hold_max_abs_geometric_conflict_m"],
            )
            self.assertTrue(overrides["system_id_energy_hold_enabled"])
            self.assertEqual(overrides["system_id_energy_hold_throttle_norm"], 0.21)


if __name__ == "__main__":
    unittest.main()
