from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "approach_closed_loop_pitch_energy_hold_local_vs_probe_v4.json"
)


class ApproachClosedLoopPitchEnergyHoldLocalVsV4ManifestTests(unittest.TestCase):
    def test_v4_is_diagnostic_only_and_preserves_the_v3_limits(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, zero, positive = payload["profiles"]

        self.assertEqual(
            payload["supersedes"],
            "approach_closed_loop_pitch_energy_hold_stationary_probe_v3.json",
        )
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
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
        for profile in payload["profiles"]:
            overrides = profile["overrides"]
            self.assertTrue(overrides["system_id_pitch_pulse_stationary_use_measured_vs"])
            self.assertEqual(overrides["system_id_pitch_pulse_max_abs_target_vs_error_mps"], 0.45)
            self.assertTrue(overrides["system_id_pitch_pulse_hold_base_demand_enabled"])
            self.assertEqual(overrides["system_id_energy_hold_throttle_norm"], 0.21)


if __name__ == "__main__":
    unittest.main()
