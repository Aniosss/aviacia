from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "approach_closed_loop_pitch_energy_hold_local_vs_matched_probe_v5.json"
)


class ApproachClosedLoopPitchEnergyHoldLocalVsMatchedV5ManifestTests(unittest.TestCase):
    def test_v5_pre_registers_one_narrow_common_operating_window(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, zero, positive = payload["profiles"]

        self.assertEqual(
            payload["supersedes"],
            "approach_closed_loop_pitch_energy_hold_local_vs_probe_v4.json",
        )
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertTrue(all(profile["diagnostic_only"] for profile in payload["profiles"]))
        self.assertEqual(
            [profile["overrides"]["system_id_pitch_pulse_amplitude_deg"] for profile in payload["profiles"]],
            [-0.18, 0.0, 0.18],
        )
        ignored = {"system_id_pitch_pulse_amplitude_deg", "system_id_pitch_zero_control_enabled"}
        expected = {key: value for key, value in negative["overrides"].items() if key not in ignored}
        self.assertEqual(expected, {key: value for key, value in zero["overrides"].items() if key not in ignored})
        self.assertEqual(expected, {key: value for key, value in positive["overrides"].items() if key not in ignored})
        self.assertEqual(expected["system_id_pitch_pulse_min_distance_m"], 7900.0)
        self.assertEqual(expected["system_id_pitch_pulse_max_distance_m"], 8200.0)
        self.assertTrue(expected["system_id_pitch_pulse_stability_window_enabled"])
        self.assertEqual(expected["system_id_pitch_pulse_stability_min_distance_m"], 7900.0)
        self.assertEqual(expected["system_id_pitch_pulse_stability_max_distance_m"], 8500.0)
        self.assertEqual(expected["system_id_pitch_pulse_completion_min_distance_m"], 7400.0)
        self.assertTrue(expected["system_id_pitch_pulse_stationary_use_measured_vs"])
        self.assertTrue(expected["system_id_energy_hold_enabled"])


if __name__ == "__main__":
    unittest.main()
