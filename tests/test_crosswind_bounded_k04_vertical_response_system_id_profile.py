from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "crosswind_bounded_k04_vertical_response_system_id_v1.json"
)


class CrosswindBoundedK04VerticalResponseSystemIdProfileTests(unittest.TestCase):
    def test_profile_changes_only_bounded_diagnostic_excitation(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]
        overrides = candidate["overrides"]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(
            candidate["base_config"],
            "config/pid_profiles/tz_five_group_pilot40_v1/"
            "crosswind_adaptive_k_screen_v1/configs/bounded_k_04_vertical_ils_midpoint.json",
        )
        self.assertTrue(overrides["system_id_pitch_pulse_enabled"])
        self.assertEqual(overrides["system_id_pitch_pulse_amplitude_deg"], 0.2)
        self.assertEqual(
            (overrides["system_id_pitch_pulse_min_distance_m"], overrides["system_id_pitch_pulse_max_distance_m"]),
            (3500.0, 4500.0),
        )
        self.assertTrue(overrides["system_id_pitch_pulse_require_quasi_stationary"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])


if __name__ == "__main__":
    unittest.main()
