from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "stationary_direct_yoke_response_probe_v1.json"
)


class StationaryDirectYokeResponseProbeManifestTests(unittest.TestCase):
    def test_profiles_are_symmetric_and_diagnostic_only(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, positive = payload["profiles"]

        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])
        self.assertTrue(payload["selection_contract"]["requires_bridge_direct_yoke_opt_in"])
        self.assertTrue(negative["diagnostic_only"])
        self.assertTrue(positive["diagnostic_only"])
        self.assertEqual(
            negative["base_config"],
            positive["base_config"],
        )
        self.assertEqual(
            negative["overrides"]["system_id_direct_yoke_pulse_amplitude_ratio"],
            -0.02,
        )
        self.assertEqual(
            positive["overrides"]["system_id_direct_yoke_pulse_amplitude_ratio"],
            0.02,
        )
        ignored = {"system_id_direct_yoke_pulse_amplitude_ratio"}
        self.assertEqual(
            {key: value for key, value in negative["overrides"].items() if key not in ignored},
            {key: value for key, value in positive["overrides"].items() if key not in ignored},
        )

    def test_profile_keeps_the_existing_observability_envelope(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            values = profile["overrides"]
            self.assertTrue(values["system_id_direct_yoke_pulse_enabled"])
            self.assertTrue(values["plugin.manual_test_direct_yoke_enabled"])
            self.assertLessEqual(values["system_id_direct_yoke_pulse_max_abs_ratio"], 0.05)
            self.assertEqual(values["system_id_pitch_pulse_required_stable_s"], 3.0)
            self.assertEqual(values["system_id_pitch_pulse_duration_s"], 2.0)
            self.assertEqual(values["system_id_pitch_pulse_hold_post_s"], 3.0)
            self.assertTrue(values["system_id_pitch_pulse_require_quasi_stationary"])


if __name__ == "__main__":
    unittest.main()
