from __future__ import annotations

import json
import unittest
from pathlib import Path


PROFILE_DIR = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
)
PROFILE_PATHS = tuple(sorted(PROFILE_DIR.glob("level_intercept_inner_pitch_probe_v*.json")))


class LevelInterceptInnerPitchProbeManifestTests(unittest.TestCase):
    def test_profiles_are_signed_pairs_with_only_pulse_sign_changed(self) -> None:
        self.assertGreaterEqual(len(PROFILE_PATHS), 2)
        for path in PROFILE_PATHS:
            payload = json.loads(path.read_text(encoding="utf-8"))
            self.assertFalse(payload["selection_contract"]["training_label_allowed"])
            self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])
            negative, positive = payload["profiles"]
            self.assertTrue(negative["diagnostic_only"])
            self.assertTrue(positive["diagnostic_only"])
            self.assertLess(negative["overrides"]["system_id_pitch_pulse_amplitude_deg"], 0.0)
            self.assertGreater(positive["overrides"]["system_id_pitch_pulse_amplitude_deg"], 0.0)

            ignored = {"system_id_pitch_pulse_amplitude_deg"}
            self.assertEqual(
                {key: value for key, value in negative["overrides"].items() if key not in ignored},
                {key: value for key, value in positive["overrides"].items() if key not in ignored},
            )

    def test_protocol_is_level_intercept_only_and_strictly_stationary(self) -> None:
        for path in PROFILE_PATHS:
            payload = json.loads(path.read_text(encoding="utf-8"))
            for profile in payload["profiles"]:
                values = profile["overrides"]
                self.assertFalse(values["intercept_follow_geometric_glideslope"])
                self.assertEqual(values["intercept_max_distance_m"], 0.0)
                self.assertFalse(values["system_id_pitch_pulse_allow_approach"])
                self.assertTrue(
                    values.get("system_id_pitch_pulse_allow_intercept_altitude_hold", False)
                    or values.get("system_id_pitch_pulse_allow_intercept_attitude_hold", False)
                )
                self.assertLessEqual(values["system_id_pitch_pulse_max_abs_pitch_rate_deg_s"], 0.03)
                self.assertLessEqual(values["system_id_pitch_pulse_max_abs_vs_accel_mps2"], 0.08)

    def test_v4_requires_a_stable_startup_handoff_before_identification(self) -> None:
        path = PROFILE_DIR / "level_intercept_inner_pitch_probe_v4.json"
        payload = json.loads(path.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            values = profile["overrides"]
            self.assertEqual(values["startup_command_stabilize_handoff_min_ias_mps"], 70.0)
            self.assertLessEqual(values["startup_command_stabilize_handoff_max_abs_vs_mps"], 0.5)
            self.assertGreaterEqual(values["startup_command_stabilize_handoff_stable_s"], 5.0)

    def test_v5_uses_only_the_explicit_inner_attitude_hold(self) -> None:
        path = PROFILE_DIR / "level_intercept_inner_pitch_probe_v5.json"
        payload = json.loads(path.read_text(encoding="utf-8"))
        for profile in payload["profiles"]:
            values = profile["overrides"]
            self.assertTrue(values["system_id_pitch_pulse_allow_intercept_attitude_hold"])
            self.assertNotIn("altitude_hold_kp", values)
            self.assertNotIn("altitude_hold_vs_gain", values)


if __name__ == "__main__":
    unittest.main()
