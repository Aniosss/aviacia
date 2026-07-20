from __future__ import annotations

import json
import unittest
from pathlib import Path


class StationaryVsResponseProbeManifestTests(unittest.TestCase):
    def _load(self, version: str) -> dict[str, object]:
        root = Path(__file__).resolve().parents[1]
        return json.loads(
            (
                root
                / f"config/pid_profiles/tz_five_group_pilot40_v1/stationary_vs_response_paired_probe_{version}.json"
            ).read_text(
                encoding="utf-8"
            )
        )

    def test_signed_profiles_are_symmetric_and_diagnostic_only(self) -> None:
        payload = self._load("v1")
        negative, positive = payload["profiles"]

        self.assertTrue(negative["diagnostic_only"])
        self.assertTrue(positive["diagnostic_only"])
        self.assertEqual(negative["overrides"]["system_id_pitch_pulse_amplitude_deg"], -0.2)
        self.assertEqual(positive["overrides"]["system_id_pitch_pulse_amplitude_deg"], 0.2)
        self.assertEqual(
            {key: value for key, value in negative["overrides"].items() if key != "system_id_pitch_pulse_amplitude_deg"},
            {key: value for key, value in positive["overrides"].items() if key != "system_id_pitch_pulse_amplitude_deg"},
        )
        self.assertEqual(negative["overrides"]["system_id_pitch_pulse_duration_s"], 2.0)
        self.assertEqual(negative["overrides"]["system_id_pitch_pulse_hold_post_s"], 3.0)

    def test_v2_changes_only_evidence_backed_admission_thresholds(self) -> None:
        v1 = self._load("v1")
        v2 = self._load("v2")
        v1_negative, v1_positive = v1["profiles"]
        v2_negative, v2_positive = v2["profiles"]

        self.assertTrue(v2_negative["diagnostic_only"])
        self.assertTrue(v2_positive["diagnostic_only"])
        self.assertEqual(v2_negative["overrides"]["system_id_pitch_pulse_amplitude_deg"], -0.2)
        self.assertEqual(v2_positive["overrides"]["system_id_pitch_pulse_amplitude_deg"], 0.2)
        self.assertEqual(
            {key: value for key, value in v2_negative["overrides"].items() if key != "system_id_pitch_pulse_amplitude_deg"},
            {key: value for key, value in v2_positive["overrides"].items() if key != "system_id_pitch_pulse_amplitude_deg"},
        )
        changed = {
            key
            for key, value in v2_negative["overrides"].items()
            if v1_negative["overrides"].get(key) != value
        }
        self.assertEqual(
            changed,
            {
                "system_id_pitch_pulse_max_abs_geometric_error_m",
                "system_id_pitch_pulse_max_abs_target_vs_error_mps",
                "system_id_pitch_pulse_max_abs_vs_accel_mps2",
            },
        )


if __name__ == "__main__":
    unittest.main()
