from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "config" / "pid_profiles" / "g115_engine_left_vertical_ils_response_probe_v1.json"
OWNER_PATH = ROOT / "config" / "pid_profiles" / "g011_staged_search_current_v2" / "manifest.json"

PULSE_KEYS = {
    "system_id_pitch_pulse_amplitude_deg",
    "system_id_pitch_zero_control_enabled",
}


class G115EngineLeftVerticalIlsResponseProbeManifestTests(unittest.TestCase):
    def test_is_matched_diagnostic_only_triplet(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        negative, zero, positive = payload["profiles"]

        contract = payload["selection_contract"]
        for field in (
            "diagnostic_only",
            "requires_reference_agreement",
            "requires_three_matched_arms",
            "requires_matched_operating_point",
            "requires_zero_arm_correction",
            "requires_full_pulse_delivery",
            "requires_offline_signed_response_review",
        ):
            self.assertTrue(contract[field])
        for field in (
            "training_label_allowed",
            "pilot40_allowed",
            "library_promotion_allowed",
            "pid_gain_change_allowed",
            "neural_target_allowed",
            "live_switching_allowed",
        ):
            self.assertFalse(contract[field])

        self.assertEqual(
            [profile["overrides"]["system_id_pitch_pulse_amplitude_deg"] for profile in payload["profiles"]],
            [-0.12, 0.0, 0.12],
        )
        self.assertTrue(zero["overrides"]["system_id_pitch_zero_control_enabled"])
        negative_common = {key: value for key, value in negative["overrides"].items() if key not in PULSE_KEYS}
        zero_common = {key: value for key, value in zero["overrides"].items() if key not in PULSE_KEYS}
        positive_common = {key: value for key, value in positive["overrides"].items() if key not in PULSE_KEYS}
        self.assertEqual(negative_common, zero_common)
        self.assertEqual(negative_common, positive_common)

    def test_preserves_the_g110_lateral_owner_and_bounded_ils_window(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        owner_manifest = json.loads(OWNER_PATH.read_text(encoding="utf-8"))
        owner = next(profile for profile in owner_manifest["profiles"] if profile["name"] == "engine_mild_axis_hold_recovery_k02")
        owner_keys = {
            key: value
            for key, value in owner["overrides"].items()
            if not key.startswith("system_id_")
        }

        for profile in payload["profiles"]:
            overrides = profile["overrides"]
            self.assertEqual(
                {key: overrides[key] for key in owner_keys},
                owner_keys,
            )
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(profile["requires_reference_agreement"])
            self.assertEqual(overrides["system_id_pitch_pulse_min_distance_m"], 8400.0)
            self.assertEqual(overrides["system_id_pitch_pulse_completion_min_distance_m"], 8000.0)
            self.assertEqual(overrides["system_id_pitch_pulse_max_distance_m"], 8450.0)
            self.assertTrue(overrides["system_id_pitch_pulse_stability_window_enabled"])
            self.assertEqual(overrides["system_id_pitch_pulse_stability_min_distance_m"], 7500.0)
            self.assertEqual(overrides["system_id_pitch_pulse_stability_max_distance_m"], 9000.0)
            self.assertEqual(overrides["system_id_pitch_pulse_max_abs_glideslope_dots"], 0.12)
            self.assertEqual(overrides["system_id_pitch_pulse_max_abs_geometric_error_m"], 20.0)
            self.assertEqual(overrides["system_id_pitch_pulse_hold_pre_s"], 1.0)
            self.assertGreaterEqual(overrides["system_id_pitch_pulse_hold_post_s"], 2.0)
            self.assertTrue(overrides["system_id_energy_hold_enabled"])
            self.assertTrue(overrides["system_id_energy_hold_include_pulse_hold_window"])
            self.assertNotIn("pid.glideslope.kp", overrides)
            self.assertNotIn("glideslope_vs_gain", overrides)


if __name__ == "__main__":
    unittest.main()
