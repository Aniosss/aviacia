from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "g211_stabilizer_high_path_recovery_screen_v1.json"


class G211StabilizerHighPathRecoveryScreenTests(unittest.TestCase):
    def test_is_shared_diagnostic_only_and_retains_all_admission_gates(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]

        self.assertEqual(contract["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(contract["coverage_only"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["requires_three_replicas_for_promotion"])
        self.assertTrue(contract["requires_reference_agreement"])

    def test_keeps_g210_outer_loop_and_adds_only_bounded_existing_recovery(self) -> None:
        profiles = _load_profiles(MANIFEST)
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            candidate = load_config(str(materialized[0]["config"]))

        self.assertEqual(candidate.glideslope_vs_gain, 0.6)
        self.assertTrue(candidate.approach_vs_feedback_filter_enabled)
        self.assertEqual(candidate.approach_vs_feedback_filter_tau_s, 0.35)
        self.assertEqual(candidate.approach_vs_feedback_filter_oversink_margin_mps, 0.7)
        self.assertTrue(candidate.intercept_capture_high_path_recovery_enabled)
        self.assertTrue(candidate.intercept_capture_high_path_recovery_apply_in_approach)
        self.assertEqual(candidate.above_profile_capture_distance_m, 6000.0)
        self.assertEqual(candidate.above_profile_capture_error_m, 8.0)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_release_error_m, 4.0)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_demand_start_error_m, 6.0)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_max_extra_descent_mps, 0.45)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_max_pitch_assist_deg, 0.35)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_oversink_limit_mps, 5.4)

    def test_changes_no_pid_coefficient_or_reference_geometry_relative_to_g210(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        overrides = manifest["profiles"][0]["overrides"]
        recovery = {key for key in overrides if key.startswith("intercept_capture_high_path_recovery_")}
        capture = {key for key in overrides if key.startswith("above_profile_capture_")}
        g210_fields = set(overrides) - recovery - capture

        self.assertEqual(
            g210_fields,
            {
                "localizer_intercept_deg_per_dot",
                "geometric_lateral_max_correction_deg",
                "roll_heading_gain",
                "glideslope_vs_error_gain_mps_per_dot",
                "geometric_profile_vs_gain",
                "glideslope_vs_gain",
                "pid.speed.kp",
                "pid.speed.ki",
                "max_airbrake_cmd_mm",
                "approach_vs_feedback_filter_enabled",
                "approach_vs_feedback_filter_tau_s",
                "approach_vs_feedback_filter_oversink_margin_mps",
            },
        )
        self.assertFalse(any(key.endswith((".kp", ".ki", ".kd")) for key in recovery | capture))
        self.assertNotIn("geometric_profile_altitude_bias_m", overrides)
        self.assertNotIn("geometric_profile_ils_blend", overrides)
        self.assertNotIn("geometric_profile_ils_final_blend", overrides)


if __name__ == "__main__":
    unittest.main()
