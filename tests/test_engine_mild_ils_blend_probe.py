from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class EngineMildIlsBlendProbeTests(unittest.TestCase):
    def test_probe_changes_only_the_measured_ils_blend(self) -> None:
        path = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "diagnostic_engine_mild_ils35_manifest.json"
        manifest = json.loads(path.read_text(encoding="utf-8"))

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        profile = manifest["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(profile["overrides"], {"geometric_profile_ils_blend": 0.35})

    def test_headwind_probe_only_adds_a_bounded_existing_low_path_guard(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_low_path_guard_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        profile = manifest["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(
            profile["overrides"],
            {
                "geometric_profile_ils_blend": 0.35,
                "low_path_geometry_blend_guard_enabled": True,
                "low_path_geometry_blend_guard_start_error_m": 10.0,
                "low_path_geometry_blend_guard_full_error_m": 24.0,
                "low_path_geometry_blend_guard_min_ils_blend": 0.08,
            },
        )

    def test_headwind_vertical_surface_is_offline_only_and_bounded(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_headwind_vertical_surface_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profiles = manifest["profiles"]

        self.assertEqual(len(profiles), 6)
        self.assertIn("Offline-only", manifest["purpose"])
        for profile in profiles:
            overrides = profile["overrides"]
            self.assertEqual(overrides["geometric_profile_ils_blend"], 0.35)
            self.assertEqual(overrides["low_path_geometry_blend_guard_min_ils_blend"], 0.08)
            if "glideslope_vs_gain" in overrides:
                self.assertGreaterEqual(overrides["glideslope_vs_gain"], 0.82)
                self.assertLessEqual(overrides["glideslope_vs_gain"], 0.92)
            if "vertical_accel_damping_max_abs_deg" in overrides:
                self.assertLessEqual(overrides["vertical_accel_damping_max_abs_deg"], 0.75)

    def test_headwind_vs092_live_probe_is_single_parameter_after_guard(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_low_path_guard_vs092_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["overrides"],
            {
                "geometric_profile_ils_blend": 0.35,
                "low_path_geometry_blend_guard_enabled": True,
                "low_path_geometry_blend_guard_start_error_m": 10.0,
                "low_path_geometry_blend_guard_full_error_m": 24.0,
                "low_path_geometry_blend_guard_min_ils_blend": 0.08,
                "glideslope_vs_gain": 0.92,
            },
        )

    def test_headwind_vs082_live_probe_reduces_only_the_bounded_vs_gain(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_low_path_guard_vs082_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["overrides"]["glideslope_vs_gain"], 0.82)
        self.assertEqual(profile["overrides"]["geometric_profile_ils_blend"], 0.35)
        self.assertTrue(profile["overrides"]["low_path_geometry_blend_guard_enabled"])
        self.assertNotIn("vertical_accel_damping_gain_deg_per_mps2", profile["overrides"])

    def test_high_rate_surface_preserves_low_path_recovery_authority(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_headwind_high_rate_vs_surface_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))

        self.assertIn("Offline-only", manifest["purpose"])
        profiles = manifest["profiles"]
        self.assertEqual(len(profiles), 4)
        self.assertEqual(profiles[0]["name"], "engine_ils35_low_path_guard_vs082")
        for profile in profiles[1:]:
            overrides = profile["overrides"]
            self.assertEqual(overrides["glideslope_vs_gain"], 0.82)
            self.assertEqual(overrides["glideslope_vs_gain_high_rate_start_mps"], 3.6)
            self.assertEqual(overrides["glideslope_vs_gain_high_rate_full_mps"], 5.0)
            self.assertGreaterEqual(overrides["glideslope_vs_gain_high_rate_min_scale"], 0.5)
            self.assertLessEqual(overrides["glideslope_vs_gain_high_rate_min_scale"], 0.75)
            self.assertEqual(overrides["glideslope_vs_gain_high_rate_disable_below_profile_error_m"], 10.0)

    def test_high_rate_live_probe_is_diagnostic_only(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_low_path_guard_vs082_highrate065_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["overrides"]["glideslope_vs_gain"], 0.82)
        self.assertEqual(profile["overrides"]["glideslope_vs_gain_high_rate_min_scale"], 0.65)
        self.assertEqual(profile["overrides"]["glideslope_vs_gain_high_rate_disable_below_profile_error_m"], 10.0)

    def test_handoff_blend_probe_changes_only_the_existing_transition_window(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_low_path_guard_vs082_handoff_blend_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["overrides"]["glideslope_vs_gain"], 0.82)
        self.assertEqual(profile["overrides"]["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertNotIn("pitch_rate_damping_gain", profile["overrides"])
        self.assertNotIn("max_pitch_command_rate_deg_s", profile["overrides"])

    def test_handoff_reference_calibration_is_diagnostic_only_and_preserves_pid_terms(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_handoff_ils_reference_calibration_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(overrides["geometric_profile_altitude_bias_m"], 11.5)
        self.assertEqual(overrides["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertEqual(overrides["glideslope_vs_gain"], 0.82)
        self.assertNotIn("glideslope_vertical_sign", overrides)
        self.assertNotIn("glideslope_vs_error_gain_mps_per_dot", overrides)
        self.assertNotIn("max_pitch_command_rate_deg_s", overrides)

    def test_final_reference_transition_is_local_and_preserves_pid_terms(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_handoff_final_reference_transition_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(overrides["geometric_profile_final_altitude_bias_m"], 11.5)
        self.assertEqual(overrides["geometric_profile_final_bias_start_distance_m"], 1500.0)
        self.assertEqual(overrides["geometric_profile_final_bias_full_distance_m"], 900.0)
        self.assertNotIn("geometric_profile_altitude_bias_m", overrides)
        self.assertNotIn("glideslope_vertical_sign", overrides)
        self.assertNotIn("glideslope_vs_error_gain_mps_per_dot", overrides)
        self.assertNotIn("max_pitch_command_rate_deg_s", overrides)

    def test_pitch_rate_probe_changes_only_existing_vertical_damping(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_handoff_pitch_rate_q032_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(overrides["pitch_rate_damping_gain"], 0.32)
        self.assertEqual(overrides["glideslope_vs_gain"], 0.82)
        self.assertEqual(overrides["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertNotIn("vertical_accel_damping_gain_deg_per_mps2", overrides)
        self.assertNotIn("max_pitch_command_rate_deg_s", overrides)

    def test_intercept_oversink_probe_is_bounded_and_leaves_pid_terms_frozen(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_handoff_intercept_oversink_guard_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertTrue(overrides["intercept_geometric_oversink_guard_enabled"])
        self.assertEqual(overrides["intercept_geometric_oversink_guard_max_descent_mps"], 5.0)
        self.assertLessEqual(overrides["intercept_geometric_oversink_guard_max_pitch_deg"], 1.75)
        self.assertLessEqual(overrides["intercept_geometric_oversink_guard_pitch_rate_deg_s"], 2.0)
        self.assertEqual(overrides["glideslope_vs_gain"], 0.82)
        self.assertEqual(overrides["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertNotIn("pitch_rate_damping_gain", overrides)
        self.assertNotIn("geometric_profile_altitude_bias_m", overrides)
        self.assertNotIn("max_pitch_command_rate_deg_s", overrides)

    def test_navdata_threshold_reference_probe_changes_only_the_derived_geometry(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "diagnostic_engine_mild_ils35_handoff_navdata_tch_manifest.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(overrides["threshold_crossing_height_m"], 16.75)
        self.assertEqual(overrides["glideslope_vs_gain"], 0.82)
        self.assertEqual(overrides["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertNotIn("geometric_profile_altitude_bias_m", overrides)
        self.assertNotIn("geometric_profile_final_altitude_bias_m", overrides)
        self.assertNotIn("pitch_rate_damping_gain", overrides)
        self.assertNotIn("max_pitch_command_rate_deg_s", overrides)

    def test_late_final_ils_schedule_is_diagnostic_and_keeps_the_global_blend(self) -> None:
        path = (
            ROOT
            / "config"
            / "pid_profiles"
            / "g011_library_v1"
            / "engine_mild_crosswind_final_ils_schedule_screen_v21.json"
        )
        manifest = json.loads(path.read_text(encoding="utf-8"))
        candidate = manifest["profiles"][1]
        overrides = candidate["overrides"]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(manifest["selection_contract"]["requires_strict_tz"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(overrides["geometric_profile_ils_final_blend"], 0.16)
        self.assertEqual(overrides["geometric_profile_ils_final_blend_start_distance_m"], 1200.0)
        self.assertEqual(overrides["geometric_profile_ils_final_blend_full_distance_m"], 250.0)
        self.assertNotIn("geometric_profile_ils_blend", overrides)
        self.assertNotIn("glideslope_vs_gain", overrides)
        self.assertNotIn("max_pitch_command_rate_deg_s", overrides)


if __name__ == "__main__":
    unittest.main()
