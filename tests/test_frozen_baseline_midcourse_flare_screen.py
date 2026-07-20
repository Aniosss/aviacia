from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOFT_FLARE_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "frozen_baseline_midcourse_geometry_soft_flare_screen_v1.json"
)
RECOVERY_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "frozen_baseline_midcourse_geometry_flare_recovery_screen_v1.json"
)
NAVDATA_TCH_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "frozen_baseline_midcourse_navdata_tch_soft_flare_screen_v1.json"
)
VS_INTEGRAL_RESIDUAL_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "frozen_baseline_midcourse_navdata_tch_vs_integral_residual_screen_v1.json"
)
VS_INTEGRAL_RESIDUAL_005_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "frozen_baseline_midcourse_navdata_tch_vs_integral_residual_005_screen_v1.json"
)
HEADWIND_DAMPING_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "calibrated_headwind_vertical_damping_screen_v1.json"
)
HEADWIND_NOMINAL_GAIN_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "calibrated_headwind_damping_nominal_vs_gain_screen_v1.json"
)
HEADWIND_REAL_PROFILE_DAMPER_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "calibrated_headwind_real_profile_damper_screen_v1.json"
)
HEADWIND_SYSTEM_ID_MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "calibrated_headwind_stationary_pitch_system_id_v1.json"
)


class FrozenBaselineMidcourseFlareScreenTests(unittest.TestCase):
    def test_screen_isolated_to_existing_reference_handoff_and_flare_envelope(self) -> None:
        payload = json.loads(SOFT_FLARE_MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(
            profile["base_config"],
            "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json",
        )
        self.assertEqual(0.5, overrides["geometric_profile_ils_blend"])
        self.assertEqual(0.04, overrides["geometric_profile_vs_gain"])
        self.assertEqual(22.0, overrides["flare_radio_altitude_m"])
        self.assertEqual(-1.55, overrides["flare_initial_vs_mps"])
        self.assertEqual(0.4, overrides["flare_min_pitch_command_deg"])
        self.assertFalse(any(key.startswith("pid_") or key.endswith("_kp") for key in overrides))

    def test_recovery_screen_changes_only_flare_nose_up_rate_from_soft_flare_screen(self) -> None:
        soft = json.loads(SOFT_FLARE_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        recovery = json.loads(RECOVERY_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(soft["overrides"])
        expected["flare_pitch_recovery_rate_deg_s"] = 4.0
        self.assertTrue(recovery["diagnostic_only"])
        self.assertTrue(recovery["requires_reference_agreement"])
        self.assertEqual(expected, recovery["overrides"])

    def test_navdata_tch_screen_changes_only_the_source_derived_threshold_height(self) -> None:
        soft = json.loads(SOFT_FLARE_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        navdata_tch = json.loads(NAVDATA_TCH_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(soft["overrides"])
        expected["threshold_crossing_height_m"] = 16.75
        self.assertTrue(navdata_tch["diagnostic_only"])
        self.assertTrue(navdata_tch["requires_reference_agreement"])
        self.assertEqual(expected, navdata_tch["overrides"])

    def test_vs_integral_residual_screen_adds_only_the_bounded_existing_trim_feature(self) -> None:
        navdata_tch = json.loads(NAVDATA_TCH_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        residual = json.loads(VS_INTEGRAL_RESIDUAL_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(navdata_tch["overrides"])
        expected.update(
            {
                "approach_vs_integral_enabled": True,
                "approach_vs_integral_start_distance_m": 3000.0,
                "approach_vs_integral_stop_distance_m": 800.0,
                "approach_vs_integral_gain_deg_per_m": 0.01,
                "approach_vs_integral_limit_m": 10.0,
                "approach_vs_integral_max_abs_pitch_deg": 0.1,
                "approach_vs_integral_deadband_mps": 0.1,
            }
        )
        self.assertTrue(residual["diagnostic_only"])
        self.assertTrue(residual["requires_reference_agreement"])
        self.assertEqual(expected, residual["overrides"])

    def test_vs_integral_residual_midpoint_changes_only_its_authority_ceiling(self) -> None:
        residual = json.loads(VS_INTEGRAL_RESIDUAL_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        midpoint = json.loads(VS_INTEGRAL_RESIDUAL_005_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(residual["overrides"])
        expected["approach_vs_integral_max_abs_pitch_deg"] = 0.05
        self.assertTrue(midpoint["diagnostic_only"])
        self.assertTrue(midpoint["requires_reference_agreement"])
        self.assertEqual(expected, midpoint["overrides"])

    def test_headwind_damping_preserves_calibrated_profile_and_adds_only_anti_hunt_terms(self) -> None:
        navdata_tch = json.loads(NAVDATA_TCH_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        headwind = json.loads(HEADWIND_DAMPING_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(navdata_tch["overrides"])
        expected.update(
            {
                "glideslope_vs_gain": 0.9,
                "pitch_rate_damping_gain": 0.32,
                "vertical_accel_damping_gain_deg_per_mps2": 0.2,
                "vertical_accel_damping_filter_tau_s": 0.25,
                "vertical_accel_damping_max_abs_deg": 0.5,
            }
        )
        self.assertTrue(headwind["diagnostic_only"])
        self.assertTrue(headwind["requires_reference_agreement"])
        self.assertEqual(expected, headwind["overrides"])

    def test_headwind_nominal_gain_screen_changes_only_gain_from_damped_screen(self) -> None:
        damped = json.loads(HEADWIND_DAMPING_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        nominal_gain = json.loads(HEADWIND_NOMINAL_GAIN_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(damped["overrides"])
        expected["glideslope_vs_gain"] = 1.15
        self.assertTrue(nominal_gain["diagnostic_only"])
        self.assertTrue(nominal_gain["requires_reference_agreement"])
        self.assertEqual(expected, nominal_gain["overrides"])

    def test_headwind_real_profile_damper_adds_only_bounded_high_path_recovery(self) -> None:
        damped = json.loads(HEADWIND_DAMPING_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        damper = json.loads(HEADWIND_REAL_PROFILE_DAMPER_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(damped["overrides"])
        expected.update(
            {
                "real_profile_vs_damper_distance_m": 5000.0,
                "real_profile_vs_damper_min_error_m": -20.0,
                "real_profile_vs_damper_max_error_m": -8.0,
                "real_profile_vs_damper_min_ias_mps": 70.0,
                "real_profile_vs_damper_activate_vs_mps": -4.1,
                "real_profile_vs_damper_target_vs_mps": -4.8,
                "real_profile_vs_damper_pitch_ceiling_deg": -2.5,
                "real_profile_vs_damper_max_throttle": 0.1,
                "real_profile_vs_damper_airbrake_cmd_mm": 0.0,
            }
        )
        self.assertTrue(damper["diagnostic_only"])
        self.assertTrue(damper["requires_reference_agreement"])
        self.assertEqual(expected, damper["overrides"])

    def test_headwind_system_id_profile_changes_only_bounded_diagnostic_excitation(self) -> None:
        damped = json.loads(HEADWIND_DAMPING_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]
        system_id = json.loads(HEADWIND_SYSTEM_ID_MANIFEST.read_text(encoding="utf-8"))["profiles"][0]

        expected = dict(damped["overrides"])
        expected.update(
            {
                "system_id_pitch_pulse_enabled": True,
                "system_id_pitch_pulse_amplitude_deg": -0.3,
                "system_id_pitch_pulse_duration_s": 1.0,
                "system_id_pitch_pulse_required_stable_s": 3.0,
                "system_id_pitch_pulse_max_abs_vs_mps": 5.0,
                "system_id_pitch_pulse_min_ias_mps": 67.0,
                "system_id_pitch_pulse_max_ias_mps": 88.0,
                "system_id_pitch_pulse_min_distance_m": 7000.0,
                "system_id_pitch_pulse_max_distance_m": 9000.0,
                "system_id_pitch_pulse_allow_approach": True,
                "system_id_pitch_pulse_hold_base_demand_enabled": True,
                "system_id_pitch_pulse_hold_pre_s": 0.5,
                "system_id_pitch_pulse_hold_post_s": 0.75,
                "system_id_pitch_pulse_max_abs_geometric_error_m": 20.0,
                "system_id_pitch_pulse_max_abs_geometric_error_rate_mps": 0.2,
                "system_id_pitch_pulse_max_abs_base_command_tracking_error_deg": 0.1,
                "system_id_pitch_pulse_require_quasi_stationary": True,
                "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
                "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
                "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
            }
        )
        self.assertTrue(system_id["diagnostic_only"])
        self.assertTrue(system_id["requires_reference_agreement"])
        self.assertEqual(expected, system_id["overrides"])


if __name__ == "__main__":
    unittest.main()
