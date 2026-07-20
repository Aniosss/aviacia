from __future__ import annotations

import json
import unittest
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_staged_search_current_v2" / "manifest.json"


class G011StagedSearchCurrentManifestTests(unittest.TestCase):
    def test_uses_current_frozen_baseline_and_three_group_scoped_candidates(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertEqual(
            payload["baseline_config"],
            "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json",
        )
        self.assertEqual(payload["target_vector"], [spec.key for spec in ADAPTIVE_GAIN_SPECS])
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        self.assertEqual(
            set(profiles),
            {
                "frozen_identity",
                "engine_mild_rebased",
                "engine_severe_rebased",
                "engine_mild_final_axis_recovery_k01",
                "engine_mild_axis_hold_recovery_k02",
                "engine_mild_axis_hold_gain055_k03",
                "engine_mild_axis_hold_gain065_k04",
                "engine_mild_axis_hold_gain055_cross15_k05",
                "engine_mild_axis_hold_gain065_cross15_verticalblend_k07",
                "engine_mild_axis_hold_gain055_cross15_verticalblend_integral_k08",
                "stabilizer_all_rebased",
                "stabilizer_vertical_damped_k09",
                "stabilizer_vertical_damped_gain082_k10",
                "stabilizer_high_sink_rate_limited_k11",
                "stabilizer_high_sink_approach_slew_k12",
                "stabilizer_high_sink_recovery_scale065_k13",
                "stabilizer_high_path_geometry_gain060_k14",
            },
        )
        self.assertEqual(profiles["frozen_identity"]["fault_groups"], ["engine", "stabilizer"])
        self.assertEqual(profiles["engine_mild_rebased"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_severe_rebased"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_mild_final_axis_recovery_k01"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_mild_axis_hold_recovery_k02"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_mild_axis_hold_gain055_k03"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_mild_axis_hold_gain065_k04"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_mild_axis_hold_gain055_cross15_k05"]["fault_groups"], ["engine"])
        self.assertEqual(profiles["engine_mild_axis_hold_gain065_cross15_verticalblend_k07"]["fault_groups"], ["engine"])
        self.assertEqual(
            profiles["engine_mild_axis_hold_gain055_cross15_verticalblend_integral_k08"]["fault_groups"],
            ["engine"],
        )
        self.assertEqual(profiles["stabilizer_all_rebased"]["fault_groups"], ["stabilizer"])
        stabilizer_damped = profiles["stabilizer_vertical_damped_k09"]
        self.assertEqual(stabilizer_damped["fault_groups"], ["stabilizer"])
        self.assertEqual(
            stabilizer_damped["overrides"],
            {
                "glideslope_vs_gain": 0.75,
                "pitch_rate_damping_gain": 0.45,
                "vertical_accel_damping_gain_deg_per_mps2": 0.3,
            },
        )
        stabilizer_midpoint = profiles["stabilizer_vertical_damped_gain082_k10"]
        self.assertEqual(stabilizer_midpoint["fault_groups"], ["stabilizer"])
        self.assertEqual(
            stabilizer_midpoint["overrides"],
            {
                "glideslope_vs_gain": 0.82,
                "pitch_rate_damping_gain": 0.45,
                "vertical_accel_damping_gain_deg_per_mps2": 0.3,
            },
        )
        stabilizer_high_sink = profiles["stabilizer_high_sink_rate_limited_k11"]
        self.assertEqual(stabilizer_high_sink["fault_groups"], ["stabilizer"])
        self.assertEqual(
            stabilizer_high_sink["overrides"],
            {
                "glideslope_vs_gain": 0.82,
                "pitch_rate_damping_gain": 0.45,
                "vertical_accel_damping_gain_deg_per_mps2": 0.3,
                "glideslope_vs_gain_high_rate_start_mps": 3.5,
                "glideslope_vs_gain_high_rate_full_mps": 4.8,
                "glideslope_vs_gain_high_rate_min_scale": 0.3,
                "glideslope_vs_gain_high_rate_disable_below_profile_error_m": 10.0,
                "max_pitch_command_rate_deg_s": 0.55,
            },
        )
        stabilizer_approach_slew = profiles["stabilizer_high_sink_approach_slew_k12"]
        self.assertEqual(stabilizer_approach_slew["fault_groups"], ["stabilizer"])
        self.assertEqual(
            stabilizer_approach_slew["overrides"],
            {
                "glideslope_vs_gain": 0.82,
                "pitch_rate_damping_gain": 0.45,
                "vertical_accel_damping_gain_deg_per_mps2": 0.3,
                "glideslope_vs_gain_high_rate_start_mps": 3.5,
                "glideslope_vs_gain_high_rate_full_mps": 4.8,
                "glideslope_vs_gain_high_rate_min_scale": 0.3,
                "glideslope_vs_gain_high_rate_disable_below_profile_error_m": 10.0,
                "approach_max_pitch_command_rate_deg_s": 0.55,
            },
        )
        stabilizer_recovery = profiles["stabilizer_high_sink_recovery_scale065_k13"]
        self.assertEqual(stabilizer_recovery["fault_groups"], ["stabilizer"])
        self.assertEqual(
            {
                key
                for key, value in stabilizer_recovery["overrides"].items()
                if stabilizer_approach_slew["overrides"].get(key) != value
            },
            {"glideslope_vs_gain_high_rate_min_scale"},
        )
        self.assertEqual(
            stabilizer_recovery["overrides"]["glideslope_vs_gain_high_rate_min_scale"],
            0.65,
        )
        stabilizer_high_path = profiles["stabilizer_high_path_geometry_gain060_k14"]
        self.assertEqual(stabilizer_high_path["fault_groups"], ["stabilizer"])
        self.assertEqual(
            {
                key
                for key, value in stabilizer_high_path["overrides"].items()
                if stabilizer_approach_slew["overrides"].get(key) != value
            },
            {"geometric_profile_vs_gain"},
        )
        self.assertEqual(stabilizer_high_path["overrides"]["geometric_profile_vs_gain"], 0.06)
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles.values()))
        self.assertEqual(profiles["engine_mild_rebased"]["overrides"]["engine_asymmetry_weak_engine"], "auto")
        self.assertAlmostEqual(
            profiles["engine_mild_rebased"]["overrides"]["engine_asymmetry_weak_engine_command_scale"],
            0.904,
        )
        self.assertEqual(profiles["engine_severe_rebased"]["overrides"]["engine_asymmetry_weak_engine"], "auto")
        recovery = profiles["engine_mild_final_axis_recovery_k01"]["overrides"]
        self.assertEqual(recovery["engine_asymmetry_weak_engine"], "auto")
        self.assertAlmostEqual(recovery["final_axis_convergence_near_gain_deg_per_m"], 0.085)
        self.assertTrue(recovery["final_axis_convergence_closure_boost_enabled"])
        self.assertEqual(
            set(recovery),
            {
                "engine_asymmetry_throttle_compensation_enabled",
                "engine_asymmetry_weak_engine",
                "engine_asymmetry_weak_engine_command_scale",
                "final_axis_convergence_near_gain_deg_per_m",
                "final_axis_convergence_closure_boost_enabled",
                "final_axis_convergence_closure_boost_min_lateral_m",
                "final_axis_convergence_closure_boost_max_heading_error_deg",
                "final_axis_convergence_closure_boost_min_rate_mps",
                "final_axis_convergence_closure_boost_min_allowed_rate_mps",
                "final_axis_convergence_closure_boost_deg",
                "final_axis_convergence_closure_boost_near_deg",
            },
        )
        axis_hold = profiles["engine_mild_axis_hold_recovery_k02"]["overrides"]
        self.assertEqual(axis_hold["engine_asymmetry_weak_engine"], "auto")
        self.assertTrue(axis_hold["rudder_control_enabled"])
        self.assertTrue(axis_hold["final_axis_hold_enabled"])
        self.assertEqual(axis_hold["final_axis_hold_distance_m"], 11000.0)
        self.assertEqual(axis_hold["final_axis_hold_cross_track_max_distance_m"], 10000.0)
        self.assertFalse(axis_hold["final_axis_hold_preserve_stronger_existing"])
        self.assertNotIn("geometric_profile_glideslope_deg", axis_hold)
        self.assertNotIn("geometric_profile_altitude_bias_m", axis_hold)
        lateral_only_keys = {
            "final_axis_hold_lateral_gain_deg_per_m",
            "final_axis_hold_cross_track_min_lateral_m",
            "final_axis_hold_cross_track_min_intercept_deg",
            "final_axis_hold_cross_track_max_intercept_deg",
        }
        for name, expected_gain in (
            ("engine_mild_axis_hold_gain055_k03", 0.055),
            ("engine_mild_axis_hold_gain065_k04", 0.065),
            ("engine_mild_axis_hold_gain055_cross15_k05", 0.055),
        ):
            candidate = profiles[name]["overrides"]
            changed = {key for key, value in candidate.items() if axis_hold.get(key) != value}
            self.assertLessEqual(changed, lateral_only_keys)
            self.assertEqual(candidate["final_axis_hold_lateral_gain_deg_per_m"], expected_gain)
            self.assertNotIn("geometric_profile_glideslope_deg", candidate)
            self.assertNotIn("geometric_profile_altitude_bias_m", candidate)
        k03 = profiles["engine_mild_axis_hold_gain055_k03"]["overrides"]
        k04 = profiles["engine_mild_axis_hold_gain065_k04"]["overrides"]
        self.assertEqual(
            {key for key, value in k03.items() if axis_hold.get(key) != value},
            {"final_axis_hold_lateral_gain_deg_per_m"},
        )
        self.assertEqual(
            {key for key, value in k04.items() if axis_hold.get(key) != value},
            {"final_axis_hold_lateral_gain_deg_per_m"},
        )
        k05 = profiles["engine_mild_axis_hold_gain055_cross15_k05"]["overrides"]
        k06 = profiles["engine_mild_axis_hold_gain065_cross15_verticalblend_k07"]["overrides"]
        self.assertEqual(
            {key for key, value in k06.items() if k05.get(key) != value},
            {"final_axis_hold_lateral_gain_deg_per_m", "geometric_profile_ils_final_blend"},
        )
        self.assertEqual(k06["final_axis_hold_lateral_gain_deg_per_m"], 0.065)
        self.assertEqual(k06["geometric_profile_ils_final_blend"], 0.5)
        k08 = profiles["engine_mild_axis_hold_gain055_cross15_verticalblend_integral_k08"]["overrides"]
        self.assertEqual(
            {key for key, value in k08.items() if k05.get(key) != value},
            {
                "geometric_profile_ils_final_blend",
                "approach_vs_integral_enabled",
                "approach_vs_integral_start_distance_m",
                "approach_vs_integral_stop_distance_m",
                "approach_vs_integral_gain_deg_per_m",
                "approach_vs_integral_limit_m",
                "approach_vs_integral_max_abs_pitch_deg",
                "approach_vs_integral_deadband_mps",
            },
        )
        self.assertEqual(k08["geometric_profile_ils_final_blend"], 0.5)
        self.assertTrue(k08["approach_vs_integral_enabled"])
        self.assertEqual(k08["approach_vs_integral_stop_distance_m"], 800.0)
        self.assertEqual(k08["approach_vs_integral_max_abs_pitch_deg"], 0.1)
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
