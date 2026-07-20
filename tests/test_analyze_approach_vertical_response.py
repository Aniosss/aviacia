from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_approach_vertical_response import _load_profiles, replay_approach_command_surface


def record(vertical_speed_mps: float, geometric_altitude_error_m: float | None = None) -> dict:
    return {
        "phase": "APPROACH",
        "state": {"vertical_speed_mps": vertical_speed_mps, "pitch_deg": 0.0, "q_deg_s": 0.0},
        "guidance": {
            "glideslope_target_vs_mps": -4.0,
            "glideslope_ils_target_vs_mps": -4.0,
            "glideslope_nominal_descent_mps": -4.0,
            "pitch_raw_cmd_deg": 0.0,
            "geometric_altitude_error_m": geometric_altitude_error_m,
        },
    }


class ApproachVerticalReplayTests(unittest.TestCase):
    def test_pitch_command_rate_limit_is_replayed_from_simulator_time(self) -> None:
        records = [
            {
                "phase": "APPROACH",
                "sim_time_s": 10.0,
                "state": {"vertical_speed_mps": -1.0, "pitch_deg": 0.0, "q_deg_s": 0.0},
                "guidance": {"glideslope_target_vs_mps": 0.0},
                "command": {"elevator_cmd_g": 0.0},
            },
            {
                "phase": "APPROACH",
                "sim_time_s": 10.5,
                "state": {"vertical_speed_mps": -1.0, "pitch_deg": 0.0, "q_deg_s": 0.0},
                "guidance": {"glideslope_target_vs_mps": -4.0},
                "command": {"elevator_cmd_g": 0.0},
            },
        ]
        result = replay_approach_command_surface(
            records,
            {"glideslope_vs_gain": 1.0, "max_pitch_command_rate_deg_s": 1.0},
        )
        self.assertEqual(1, result["command_slew_limited_ticks"])
        self.assertAlmostEqual(0.5, result["command_min_deg"])

    def test_approach_only_pitch_rate_limit_preserves_global_rate_before_final(self) -> None:
        records = [
            {
                "phase": "APPROACH",
                "sim_time_s": 10.0,
                "state": {"vertical_speed_mps": -1.0, "pitch_deg": 0.0, "q_deg_s": 0.0},
                "guidance": {"glideslope_target_vs_mps": 0.0},
            },
            {
                "phase": "APPROACH",
                "sim_time_s": 10.5,
                "state": {"vertical_speed_mps": -1.0, "pitch_deg": 0.0, "q_deg_s": 0.0},
                "guidance": {"glideslope_target_vs_mps": -4.0},
            },
        ]
        result = replay_approach_command_surface(
            records,
            {
                "glideslope_vs_gain": 1.0,
                "max_pitch_command_rate_deg_s": 4.0,
                "approach_max_pitch_command_rate_deg_s": 1.0,
            },
        )

        self.assertEqual(1, result["command_slew_limited_ticks"])
        self.assertAlmostEqual(0.5, result["command_min_deg"])

    def test_high_rate_schedule_reduces_only_outside_the_rate_envelope(self) -> None:
        config = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "glideslope_vs_gain_high_rate_start_mps": 4.0,
            "glideslope_vs_gain_high_rate_full_mps": 7.0,
            "glideslope_vs_gain_high_rate_min_scale": 0.5,
        }

        report = replay_approach_command_surface([record(-3.0), record(-7.0)], config)

        self.assertEqual(report["sample_count"], 2)
        self.assertAlmostEqual(report["effective_vs_gain_max"], 1.0)
        self.assertAlmostEqual(report["effective_vs_gain_min"], 0.5)
        self.assertAlmostEqual(report["command_max_deg"], 1.5)

    def test_non_approach_rows_are_excluded(self) -> None:
        report = replay_approach_command_surface([{"phase": "INTERCEPT"}], {})

        self.assertEqual(report["sample_count"], 0)
        self.assertIsNone(report["command_peak_to_peak_deg"])

    def test_flat_collector_snapshot_schema_is_supported(self) -> None:
        report = replay_approach_command_surface(
            [
                {
                    "phase": "APPROACH",
                    "vertical_speed_mps": -4.0,
                    "pitch_deg": 0.0,
                    "q_deg_s": 0.0,
                    "glideslope_target_vs_mps": -4.0,
                    "glideslope_ils_target_vs_mps": -4.0,
                    "glideslope_nominal_descent_mps": -4.0,
                    "geometric_error_m": 0.0,
                }
            ],
            {"approach_pitch_base_deg": 0.0, "glideslope_vs_gain": 1.0},
        )

        self.assertEqual(report["sample_count"], 1)
        self.assertEqual(report["command_peak_to_peak_deg"], 0.0)

    def test_current_collector_schema_uses_raw_guidance_fallback(self) -> None:
        report = replay_approach_command_surface(
            [
                {
                    "phase": "APPROACH",
                    "state": {"vertical_speed_mps": -4.0, "pitch_deg": 0.0, "q_deg_s": 0.0},
                    "guidance": {},
                    "errors": {"geometric_error_m": -12.0},
                    "command": {"pitch_cmd_deg": -1.0},
                    "raw": "gsvt=-4.20 gsvils=-4.00 gsvgeo=-4.40 praw=-1.00",
                }
            ],
            {"approach_pitch_base_deg": 0.0, "glideslope_vs_gain": 1.0},
        )

        self.assertEqual(report["sample_count"], 1)
        self.assertAlmostEqual(report["target_vs_min_mps"], -4.0)
        self.assertEqual(report["recorded_raw_command_peak_to_peak_deg"], 0.0)

    def test_final_above_profile_guard_uses_current_collector_distance_and_error(self) -> None:
        high_path_record = record(-4.0, -20.0)
        high_path_record["state"]["distance_to_threshold_m"] = 2000.0
        report = replay_approach_command_surface(
            [high_path_record],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "geometric_glideslope_enabled": True,
                "final_above_profile_guard_distance_m": 2500.0,
                "final_above_profile_guard_error_m": 12.0,
                "final_above_profile_target_vs_mps": -4.75,
                "final_above_profile_guard_blend_width_m": 16.0,
            },
        )

        self.assertEqual(report["final_above_profile_guard_ticks"], 1)
        self.assertAlmostEqual(report["target_vs_min_mps"], -4.375)

    def test_approach_oversink_guard_only_lifts_a_high_path_fast_sink(self) -> None:
        guarded = record(-5.2, -12.0)
        guarded["state"].update({"distance_to_threshold_m": 3000.0, "q_deg_s": 0.0})
        report = replay_approach_command_surface(
            [guarded],
            {
                "approach_pitch_base_deg": -0.75,
                "glideslope_vs_gain": 0.9,
                "approach_geometric_oversink_guard_enabled": True,
                "approach_geometric_oversink_guard_distance_m": 6000.0,
                "approach_geometric_oversink_guard_high_path_error_m": 8.0,
                "approach_geometric_oversink_guard_margin_mps": 0.35,
                "approach_geometric_oversink_guard_gain_deg_per_mps": 0.65,
                "approach_geometric_oversink_guard_max_pitch_deg": 1.0,
            },
        )

        self.assertEqual(report["approach_geometric_oversink_guard_ticks"], 1)
        self.assertGreaterEqual(report["command_min_deg"], 0.0)

    def test_below_path_gate_restores_frozen_vertical_speed_feedback(self) -> None:
        config = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "glideslope_vs_gain_high_rate_start_mps": 4.0,
            "glideslope_vs_gain_high_rate_full_mps": 7.0,
            "glideslope_vs_gain_high_rate_min_scale": 0.5,
            "glideslope_vs_gain_high_rate_disable_below_profile_error_m": 10.0,
        }

        report = replay_approach_command_surface([record(-7.0, 5.0), record(-7.0, 12.0)], config)

        self.assertAlmostEqual(report["effective_vs_gain_min"], 0.5)
        self.assertAlmostEqual(report["effective_vs_gain_max"], 1.0)

    def test_above_path_gate_restores_high_path_vertical_speed_feedback(self) -> None:
        config = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "glideslope_vs_gain_high_rate_start_mps": 4.0,
            "glideslope_vs_gain_high_rate_full_mps": 7.0,
            "glideslope_vs_gain_high_rate_min_scale": 0.5,
            "glideslope_vs_gain_high_rate_disable_above_profile_error_m": -8.0,
        }

        report = replay_approach_command_surface([record(-7.0, -5.0), record(-7.0, -12.0)], config)

        self.assertAlmostEqual(report["effective_vs_gain_min"], 0.5)
        self.assertAlmostEqual(report["effective_vs_gain_max"], 1.0)

    def test_low_path_geometry_guard_reduces_ils_weight_smoothly(self) -> None:
        config = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "geometric_profile_ils_blend": 1.0,
            "geometric_profile_vs_gain": 0.025,
            "geometric_profile_vs_correction_limit_mps": 6.0,
            "low_path_geometry_blend_guard_enabled": True,
            "low_path_geometry_blend_guard_start_error_m": 10.0,
            "low_path_geometry_blend_guard_full_error_m": 30.0,
            "low_path_geometry_blend_guard_min_ils_blend": 0.08,
        }
        low_path_record = record(-4.0, 30.0)
        low_path_record["guidance"]["glideslope_ils_target_vs_mps"] = -7.0

        report = replay_approach_command_surface([low_path_record], config)

        self.assertEqual(report["low_path_geometry_guard_ticks"], 1)
        self.assertAlmostEqual(report["effective_ils_blend_min"], 0.08)
        self.assertAlmostEqual(report["target_vs_max_mps"], -3.55)

    def test_high_path_geometry_guard_preserves_final_ils_when_it_requests_more_sink(self) -> None:
        upstream = record(-4.0, -20.0)
        upstream["guidance"]["glideslope_ils_target_vs_mps"] = -3.5
        upstream["guidance"]["glideslope_geometric_target_vs_mps"] = -4.5
        final = record(-4.0, -20.0)
        final["guidance"]["glideslope_ils_target_vs_mps"] = -5.5
        final["guidance"]["glideslope_geometric_target_vs_mps"] = -4.5

        report = replay_approach_command_surface(
            [upstream, final],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "geometric_profile_ils_blend": 1.0,
                "geometric_profile_vs_gain": 0.025,
                "high_path_geometry_blend_guard_enabled": True,
                "high_path_geometry_blend_guard_start_error_m": 10.0,
                "high_path_geometry_blend_guard_full_error_m": 20.0,
                "high_path_geometry_blend_guard_min_ils_blend": 0.2,
            },
        )

        self.assertEqual(report["high_path_geometry_guard_ticks"], 1)
        self.assertAlmostEqual(report["target_vs_max_mps"], -4.3)
        self.assertAlmostEqual(report["target_vs_min_mps"], -5.5)

    def test_final_ils_schedule_returns_to_ils_before_the_terminal_gate(self) -> None:
        early = record(-4.0, -12.0)
        early["state"]["distance_to_threshold_m"] = 1500.0
        terminal = record(-4.0, -12.0)
        terminal["state"]["distance_to_threshold_m"] = 250.0
        for row in (early, terminal):
            row["guidance"]["glideslope_ils_target_vs_mps"] = -3.8
            row["guidance"]["glideslope_geometric_target_vs_mps"] = -4.2

        report = replay_approach_command_surface(
            [early, terminal],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "geometric_profile_ils_blend": 0.6,
                "geometric_profile_ils_final_blend": 1.0,
                "geometric_profile_ils_final_blend_start_distance_m": 1200.0,
                "geometric_profile_ils_final_blend_full_distance_m": 400.0,
            },
        )

        self.assertAlmostEqual(report["effective_ils_blend_min"], 0.6)
        self.assertAlmostEqual(report["effective_ils_blend_max"], 1.0)
        self.assertAlmostEqual(report["target_vs_min_mps"], -3.9376)
        self.assertAlmostEqual(report["target_vs_max_mps"], -3.8)

    def test_geometric_target_is_recomputed_for_a_profile_gain_override(self) -> None:
        sample = record(-4.0, -10.0)
        sample["guidance"]["glideslope_geometric_target_vs_mps"] = -4.25
        sample["guidance"].pop("glideslope_nominal_descent_mps")
        sample["state"]["ground_speed_mps"] = 76.4

        report = replay_approach_command_surface(
            [sample],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "geometric_profile_ils_blend": 0.0,
                "geometric_profile_vs_gain": 0.04,
            },
        )

        self.assertAlmostEqual(report["target_vs_min_mps"], -4.40395, places=4)

    def test_ils_target_is_recomputed_for_a_near_gain_only_profile_override(self) -> None:
        sample = record(-4.0, -9.0)
        sample["state"]["distance_to_threshold_m"] = 1000.0
        sample["errors"] = {"glideslope_dots": 0.5}
        frozen = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "geometric_profile_ils_blend": 1.0,
            "glideslope_vs_error_gain_mps_per_dot": 1.25,
            "glideslope_vs_error_gain_near_mps_per_dot": 0.85,
            "glideslope_vs_error_gain_far_distance_m": 6000.0,
            "glideslope_vs_error_gain_near_distance_m": 800.0,
            "glideslope_error_deadband_dots": 0.05,
        }
        stronger_near = dict(frozen, glideslope_vs_error_gain_near_mps_per_dot=1.15)

        frozen_report = replay_approach_command_surface([sample], frozen)
        stronger_report = replay_approach_command_surface([sample], stronger_near)

        self.assertEqual(frozen_report["ils_target_recomputed_ticks"], 1)
        self.assertEqual(stronger_report["ils_target_recomputed_ticks"], 1)
        self.assertLess(stronger_report["target_vs_min_mps"], frozen_report["target_vs_min_mps"] - 0.1)
        self.assertLess(stronger_report["command_min_deg"], frozen_report["command_min_deg"] - 0.1)

    def test_ils_input_filter_smooths_only_a_time_varying_raw_deviation(self) -> None:
        first = record(-4.0, 0.0)
        second = record(-4.0, 0.0)
        first["sim_time_s"] = 10.0
        second["sim_time_s"] = 11.0
        first["errors"] = {"glideslope_dots": 0.0}
        second["errors"] = {"glideslope_dots": 1.0}
        config = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "geometric_profile_ils_blend": 1.0,
            "glideslope_vs_error_gain_mps_per_dot": 1.0,
            "glideslope_error_filter_enabled": True,
            "glideslope_error_filter_tau_s": 1.0,
        }

        report = replay_approach_command_surface([first, second], config)

        self.assertEqual(report["glideslope_error_filter_active_ticks"], 2)
        self.assertAlmostEqual(report["glideslope_raw_error_peak_to_peak_dots"], 1.0)
        self.assertLess(report["glideslope_filtered_error_peak_to_peak_dots"], 0.7)
        self.assertGreater(report["command_min_deg"], -1.0)

    def test_disabled_ils_input_filter_preserves_raw_target(self) -> None:
        first = record(-4.0, 0.0)
        second = record(-4.0, 0.0)
        first["sim_time_s"] = 10.0
        second["sim_time_s"] = 11.0
        first["errors"] = {"glideslope_dots": 0.0}
        second["errors"] = {"glideslope_dots": 1.0}

        report = replay_approach_command_surface(
            [first, second],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "geometric_profile_ils_blend": 1.0,
                "glideslope_vs_error_gain_mps_per_dot": 1.0,
                "glideslope_error_filter_enabled": False,
                "glideslope_error_filter_tau_s": 1.0,
            },
        )

        self.assertEqual(report["glideslope_error_filter_active_ticks"], 0)
        self.assertAlmostEqual(report["glideslope_filtered_error_peak_to_peak_dots"], 1.0)
        self.assertAlmostEqual(report["command_min_deg"], -1.0)

    def test_vertical_acceleration_damping_is_replayed_from_state_history(self) -> None:
        first = record(-4.0)
        first["sim_time_s"] = 10.0
        second = record(-6.0)
        second["sim_time_s"] = 11.0
        config = {
            "approach_pitch_base_deg": 0.0,
            "glideslope_vs_gain": 1.0,
            "vertical_accel_damping_gain_deg_per_mps2": 0.5,
            "vertical_accel_damping_filter_tau_s": 0.0,
            "vertical_accel_damping_max_abs_deg": 2.0,
        }

        report = replay_approach_command_surface([first, second], config)

        self.assertAlmostEqual(report["vertical_accel_damping_min_deg"], 0.0)
        self.assertAlmostEqual(report["vertical_accel_damping_max_deg"], 1.0)
        self.assertAlmostEqual(report["command_max_deg"], 3.0)

    def test_approach_vs_lead_is_replayed_only_for_accelerating_sink(self) -> None:
        first = record(-4.0)
        first["sim_time_s"] = 10.0
        second = record(-5.0)
        second["sim_time_s"] = 11.0

        report = replay_approach_command_surface(
            [first, second],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "approach_vs_lead_enabled": True,
                "approach_vs_lead_time_s": 0.3,
                "approach_vs_lead_max_correction_mps": 0.5,
            },
        )

        self.assertAlmostEqual(report["pitch_terms"]["approach_vs_lead"]["max_deg"], 0.3)
        self.assertAlmostEqual(report["command_max_deg"], 1.3)

    def test_vs_feedback_filter_smooths_recovery_only_after_a_timestamped_sample(self) -> None:
        first = record(-4.0)
        first["sim_time_s"] = 10.0
        recovery = record(-2.0)
        recovery["sim_time_s"] = 11.0

        report = replay_approach_command_surface(
            [first, recovery],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "approach_vs_feedback_filter_enabled": True,
                "approach_vs_feedback_filter_tau_s": 1.0,
                "approach_vs_feedback_filter_oversink_margin_mps": 0.5,
            },
        )

        self.assertEqual(report["approach_vs_feedback_filter_active_ticks"], 2)
        self.assertEqual(report["approach_vs_feedback_filter_oversink_bypass_ticks"], 0)
        self.assertAlmostEqual(report["command_min_deg"], -1.0)

    def test_vs_feedback_filter_bypasses_a_fast_sink(self) -> None:
        first = record(-4.0)
        first["sim_time_s"] = 10.0
        oversink = record(-6.0)
        oversink["sim_time_s"] = 11.0

        report = replay_approach_command_surface(
            [first, oversink],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "approach_vs_feedback_filter_enabled": True,
                "approach_vs_feedback_filter_tau_s": 1.0,
                "approach_vs_feedback_filter_oversink_margin_mps": 0.5,
            },
        )

        self.assertEqual(report["approach_vs_feedback_filter_active_ticks"], 2)
        self.assertEqual(report["approach_vs_feedback_filter_oversink_bypass_ticks"], 1)
        self.assertAlmostEqual(report["command_max_deg"], 2.0)

    def test_vs_feedback_filter_blends_before_full_oversink_bypass(self) -> None:
        first = record(-4.0)
        first["sim_time_s"] = 10.0
        moderate_oversink = record(-5.0)
        moderate_oversink["sim_time_s"] = 11.0

        report = replay_approach_command_surface(
            [first, moderate_oversink],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "approach_vs_feedback_filter_enabled": True,
                "approach_vs_feedback_filter_tau_s": 1.0,
                "approach_vs_feedback_filter_oversink_margin_mps": 0.5,
                "approach_vs_feedback_filter_oversink_blend_width_mps": 1.0,
            },
        )

        self.assertEqual(report["approach_vs_feedback_filter_oversink_bypass_ticks"], 1)
        self.assertAlmostEqual(report["approach_vs_feedback_filter_oversink_raw_weight_max"], 0.5)
        self.assertAlmostEqual(report["command_max_deg"], 0.75)

    def test_approach_vs_integral_replays_a_bounded_sequence_timed_residual(self) -> None:
        records = []
        for sequence in (20, 40, 60):
            sample = record(-4.0)
            sample["seq"] = sequence
            sample["state"]["distance_to_threshold_m"] = 1200.0
            sample["guidance"]["glideslope_target_vs_mps"] = -4.5
            records.append(sample)

        report = replay_approach_command_surface(
            records,
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "offline_replay_sequence_rate_hz": 20.0,
                "approach_vs_integral_enabled": True,
                "approach_vs_integral_start_distance_m": 1500.0,
                "approach_vs_integral_stop_distance_m": 800.0,
                "approach_vs_integral_gain_deg_per_m": 0.1,
                "approach_vs_integral_limit_m": 2.0,
                "approach_vs_integral_max_abs_pitch_deg": 0.15,
            },
        )

        self.assertEqual(report["replay_time_sources"]["sequence_derived"], 3)
        self.assertEqual(report["approach_vs_integral_active_ticks"], 2)
        self.assertAlmostEqual(report["approach_vs_integral_min_deg"], -0.1)
        self.assertAlmostEqual(report["command_min_deg"], -0.6)

    def test_target_vs_governor_replays_the_live_reference_slew_limit(self) -> None:
        first = record(-4.0)
        first["sim_time_s"] = 10.0
        second = record(-4.0)
        second["sim_time_s"] = 11.0
        second["guidance"]["glideslope_target_vs_mps"] = -6.0
        second["guidance"]["glideslope_ils_target_vs_mps"] = -6.0

        report = replay_approach_command_surface(
            [first, second],
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "approach_target_vs_governor_enabled": True,
                "approach_target_vs_rate_limit_mps2": 0.25,
            },
        )

        self.assertEqual(report["target_vs_governor_limited_ticks"], 1)
        self.assertAlmostEqual(report["target_vs_min_mps"], -4.25)
        self.assertAlmostEqual(report["command_min_deg"], -0.25)

    def test_pitch_term_summary_preserves_additive_command_components(self) -> None:
        sample = record(-5.0)
        sample["state"]["pitch_deg"] = 2.0
        sample["state"]["q_deg_s"] = -1.0
        sample["guidance"]["intercept_high_path_recovery_pitch_assist_deg"] = 0.4
        report = replay_approach_command_surface(
            [sample],
            {
                "approach_pitch_base_deg": -0.5,
                "glideslope_vs_gain": 1.0,
                "pitch_attitude_damping_gain": 0.1,
                "pitch_rate_damping_gain": 0.2,
            },
        )

        terms = report["pitch_terms"]
        self.assertAlmostEqual(terms["base"]["min_deg"], -0.5)
        self.assertAlmostEqual(terms["vs_feedback"]["min_deg"], 1.0)
        self.assertAlmostEqual(terms["attitude_damping"]["min_deg"], -0.2)
        self.assertAlmostEqual(terms["pitch_rate_damping"]["min_deg"], 0.2)
        self.assertAlmostEqual(terms["high_path_recovery"]["min_deg"], 0.4)
        self.assertAlmostEqual(report["command_min_deg"], 0.9)

    def test_profile_loader_accepts_runtime_config_for_identity_profile(self) -> None:
        payload = {
            "profiles": [
                {
                    "name": "identity",
                    "config": "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json",
                    "overrides": {},
                }
            ]
        }
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "profiles.json"
            manifest.write_text(json.dumps(payload), encoding="utf-8")
            profiles = _load_profiles(manifest)

        self.assertIn("identity", profiles)
        self.assertEqual(profiles["identity"]["glideslope_vs_gain"], 1.15)

    def test_rate_schedule_manifest_is_diagnostic_and_isolated(self) -> None:
        root = Path(__file__).resolve().parents[1]
        payload = json.loads(
            (root / "config/pid_profiles/g011_approach_high_rate_vs_schedule_probe_v1.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = payload["profiles"]

        self.assertEqual(
            [profile["name"] for profile in profiles],
            [
                "frozen_identity",
                "approach_high_rate_vs_schedule_065",
                "approach_high_rate_vs_schedule_065_below_path_recovery",
            ],
        )
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(profiles[0]["overrides"], {})
        self.assertEqual(
            profiles[1]["overrides"],
            {
                "glideslope_vs_gain_high_rate_start_mps": 4.0,
                "glideslope_vs_gain_high_rate_full_mps": 7.0,
                "glideslope_vs_gain_high_rate_min_scale": 0.65,
            },
        )
        self.assertEqual(
            profiles[2]["overrides"],
            {
                "glideslope_vs_gain_high_rate_start_mps": 4.0,
                "glideslope_vs_gain_high_rate_full_mps": 7.0,
                "glideslope_vs_gain_high_rate_min_scale": 0.65,
                "glideslope_vs_gain_high_rate_disable_below_profile_error_m": 10.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
