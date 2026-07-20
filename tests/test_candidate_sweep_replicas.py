from __future__ import annotations

import json
import tempfile
import unittest
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch

from scripts.run_pid_candidate_sweep import (
    _aggregate_replica_candidate,
    _choose_best_candidate,
    _diagnose_collect_result,
    _large_offset_routing_enabled,
    _load_profiles,
    _replica_acceptance_still_possible,
    _requires_full_safety_replica_series,
    _select_scenario_pairs,
    _select_profiles,
    _vertical_oscillation_gate_config,
)
from scripts.reanalyze_profile_results import _resolve_nav_runtime_status, reanalyze_profile_results


def replica(*, accepted: bool, score: float | None, collect_ok: bool = True) -> dict:
    result = {
        "profile": "candidate",
        "config": "config/pid.json",
        "collect_ok": collect_ok,
        "quality": {"accepted": accepted},
        "neural_pid_objective": {"total_loss": 10.0 if accepted else 100.0},
    }
    if score is not None:
        result["score"] = {"score": score}
    return result


class CandidateSweepReplicaTests(unittest.TestCase):
    def test_profile_level_reference_requirement_tightens_empty_manifest_contract(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            manifest = Path(temp_dir) / "profiles.json"
            manifest.write_text(
                json.dumps(
                    {
                        "profiles": [
                            {
                                "name": "reference_guarded",
                                "diagnostic_only": True,
                                "requires_reference_agreement": True,
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )

            profiles = _load_profiles(manifest)

        self.assertTrue(profiles[0]["requires_reference_agreement"])

    def test_exact_scenario_name_preserves_catalog_index(self) -> None:
        scenarios = [{"name": "old_validation"}, {"name": "replacement_test"}]

        selected, names = _select_scenario_pairs(
            scenarios,
            start=0,
            limit=1,
            only_scenario_name=["replacement_test"],
        )

        self.assertEqual(["replacement_test"], names)
        self.assertEqual([(1, {"name": "replacement_test"})], selected)

    def test_exact_scenario_name_rejects_unknown_name(self) -> None:
        with self.assertRaisesRegex(ValueError, "not in the catalog"):
            _select_scenario_pairs(
                [{"name": "known"}],
                start=0,
                limit=1,
                only_scenario_name=["missing"],
            )

    def test_exact_profile_selection_disables_unrelated_large_offset_routing(self) -> None:
        args = SimpleNamespace(
            disable_large_offset_profile_routing=False,
            large_offset_profiles="large_offset_profiles.json",
            only_profile=["candidate"],
        )

        self.assertFalse(_large_offset_routing_enabled(args))

    def test_reanalysis_uses_episode_nav_sidecar_when_legacy_result_has_no_path(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            episode = Path(tmp) / "episode"
            episode.mkdir()
            telemetry = episode / "telemetry.jsonl"
            telemetry.write_text("{}\n", encoding="utf-8")
            nav = episode / "nav_runtime_status_samples.json"
            nav.write_text("[]\n", encoding="utf-8")

            resolved = _resolve_nav_runtime_status({}, telemetry=telemetry, input_path=Path(tmp) / "profile_results.json")

            self.assertEqual(resolved, nav)

    def test_reanalysis_rebuilds_reference_gate_without_mutating_source(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text(
                "\n".join(
                    json.dumps(item)
                    for item in [
                        {
                            "phase": "APPROACH",
                            "errors": {"glideslope_dots": -0.2, "geometric_error_m": 1.0, "real_geometric_error_m": 1.0},
                            "state": {"distance_to_threshold_m": 800.0, "radio_altitude_m": 100.0, "weight_on_wheels": False},
                        },
                        {
                            "phase": "APPROACH",
                            "errors": {"glideslope_dots": -0.2, "geometric_error_m": 1.0, "real_geometric_error_m": 1.0},
                            "state": {"distance_to_threshold_m": 250.0, "radio_altitude_m": 30.0, "weight_on_wheels": False},
                        },
                        {
                            "phase": "FLARE",
                            "errors": {"glideslope_dots": -2.0, "geometric_error_m": 1.0, "real_geometric_error_m": 1.0},
                            "state": {"distance_to_threshold_m": 0.0, "weight_on_wheels": False},
                        },
                    ]
                )
                + "\n",
                encoding="utf-8",
            )
            source = root / "profile_results.json"
            original = [
                {
                    "scenario": {"name": "reanalysis_fixture"},
                    "selection_policy": "accepted_then_score",
                    "reproducibility": {"replica_policy_satisfied": True},
                    "candidate_results": [
                        {
                            "profile": "candidate",
                            "replicas": [
                                {
                                    "replica_index": 1,
                                    "telemetry_jsonl": str(telemetry),
                                    "collect_ok": True,
                                    "quality": {"accepted": True},
                                    "score": {"score": 1.0},
                                    "neural_pid_objective": {"total_loss": 1.0},
                                    "reference_agreement": {"diagnosis": "geometric_profile_ok_but_cockpit_ils_off"},
                                }
                            ],
                            "replica_summary": {
                                "required_accepted": 1,
                                "reference_agreement_required": True,
                                "training_eligibility_reason": "accepted_replicas",
                            },
                        }
                    ],
                }
            ]
            source.write_text(json.dumps(original), encoding="utf-8")

            rows, summary = reanalyze_profile_results(source)

            self.assertEqual(json.loads(source.read_text(encoding="utf-8")), original)
            self.assertTrue(rows[0]["best_quality_accepted"])
            self.assertFalse(rows[0]["usable_for_supervised_training"])
            self.assertEqual(rows[0]["label_quality"], "reference_reanalysis_only")
            self.assertEqual(rows[0]["candidate_results"][0]["replica_summary"]["accepted"], 1)
            self.assertEqual(summary["evaluator_schema_version"], 5)

    def test_reanalysis_can_refresh_execution_evaluation_only_in_derivative(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("{}\n", encoding="utf-8")
            source = root / "profile_results.json"
            original = [
                {
                    "scenario": {"name": "refresh_fixture"},
                    "selection_policy": "accepted_then_score",
                    "reproducibility": {"replica_policy_satisfied": True},
                    "candidate_results": [
                        {
                            "profile": "candidate",
                            "replicas": [
                                {
                                    "replica_index": 1,
                                    "telemetry_jsonl": str(telemetry),
                                    "collect_ok": True,
                                    "quality": {"accepted": False},
                                    "score": {"score": 9.0},
                                    "neural_pid_objective": {"total_loss": 9.0},
                                    "reference_agreement": {"diagnosis": "reference_agreement_ok"},
                                }
                            ],
                            "replica_summary": {
                                "required_accepted": 1,
                                "reference_agreement_required": True,
                                "training_eligibility_reason": "accepted_replicas",
                            },
                        }
                    ],
                }
            ]
            source.write_text(json.dumps(original), encoding="utf-8")
            refreshed_replica = dict(original[0]["candidate_results"][0]["replicas"][0])
            refreshed_replica.update(
                {
                    "quality": {"accepted": True, "selection_accepted": True},
                    "score": {"score": 1.0},
                    "neural_pid_objective": {"total_loss": 1.0},
                    "reference_agreement": {"diagnosis": "reference_agreement_ok"},
                }
            )

            with patch(
                "scripts.reanalyze_profile_results._recompute_replica_execution",
                return_value=refreshed_replica,
            ) as refresh:
                rows, summary = reanalyze_profile_results(source, refresh_execution_evaluation=True)

            self.assertEqual(json.loads(source.read_text(encoding="utf-8")), original)
            self.assertEqual(refresh.call_count, 1)
            self.assertTrue(rows[0]["best_quality_accepted"])
            self.assertTrue(summary["execution_evaluation_refreshed"])

    def test_right_engine_flare_screen_isolated_from_pid_k_and_ground_controls(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/g011_engine_right_flare_energy_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )

        profiles = manifest["profiles"]
        allowed_overrides = {
            "geometric_profile_ils_blend",
            "flare_radio_altitude_m",
            "flare_initial_vs_mps",
            "flare_touchdown_vs_mps",
            "flare_vs_gain",
            "flare_pitch_base_deg",
            "flare_max_pitch_command_deg",
        }

        self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
        self.assertEqual(manifest["selection_contract"]["evaluation_scope"], "approach_and_first_touchdown_only")
        self.assertFalse(manifest["selection_contract"]["ground_steering_scored"])
        self.assertEqual(manifest["scope"]["engine_asymmetry_side"], "right")
        self.assertEqual({profile["base_config"] for profile in profiles}, {
            "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_01.json"
        })
        self.assertTrue(all(set(profile["overrides"]).issubset(allowed_overrides) for profile in profiles))
        self.assertEqual(
            {profile["overrides"]["geometric_profile_ils_blend"] for profile in profiles},
            {0.08},
        )
        self.assertEqual(profiles[0]["overrides"], {"geometric_profile_ils_blend": 0.08})
        self.assertEqual(
            [profile["overrides"]["flare_radio_altitude_m"] for profile in profiles[1:]],
            [18.0, 22.0],
        )

    def test_right_engine_soft_flare_validation_repeats_the_screened_candidate_exactly(self) -> None:
        root = Path(__file__).resolve().parents[1]
        screen = json.loads(
            (root / "config/pid_profiles/g011_engine_right_flare_energy_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )
        validation = json.loads(
            (root / "config/pid_profiles/g011_engine_right_flare_soft_validation_v1.json").read_text(
                encoding="utf-8"
            )
        )

        screened = screen["profiles"][2]
        candidate = validation["profiles"][0]

        self.assertEqual(candidate["base_config"], screened["base_config"])
        self.assertEqual(candidate["overrides"], screened["overrides"])
        self.assertTrue(validation["selection_contract"]["requires_three_replicas_for_promotion"])
        self.assertTrue(validation["selection_contract"]["requires_reference_agreement"])
        self.assertFalse(validation["selection_contract"]["ground_steering_scored"])

    def test_right_engine_final_lateral_screen_changes_only_bounded_lateral_authority(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/g011_engine_right_final_lateral_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )

        profiles = manifest["profiles"]
        baseline = profiles[0]["overrides"]
        lateral_keys = {
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_max_correction_deg",
            "final_axis_convergence_near_min_correction_deg",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_enabled",
            "final_axis_convergence_closure_boost_min_lateral_m",
            "final_axis_convergence_closure_boost_max_heading_error_deg",
            "final_axis_convergence_closure_boost_min_rate_mps",
            "final_axis_convergence_closure_boost_min_allowed_rate_mps",
            "final_axis_convergence_closure_boost_deg",
            "final_axis_convergence_closure_boost_near_deg",
        }

        self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
        self.assertFalse(manifest["selection_contract"]["ground_steering_scored"])
        self.assertFalse(manifest["selection_contract"]["ground_deceleration_parameters_changed"])
        self.assertEqual({profile["base_config"] for profile in profiles}, {
            "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_01.json"
        })
        self.assertEqual(profiles[0]["overrides"], {
            "geometric_profile_ils_blend": 0.08,
            "flare_radio_altitude_m": 22.0,
            "flare_initial_vs_mps": -1.4,
            "flare_touchdown_vs_mps": -0.5,
            "flare_vs_gain": 1.25,
            "flare_pitch_base_deg": 1.35,
            "flare_max_pitch_command_deg": 4.2,
        })
        for profile in profiles[1:]:
            unchanged = {
                key: value
                for key, value in profile["overrides"].items()
                if key not in lateral_keys
            }
            self.assertEqual(unchanged, baseline)
            self.assertTrue(set(profile["overrides"]) - set(baseline) <= lateral_keys)

    def test_right_engine_latch_screen_changes_only_lateral_latch_and_authority(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/g011_engine_right_final_lateral_latch_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )

        profiles = manifest["profiles"]
        baseline = profiles[0]["overrides"]
        lateral_keys = {
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_max_correction_deg",
            "final_axis_convergence_near_min_correction_deg",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_release_lateral_m",
            "final_axis_convergence_latched_max_correction_deg",
            "final_axis_convergence_latched_blend_weight",
            "final_axis_convergence_closure_boost_enabled",
            "final_axis_convergence_closure_boost_min_lateral_m",
            "final_axis_convergence_closure_boost_max_heading_error_deg",
            "final_axis_convergence_closure_boost_min_rate_mps",
            "final_axis_convergence_closure_boost_min_allowed_rate_mps",
            "final_axis_convergence_closure_boost_deg",
            "final_axis_convergence_closure_boost_near_deg",
        }

        self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
        self.assertEqual(manifest["selection_contract"]["evaluation_scope"], "approach_and_first_touchdown_only")
        self.assertFalse(manifest["selection_contract"]["ground_steering_scored"])
        self.assertFalse(manifest["selection_contract"]["ground_deceleration_parameters_changed"])
        self.assertEqual({profile["base_config"] for profile in profiles}, {
            "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_01.json"
        })
        for profile in profiles[1:]:
            unchanged = {
                key: value
                for key, value in profile["overrides"].items()
                if key not in lateral_keys
            }
            self.assertEqual(unchanged, {
                key: value for key, value in baseline.items() if key not in lateral_keys
            })
            self.assertTrue(set(profile["overrides"]) - set(baseline) <= lateral_keys)
        self.assertEqual(profiles[1]["overrides"]["final_axis_convergence_latch_capture_lateral_m"], 5.0)
        self.assertEqual(profiles[2]["overrides"]["final_axis_convergence_closure_boost_near_deg"], 0.5)

    def test_right_engine_lateral_validation_repeats_the_selected_latch_candidate(self) -> None:
        root = Path(__file__).resolve().parents[1]
        screen = json.loads(
            (root / "config/pid_profiles/g011_engine_right_final_lateral_latch_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )
        validation = json.loads(
            (root / "config/pid_profiles/g011_engine_right_final_lateral_validation_v1.json").read_text(
                encoding="utf-8"
            )
        )

        self.assertEqual(validation["profiles"], [{
            "name": "bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation",
            "base_config": screen["profiles"][2]["base_config"],
            "overrides": screen["profiles"][2]["overrides"],
        }])
        self.assertTrue(validation["selection_contract"]["requires_three_replicas_for_promotion"])
        self.assertTrue(validation["selection_contract"]["requires_reference_agreement"])
        self.assertFalse(validation["selection_contract"]["ground_steering_scored"])

    def test_right_engine_screen_holds_reference_mode_constant_across_pid_candidates(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/g011_engine_right_common_reference_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )

        profiles = manifest["profiles"]

        self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
        self.assertEqual(manifest["scope"]["engine_asymmetry_side"], "right")
        self.assertEqual(
            [profile["name"] for profile in profiles],
            [
                "frozen_identity_geometry_led_ils08",
                "bounded_k_01_geometry_led_ils08",
                "bounded_k_02_geometry_led_ils08",
                "bounded_k_03_geometry_led_ils08",
                "bounded_k_04_geometry_led_ils08",
            ],
        )
        self.assertEqual(
            {profile["overrides"]["geometric_profile_ils_blend"] for profile in profiles},
            {0.08},
        )

    def test_explicit_profile_filter_keeps_only_requested_candidate(self) -> None:
        profiles = [
            {"name": "frozen_identity"},
            {"name": "bounded_k_01"},
        ]

        selected = _select_profiles(profiles, ["frozen_identity"])

        self.assertEqual(selected, [{"name": "frozen_identity"}])

    def test_explicit_profile_filter_rejects_unknown_candidate(self) -> None:
        with self.assertRaisesRegex(ValueError, "not found: missing"):
            _select_profiles([{"name": "frozen_identity"}], ["missing"])

    def test_vertical_damping_grid_is_diagnostic_and_monotonically_bounded(self) -> None:
        root = Path(__file__).resolve().parents[1]
        profiles = json.loads(
            (root / "config/pid_profiles/tz_v1_gear_vertical_damping_grid_v2.json").read_text(
                encoding="utf-8"
            )
        )["profiles"]
        by_name = {profile["name"]: profile for profile in profiles}
        baseline = by_name["gear_vertical_baseline"]
        gentle = by_name["gear_vertical_gentle"]
        medium = by_name["gear_vertical_medium"]
        vertical_keys = {
            "max_glideslope_descent_mps",
            "glideslope_vs_gain",
            "pitch_rate_damping_gain",
            "max_pitch_command_rate_deg_s",
            "glideslope_vs_error_gain_mps_per_dot",
            "glideslope_vs_error_gain_near_mps_per_dot",
        }

        self.assertEqual([profile["name"] for profile in profiles[:3]], [
            "gear_vertical_baseline",
            "gear_vertical_gentle",
            "gear_vertical_medium",
        ])
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(baseline["overrides"], {})
        self.assertTrue(set(gentle["overrides"]).issubset(vertical_keys))
        self.assertTrue(set(medium["overrides"]).issubset(vertical_keys))
        self.assertLess(medium["overrides"]["glideslope_vs_gain"], gentle["overrides"]["glideslope_vs_gain"])
        self.assertLess(gentle["overrides"]["glideslope_vs_gain"], 1.15)
        self.assertGreater(medium["overrides"]["pitch_rate_damping_gain"], gentle["overrides"]["pitch_rate_damping_gain"])
        self.assertLess(medium["overrides"]["max_pitch_command_rate_deg_s"], gentle["overrides"]["max_pitch_command_rate_deg_s"])
        self.assertEqual(
            by_name["gear_vertical_gentle_handoff_blend"]["overrides"]
            ["intercept_approach_vertical_blend_distance_m"],
            3000.0,
        )
        self.assertTrue(by_name["gear_vertical_gentle_damped"]["overrides"]["intercept_vertical_damping_enabled"])
        self.assertTrue(by_name["vertical_intercept_auto_capture_damped"]["overrides"]["intercept_capture_auto_offset_enabled"])
        combined = by_name["gear_vertical_auto_capture_damped_handoff"]["overrides"]
        self.assertTrue(combined["intercept_vertical_damping_enabled"])
        self.assertTrue(combined["intercept_capture_auto_offset_enabled"])
        self.assertEqual(combined["intercept_approach_vertical_blend_distance_m"], 3000.0)
        dynamic_guard = by_name["gear_vertical_auto_capture_dynamic_sink_guard"]["overrides"]
        self.assertTrue(dynamic_guard["intercept_capture_sink_guard_dynamic_enabled"])
        self.assertEqual(dynamic_guard["intercept_capture_sink_guard_recovery_max_pitch_deg"], 0.8)
        self.assertEqual(dynamic_guard["intercept_capture_sink_guard_recovery_gain_deg_per_mps"], 0.32)
        aligned_handoff = by_name["gear_vertical_capture_aligned_handoff"]["overrides"]
        self.assertEqual(aligned_handoff["intercept_approach_vertical_blend_max_vs_error_mps"], 0.75)
        self.assertEqual(aligned_handoff["intercept_approach_vertical_blend_max_geometric_error_m"], 5.0)
        conservative_profile = by_name["gear_vertical_capture_conservative_sink"]
        conservative_sink = conservative_profile["overrides"]
        self.assertTrue(conservative_profile["diagnostic_only"])
        self.assertEqual(conservative_sink["intercept_capture_max_descent_mps"], 4.2)
        self.assertEqual(conservative_sink["intercept_capture_sink_guard_descent_mps"], 4.4)
        self.assertEqual(conservative_sink["intercept_capture_sink_guard_release_descent_mps"], 4.0)
        self.assertEqual(conservative_sink["max_pitch_command_rate_deg_s"], 0.5)
        self.assertTrue(aligned_handoff["intercept_capture_sink_guard_dynamic_enabled"])
        predictive_sink = by_name["gear_vertical_capture_predictive_sink"]["overrides"]
        self.assertTrue(predictive_sink["intercept_capture_vs_lead_enabled"])
        self.assertEqual(predictive_sink["intercept_capture_vs_lead_time_s"], 0.4)
        self.assertEqual(predictive_sink["intercept_capture_vs_lead_max_correction_mps"], 0.8)
        for key, value in aligned_handoff.items():
            self.assertEqual(predictive_sink[key], value, key)
        startup_floor_cap = by_name["gear_vertical_startup_floor_cap"]
        self.assertTrue(startup_floor_cap["diagnostic_only"])
        startup_recovery = startup_floor_cap["overrides"]["collection_startup_recovery"]
        self.assertEqual(startup_recovery["startup_command_stabilize_max_pitch_deg"], 6.0)
        self.assertEqual(
            startup_recovery["startup_command_stabilize_sink_pitch_floor_max_attitude_deg"],
            5.0,
        )
        capture_kp_012 = by_name["gear_vertical_capture_kp_012"]
        capture_kp_010 = by_name["gear_vertical_capture_kp_010"]
        self.assertTrue(capture_kp_012["diagnostic_only"])
        self.assertTrue(capture_kp_010["diagnostic_only"])
        self.assertEqual(capture_kp_012["overrides"]["altitude_hold_kp"], 0.012)
        self.assertEqual(capture_kp_010["overrides"]["altitude_hold_kp"], 0.010)
        for profile in (capture_kp_012, capture_kp_010):
            self.assertEqual(
                profile["overrides"]["collection_startup_recovery"]
                ["startup_command_stabilize_sink_pitch_floor_max_attitude_deg"],
                5.0,
            )

    def test_stabilizer_pitch_rate_probe_is_isolated_and_diagnostic_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/g006_stabilizer_pitch_rate_damping_probe_v1.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]

        self.assertEqual(
            [profile["name"] for profile in profiles],
            [
                "stabilizer_pitch_rate_damping_028",
                "stabilizer_pitch_rate_damping_032",
                "stabilizer_pitch_rate_damping_036",
                "stabilizer_vertical_damped_k01_plus_pitch_rate_028",
            ],
        )
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["base_config"] for profile in profiles[:3]],
            ["config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"] * 3,
        )
        self.assertTrue(
            all(set(profile["overrides"]) == {"pitch_rate_damping_gain"} for profile in profiles[:3])
        )
        self.assertEqual(
            [profile["overrides"]["pitch_rate_damping_gain"] for profile in profiles[:3]],
            [0.28, 0.32, 0.36],
        )
        self.assertEqual(
            profiles[3]["base_config"],
            "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json",
        )
        self.assertEqual(
            profiles[3]["overrides"],
            {
                "glideslope_vs_error_gain_mps_per_dot": 0.9375,
                "glideslope_vs_gain": 0.92,
                "pitch_rate_damping_gain": 0.28,
            },
        )

    def test_vertical_hunting_is_explicitly_diagnosed_and_keeps_its_evidence(self) -> None:
        report = _diagnose_collect_result(
            {
                "stage": "vertical_oscillation",
                "unsafe_reason": "vertical_oscillation",
                "midcourse_reject_snapshot": {
                    "pitch_deg": -1.1,
                    "pitch_cmd_deg": 1.4,
                },
            }
        )

        self.assertIn("vertical_oscillation", report["tags"])
        self.assertIn("sustained pitch hunting", report["summary"])

    def test_vertical_hunting_gate_contract_uses_explicit_sweep_values(self) -> None:
        gate = _vertical_oscillation_gate_config(
            SimpleNamespace(
                vertical_oscillation_window_s=24.0,
                vertical_oscillation_min_pitch_peak_to_peak_deg=1.8,
                vertical_oscillation_min_pitch_command_peak_to_peak_deg=2.6,
                vertical_oscillation_min_turn_delta_deg=0.2,
                vertical_oscillation_min_direction_reversals=4,
            )
        )

        self.assertEqual(
            gate,
            {
                "window_s": 24.0,
                "min_pitch_peak_to_peak_deg": 1.8,
                "min_pitch_command_peak_to_peak_deg": 2.6,
                "min_turn_delta_deg": 0.2,
                "min_direction_reversals": 4,
            },
        )

    def test_gear_v84_is_diagnostic_and_adds_only_bounded_wind_feedforward_to_v81(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v81 = json.loads(
            (root / "config/pid_profiles/gear_v81_bridge045_guarded_mid_axis_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        v84 = json.loads(
            (root / "config/pid_profiles/gear_v84_bridge045_wind_ff_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]

        self.assertTrue(v84["diagnostic_only"])
        self.assertEqual(v84["base_config"], v81["base_config"])
        wind_keys = {
            "drift_compensation_enabled",
            "drift_compensation_intercept_enabled",
            "drift_compensation_distance_m",
            "drift_compensation_min_abs_lateral_m",
            "drift_compensation_max_abs_lateral_m",
            "drift_compensation_max_abs_heading_error_deg",
            "drift_compensation_min_abs_crosswind_mps",
            "drift_compensation_lateral_gain_deg_per_m",
            "drift_compensation_wind_triangle_enabled",
            "drift_compensation_wind_triangle_scale",
            "drift_compensation_max_correction_deg",
            "drift_compensation_blend_weight",
            "drift_compensation_preserve_stronger_intercept",
            "drift_compensation_preserve_geometric_intercept",
            "drift_compensation_preserve_geometric_min_abs_lateral_m",
            "drift_compensation_preserve_geometric_max_intercept_deg",
            "drift_compensation_final_axis_feedforward_enabled",
            "drift_compensation_final_axis_feedforward_weight",
        }
        self.assertEqual(
            {key: value for key, value in v84["overrides"].items() if key not in wind_keys},
            v81["overrides"],
        )
        self.assertTrue(v84["overrides"]["drift_compensation_wind_triangle_enabled"])
        self.assertEqual(v84["overrides"]["drift_compensation_max_correction_deg"], 2.0)

    def test_gear_v87_changes_only_final_cross_track_authority_from_v84(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v84 = json.loads(
            (root / "config/pid_profiles/gear_v84_bridge045_wind_ff_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        v87 = json.loads(
            (root / "config/pid_profiles/gear_v87_bridge045_final_cross_track_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]

        changed = {
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg",
        }
        self.assertTrue(v87["diagnostic_only"])
        self.assertEqual(v87["base_config"], v84["base_config"])
        self.assertEqual(
            {key: value for key, value in v87["overrides"].items() if key not in changed},
            {key: value for key, value in v84["overrides"].items() if key not in changed},
        )
        self.assertEqual(v87["overrides"]["final_axis_convergence_near_gain_deg_per_m"], 0.1)
        self.assertEqual(v87["overrides"]["final_axis_convergence_near_blend_weight"], 0.78)
        self.assertEqual(v87["overrides"]["final_axis_convergence_closure_boost_near_deg"], 0.5)

    def test_gear_v88_changes_only_the_measured_final_axis_gap_from_v87(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v87 = json.loads(
            (root / "config/pid_profiles/gear_v87_bridge045_final_cross_track_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        v88 = json.loads(
            (root / "config/pid_profiles/gear_v88_bridge045_final_cross_track_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]

        changed = {
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg",
        }
        self.assertTrue(v88["diagnostic_only"])
        self.assertEqual(v88["base_config"], v87["base_config"])
        self.assertEqual(
            {key: value for key, value in v88["overrides"].items() if key not in changed},
            {key: value for key, value in v87["overrides"].items() if key not in changed},
        )
        self.assertEqual(v88["overrides"]["final_axis_convergence_near_gain_deg_per_m"], 0.12)
        self.assertEqual(v88["overrides"]["final_axis_convergence_near_blend_weight"], 0.82)
        self.assertEqual(v88["overrides"]["final_axis_convergence_closure_boost_near_deg"], 0.65)

    def test_gear_v89_keeps_v88_scope_and_increases_only_final_closure(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v88 = json.loads(
            (root / "config/pid_profiles/gear_v88_bridge045_final_cross_track_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        v89 = json.loads(
            (root / "config/pid_profiles/gear_v89_bridge045_final_cross_track_profiles.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]

        changed = {
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg",
        }
        self.assertTrue(v89["diagnostic_only"])
        self.assertEqual(v89["base_config"], v88["base_config"])
        self.assertEqual(
            {key: value for key, value in v89["overrides"].items() if key not in changed},
            {key: value for key, value in v88["overrides"].items() if key not in changed},
        )
        self.assertEqual(v89["overrides"]["final_axis_convergence_near_gain_deg_per_m"], 0.14)
        self.assertEqual(v89["overrides"]["final_axis_convergence_near_blend_weight"], 0.84)
        self.assertEqual(v89["overrides"]["final_axis_convergence_closure_boost_near_deg"], 0.7)

    def test_tz_v1_gear_latch_screen_is_diagnostic_and_lateral_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/tz_v1_gear_final_axis_latch_screen_v1_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        expected_names = {"axis_latch_5m", "axis_latch_3m", "axis_latch_disabled"}
        axis_keys = {
            "final_axis_convergence_distance_m",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg",
            "final_axis_convergence_gain_deg_per_m",
            "final_axis_convergence_max_correction_deg",
            "final_axis_convergence_blend_weight",
            "final_axis_convergence_shape_start_distance_m",
            "final_axis_convergence_shape_full_distance_m",
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_max_correction_deg",
            "final_axis_convergence_near_min_correction_deg",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg",
            "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_release_lateral_m",
            "final_axis_convergence_latch_enabled",
        }

        self.assertEqual({profile["name"] for profile in manifest["profiles"]}, expected_names)
        for profile in manifest["profiles"]:
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(set(profile["overrides"]).issubset(axis_keys))
            self.assertNotIn("intercept_capture_max_descent_mps", profile["overrides"])
            self.assertNotIn("geometric_profile_ils_blend", profile["overrides"])
            self.assertNotIn("speed_target_mps", profile["overrides"])

        profiles = {profile["name"]: profile["overrides"] for profile in manifest["profiles"]}
        self.assertEqual(profiles["axis_latch_5m"]["final_axis_convergence_latch_capture_lateral_m"], 5.0)
        self.assertEqual(profiles["axis_latch_3m"]["final_axis_convergence_latch_capture_lateral_m"], 3.0)
        self.assertFalse(profiles["axis_latch_disabled"]["final_axis_convergence_latch_enabled"])

    def test_tz_v1_gear_schedule_screen_is_bounded_and_lateral_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/tz_v1_gear_final_axis_schedule_screen_v1_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = {profile["name"]: profile for profile in manifest["profiles"]}
        lateral_keys = {
            "final_axis_convergence_distance_m",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg",
            "final_axis_convergence_gain_deg_per_m",
            "final_axis_convergence_max_correction_deg",
            "final_axis_convergence_blend_weight",
            "final_axis_convergence_shape_start_distance_m",
            "final_axis_convergence_shape_full_distance_m",
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_max_correction_deg",
            "final_axis_convergence_near_min_correction_deg",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg",
            "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_release_lateral_m",
        }

        self.assertEqual(set(profiles), {"axis_near_v89", "axis_early_near_v89", "axis_early_near_plus"})
        for profile in profiles.values():
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(set(profile["overrides"]).issubset(lateral_keys))

        self.assertEqual(profiles["axis_near_v89"]["overrides"]["final_axis_convergence_shape_start_distance_m"], 7500.0)
        self.assertEqual(profiles["axis_early_near_v89"]["overrides"]["final_axis_convergence_shape_start_distance_m"], 10000.0)
        self.assertEqual(profiles["axis_early_near_plus"]["overrides"]["final_axis_convergence_shape_start_distance_m"], 12000.0)
        self.assertLessEqual(
            profiles["axis_early_near_plus"]["overrides"]["final_axis_convergence_near_max_correction_deg"],
            3.0,
        )

    def test_tz_v1_gear_schedule_refine_is_bounded_and_lateral_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/tz_v1_gear_final_axis_schedule_refine_v1_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = {profile["name"]: profile for profile in manifest["profiles"]}
        lateral_keys = {
            "final_axis_convergence_distance_m",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg",
            "final_axis_convergence_gain_deg_per_m",
            "final_axis_convergence_max_correction_deg",
            "final_axis_convergence_blend_weight",
            "final_axis_convergence_shape_start_distance_m",
            "final_axis_convergence_shape_full_distance_m",
            "final_axis_convergence_near_gain_deg_per_m",
            "final_axis_convergence_near_max_correction_deg",
            "final_axis_convergence_near_min_correction_deg",
            "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg",
            "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_release_lateral_m",
        }

        self.assertEqual(set(profiles), {"axis_early_near_gain_refine", "axis_earlier_near_gain_refine"})
        for profile in profiles.values():
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(set(profile["overrides"]).issubset(lateral_keys))
            self.assertEqual(profile["overrides"]["final_axis_convergence_near_gain_deg_per_m"], 0.18)
            self.assertLessEqual(profile["overrides"]["final_axis_convergence_near_max_correction_deg"], 3.2)
            self.assertLessEqual(profile["overrides"]["final_axis_convergence_closure_boost_near_deg"], 0.8)

        self.assertEqual(
            profiles["axis_early_near_gain_refine"]["overrides"]["final_axis_convergence_shape_start_distance_m"],
            12000.0,
        )
        self.assertEqual(
            profiles["axis_earlier_near_gain_refine"]["overrides"]["final_axis_convergence_shape_start_distance_m"],
            13000.0,
        )

    def test_tz_v1_gear_gain_micro_changes_only_near_gain(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/tz_v1_gear_final_axis_gain_micro_v1_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["name"], "axis_early_near_gain_micro")
        self.assertEqual(overrides["final_axis_convergence_shape_start_distance_m"], 12000.0)
        self.assertEqual(overrides["final_axis_convergence_near_gain_deg_per_m"], 0.20)
        self.assertEqual(overrides["final_axis_convergence_near_max_correction_deg"], 3.2)
        self.assertEqual(overrides["final_axis_convergence_near_blend_weight"], 0.88)
        self.assertEqual(overrides["final_axis_convergence_closure_boost_near_deg"], 0.8)
        self.assertNotIn("speed_target_mps", overrides)
        self.assertNotIn("glideslope_vs_error_gain", overrides)

    def test_tz_v1_gear_wind_refine_combines_only_lateral_and_wind_terms(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/tz_v1_gear_final_axis_wind_feedforward_refine_v1_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        allowed = {
            "final_axis_convergence_distance_m", "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg", "final_axis_convergence_gain_deg_per_m",
            "final_axis_convergence_max_correction_deg", "final_axis_convergence_blend_weight",
            "final_axis_convergence_shape_start_distance_m", "final_axis_convergence_shape_full_distance_m",
            "final_axis_convergence_near_gain_deg_per_m", "final_axis_convergence_near_max_correction_deg",
            "final_axis_convergence_near_min_correction_deg", "final_axis_convergence_near_blend_weight",
            "final_axis_convergence_closure_boost_near_deg", "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_release_lateral_m", "drift_compensation_enabled",
            "drift_compensation_intercept_enabled", "drift_compensation_distance_m",
            "drift_compensation_min_abs_lateral_m", "drift_compensation_max_abs_lateral_m",
            "drift_compensation_max_abs_heading_error_deg", "drift_compensation_min_abs_crosswind_mps",
            "drift_compensation_lateral_gain_deg_per_m", "drift_compensation_wind_triangle_enabled",
            "drift_compensation_wind_triangle_scale", "drift_compensation_max_correction_deg",
            "drift_compensation_blend_weight", "drift_compensation_preserve_stronger_intercept",
            "drift_compensation_preserve_geometric_intercept", "drift_compensation_preserve_geometric_min_abs_lateral_m",
            "drift_compensation_preserve_geometric_max_intercept_deg",
            "drift_compensation_final_axis_feedforward_enabled",
            "drift_compensation_final_axis_feedforward_weight",
        }

        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(set(overrides).issubset(allowed))
        self.assertEqual(overrides["final_axis_convergence_shape_start_distance_m"], 12000.0)
        self.assertEqual(overrides["final_axis_convergence_near_gain_deg_per_m"], 0.18)
        self.assertTrue(overrides["drift_compensation_final_axis_feedforward_enabled"])
        self.assertEqual(overrides["drift_compensation_final_axis_feedforward_weight"], 0.35)

    def test_tz_v1_gear_gust_weight_screen_changes_only_feedforward_weight(self) -> None:
        root = Path(__file__).resolve().parents[1]
        payload = json.loads(
            (
                root
                / "config/pid_profiles/tz_v1_gear_gust_wind_feedforward_weight_screen_v1_manifest.json"
            ).read_text(encoding="utf-8")
        )
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        reference = profiles["gust_ff_weight_035_reference"]["overrides"]
        self.assertEqual(
            {name: profile["overrides"]["drift_compensation_final_axis_feedforward_weight"] for name, profile in profiles.items()},
            {"gust_ff_weight_015": 0.15, "gust_ff_weight_025": 0.25, "gust_ff_weight_035_reference": 0.35},
        )
        for name, profile in profiles.items():
            changed = {key for key, value in profile["overrides"].items() if reference.get(key) != value}
            self.assertEqual(changed, set() if name == "gust_ff_weight_035_reference" else {"drift_compensation_final_axis_feedforward_weight"})
        self.assertNotIn("glideslope_vs_error_gain", reference)
        self.assertNotIn("speed_target_mps", reference)

    def test_right_engine_crosswind_screen_adds_only_bounded_drift_guidance(self) -> None:
        root = Path(__file__).resolve().parents[1]
        promoted = json.loads(
            (root / "config/pid_profiles/g011_engine_right_final_lateral_promoted.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]["overrides"]
        screen = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_drift_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        drift_keys = {
            "drift_compensation_enabled", "drift_compensation_intercept_enabled",
            "drift_compensation_distance_m", "drift_compensation_min_abs_lateral_m",
            "drift_compensation_max_abs_lateral_m", "drift_compensation_max_abs_heading_error_deg",
            "drift_compensation_min_abs_crosswind_mps", "drift_compensation_lateral_gain_deg_per_m",
            "drift_compensation_wind_triangle_enabled", "drift_compensation_wind_triangle_scale",
            "drift_compensation_max_correction_deg", "drift_compensation_blend_weight",
            "drift_compensation_preserve_stronger_intercept", "drift_compensation_preserve_geometric_intercept",
            "drift_compensation_preserve_geometric_min_abs_lateral_m",
            "drift_compensation_preserve_geometric_max_intercept_deg",
            "drift_compensation_final_axis_feedforward_enabled",
            "drift_compensation_final_axis_feedforward_weight",
            "final_axis_convergence_suppress_drift_enabled",
        }
        overrides = screen["overrides"]
        self.assertTrue(screen["diagnostic_only"])
        self.assertEqual({key: value for key, value in overrides.items() if key in promoted}, promoted)
        self.assertEqual(set(overrides) - set(promoted), drift_keys)
        self.assertTrue(overrides["drift_compensation_intercept_enabled"])
        self.assertTrue(overrides["drift_compensation_wind_triangle_enabled"])
        self.assertEqual(overrides["drift_compensation_max_correction_deg"], 4.0)
        self.assertEqual(overrides["drift_compensation_max_abs_lateral_m"], 800.0)

    def test_right_engine_wind_track_capture_screen_changes_only_lateral_recovery(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v1 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_drift_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]["overrides"]
        v2 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_capture_screen_v2.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        overrides = v2["overrides"]
        expected_delta = {
            "drift_compensation_final_axis_feedforward_weight",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_gate_override_distance_m",
            "final_axis_convergence_heading_gate_override_min_lateral_m",
            "final_axis_convergence_heading_gate_override_max_heading_error_deg",
            "final_axis_convergence_max_correction_deg",
            "final_axis_convergence_blend_weight",
        }

        self.assertTrue(v2["diagnostic_only"])
        self.assertEqual(set(overrides), set(v1) | expected_delta - {"drift_compensation_final_axis_feedforward_weight"})
        changed = {key for key, value in overrides.items() if v1.get(key) != value}
        self.assertEqual(changed, expected_delta)
        self.assertEqual(overrides["final_axis_convergence_max_lateral_m"], 400.0)
        self.assertEqual(overrides["final_axis_convergence_max_correction_deg"], 3.8)
        self.assertEqual(overrides["drift_compensation_final_axis_feedforward_weight"], 1.0)

    def test_right_engine_wind_track_recovery_screen_changes_only_safety_recovery_window(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v2 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_capture_screen_v2.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]["overrides"]
        v3 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_recovery_screen_v3.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        overrides = v3["overrides"]
        expected_delta = {
            "unstable_approach_allow_converging_lateral_recovery",
            "unstable_approach_recovery_min_distance_m",
            "unstable_approach_recovery_max_lateral_m",
            "unstable_approach_recovery_min_closure_rate_mps",
        }

        self.assertTrue(v3["diagnostic_only"])
        self.assertEqual(set(overrides), set(v2) | expected_delta)
        self.assertEqual({key for key, value in overrides.items() if v2.get(key) != value}, expected_delta)
        self.assertEqual(overrides["unstable_approach_recovery_min_distance_m"], 1500.0)
        self.assertEqual(overrides["unstable_approach_recovery_max_lateral_m"], 300.0)
        self.assertEqual(overrides["unstable_approach_recovery_min_closure_rate_mps"], 0.5)

    def test_right_engine_wind_track_energy_screen_changes_only_energy_floor(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v3 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_recovery_screen_v3.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]["overrides"]
        v4 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_energy_screen_v4.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        overrides = v4["overrides"]

        self.assertTrue(v4["diagnostic_only"])
        self.assertEqual(set(overrides), set(v3) | {"above_profile_energy_guard_min_ias_mps"})
        self.assertEqual(
            {key for key, value in overrides.items() if v3.get(key) != value},
            {"above_profile_energy_guard_min_ias_mps"},
        )
        self.assertEqual(overrides["above_profile_energy_guard_min_ias_mps"], 70.0)

    def test_right_engine_wind_track_speed_priority_screen_changes_only_energy_priority(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v3 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_recovery_screen_v3.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]["overrides"]
        v5 = json.loads(
            (root / "config/pid_profiles/g011_engine_right_wind_track_speed_priority_screen_v5.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        overrides = v5["overrides"]

        self.assertTrue(v5["diagnostic_only"])
        self.assertEqual(set(overrides), set(v3) | {"above_profile_energy_guard_max_speed_deficit_mps"})
        self.assertEqual(
            {key for key, value in overrides.items() if v3.get(key) != value},
            {"above_profile_energy_guard_max_speed_deficit_mps"},
        )
        self.assertEqual(overrides["above_profile_energy_guard_max_speed_deficit_mps"], 2.0)

    def test_engine_sink_guard_screen_is_diagnostic_and_ordered(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v27_v28_sink_guard_screen.json").read_text(encoding="utf-8")
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))

        moderate = json.loads((root / profiles[0]["config"]).read_text(encoding="utf-8"))
        strong = json.loads((root / profiles[1]["config"]).read_text(encoding="utf-8"))
        self.assertLess(
            strong["intercept_capture_sink_guard_descent_mps"],
            moderate["intercept_capture_sink_guard_descent_mps"],
        )
        self.assertLess(
            strong["intercept_capture_sink_guard_release_descent_mps"],
            moderate["intercept_capture_sink_guard_release_descent_mps"],
        )
        self.assertGreater(
            strong["intercept_capture_sink_guard_min_pitch_deg"],
            moderate["intercept_capture_sink_guard_min_pitch_deg"],
        )

    def test_engine_early_high_path_screen_changes_only_activation_distance(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v28 = json.loads(
            (root / "config/pid_profiles/engine_v28_sink_guard_strong.json").read_text(encoding="utf-8")
        )
        v29 = json.loads(
            (root / "config/pid_profiles/engine_v29_early_high_path_recovery.json").read_text(encoding="utf-8")
        )

        self.assertEqual(v29["above_profile_capture_distance_m"], 14000.0)
        self.assertGreater(v29["above_profile_capture_distance_m"], v28["above_profile_capture_distance_m"])
        for key in (
            "above_profile_capture_target_vs_mps",
            "above_profile_capture_max_descent_mps",
            "above_profile_capture_pitch_ceiling_deg",
            "intercept_capture_high_path_recovery_max_extra_descent_mps",
            "intercept_capture_high_path_recovery_max_pitch_assist_deg",
        ):
            self.assertEqual(v29[key], v28[key], key)

    def test_engine_rate_aware_high_path_screen_is_diagnostic_and_bounded(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v30_rate_aware_high_path_recovery_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        config = json.loads((root / profile["config"]).read_text(encoding="utf-8"))

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(config["above_profile_capture_distance_m"], 9000.0)
        self.assertEqual(config["intercept_capture_high_path_recovery_oversink_limit_mps"], 5.0)
        self.assertEqual(config["intercept_capture_sink_guard_above_line_margin_m"], 12.0)
        self.assertTrue(config["intercept_capture_sink_guard_require_geometric_line"])

    def test_engine_vertical_rate_schedule_is_diagnostic_and_changes_only_vertical_feedback(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v30 = json.loads(
            (root / "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json").read_text(
                encoding="utf-8"
            )
        )
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v31_vertical_rate_schedule_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        v31 = json.loads((root / profile["config"]).read_text(encoding="utf-8"))

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(v31["glideslope_vs_gain_high_rate_start_mps"], 4.0)
        self.assertEqual(v31["glideslope_vs_gain_high_rate_full_mps"], 7.0)
        self.assertEqual(v31["glideslope_vs_gain_high_rate_min_scale"], 0.55)
        self.assertEqual(v31["intercept_capture_high_path_recovery_oversink_limit_mps"], 5.0)
        for key, value in v30.items():
            if key not in {
                "glideslope_vs_gain_high_rate_start_mps",
                "glideslope_vs_gain_high_rate_full_mps",
                "glideslope_vs_gain_high_rate_min_scale",
            }:
                self.assertEqual(v31[key], value, key)

    def test_engine_high_path_nose_down_rate_screen_is_diagnostic_and_bounded(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v30 = json.loads(
            (root / "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json").read_text(
                encoding="utf-8"
            )
        )
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v32_high_path_nose_down_rate_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        v32 = json.loads((root / profile["config"]).read_text(encoding="utf-8"))

        self.assertTrue(profile["diagnostic_only"])
        self.assertAlmostEqual(v32["intercept_capture_high_path_recovery_nose_down_rate_deg_s"], 0.9)
        for key, value in v30.items():
            if key != "intercept_capture_high_path_recovery_nose_down_rate_deg_s":
                self.assertEqual(v32[key], value, key)

    def test_engine_prehandoff_sink_guard_screen_is_diagnostic_and_changes_one_margin(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v30 = json.loads(
            (root / "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json").read_text(
                encoding="utf-8"
            )
        )
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v33_prehandoff_sink_guard_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        v33 = json.loads((root / profile["config"]).read_text(encoding="utf-8"))

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(v33["intercept_capture_sink_guard_above_line_margin_m"], 20.0)
        for key, value in v30.items():
            if key != "intercept_capture_sink_guard_above_line_margin_m":
                self.assertEqual(v33[key], value, key)

    def test_engine_capture_line_sink_guard_is_diagnostic_and_removes_only_physical_gate(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v33 = json.loads(
            (root / "config/pid_profiles/engine_v33_prehandoff_sink_guard.json").read_text(
                encoding="utf-8"
            )
        )
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v34_capture_line_sink_guard_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        v34 = json.loads((root / profile["config"]).read_text(encoding="utf-8"))

        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(v34["intercept_capture_sink_guard_require_geometric_line"])
        for key, value in v33.items():
            if key != "intercept_capture_sink_guard_require_geometric_line":
                self.assertEqual(v34[key], value, key)

    def test_engine_physical_sink_guard_margin_grid_is_diagnostic_and_bounded(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v35_physical_sink_guard_margin_grid_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]

        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["intercept_capture_sink_guard_above_line_margin_m"] for profile in profiles],
            [0.0, 6.0, 12.0],
        )
        self.assertTrue(
            all(
                profile["base_config"] == "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json"
                for profile in profiles
            )
        )

    def test_engine_v35_margin_12_validation_repeats_the_physical_gated_winner(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v35_guard_margin_12m_validation.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]

        self.assertEqual(len(profiles), 1)
        profile = profiles[0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
        )
        self.assertEqual(profile["overrides"], {"intercept_capture_sink_guard_above_line_margin_m": 12.0})

    def test_engine_v36_limits_high_path_recovery_to_intercept(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v36_high_path_intercept_only_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
        )
        self.assertEqual(profile["overrides"]["intercept_capture_sink_guard_above_line_margin_m"], 12.0)
        self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v37_adds_only_existing_intercept_vertical_damping_to_v36(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v37_intercept_vertical_damping_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
        )
        self.assertEqual(profile["overrides"]["intercept_capture_sink_guard_above_line_margin_m"], 12.0)
        self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertTrue(profile["overrides"]["intercept_vertical_damping_enabled"])

    def test_engine_v38_screens_only_bounded_intercept_vs_feedback(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v38_intercept_vs_feedback_grid_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]

        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["altitude_hold_vs_gain"] for profile in profiles],
            [0.16, 0.20, 0.24],
        )
        for profile in profiles:
            self.assertEqual(
                profile["base_config"],
                "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
            )
            self.assertEqual(profile["overrides"]["intercept_capture_sink_guard_above_line_margin_m"], 12.0)
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])
            self.assertFalse(profile["overrides"]["intercept_vertical_damping_enabled"])

    def test_engine_v39_is_a_narrow_capture_line_brake_grid(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v39_capture_line_oversink_brake_grid_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]

        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["intercept_capture_sink_guard_above_line_margin_m"] for profile in profiles],
            [0.0, 2.0, 4.0],
        )
        for profile in profiles:
            self.assertEqual(
                profile["base_config"],
                "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
            )
            self.assertFalse(profile["overrides"]["intercept_capture_sink_guard_require_geometric_line"])
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])
            self.assertFalse(profile["overrides"]["intercept_vertical_damping_enabled"])

    def test_engine_v40_isolates_the_clean_approach_handoff(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v40_clean_approach_handoff_screen.json").read_text(
                encoding="utf-8"
            )
        )
        self.assertEqual(len(manifest["profiles"]), 1)
        profile = manifest["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
        )
        self.assertEqual(
            profile["overrides"],
            {"intercept_capture_high_path_recovery_apply_in_approach": False},
        )

    def test_engine_v41_screens_only_final_axis_latch_release(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v41_final_axis_latch_release_grid_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["final_axis_convergence_latch_release_lateral_m"] for profile in profiles],
            [8.0, 12.0, 16.0],
        )
        for profile in profiles:
            self.assertEqual(
                profile["base_config"],
                "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
            )
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v42_screens_only_early_capture_release(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v42_early_capture_release_grid_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["intercept_capture_release_distance_m"] for profile in profiles],
            [8500.0, 9000.0, 9500.0],
        )
        for profile in profiles:
            self.assertEqual(
                profile["base_config"],
                "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json",
            )
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v43_combines_only_measured_vertical_and_lateral_repairs(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v43_early_handoff_axis_release_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["final_axis_convergence_latch_release_lateral_m"] for profile in profiles],
            [8.0, 12.0],
        )
        for profile in profiles:
            self.assertEqual(profile["overrides"]["intercept_capture_release_distance_m"], 8500.0)
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v44_screens_only_final_glideslope_vs_feedback(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v44_final_vs_feedback_grid_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["glideslope_vs_gain"] for profile in profiles],
            [0.85, 0.95],
        )
        for profile in profiles:
            self.assertEqual(profile["overrides"]["intercept_capture_release_distance_m"], 8500.0)
            self.assertEqual(profile["overrides"]["final_axis_convergence_latch_release_lateral_m"], 8.0)
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v45_screens_only_soft_final_axis_release(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v45_early_handoff_soft_axis_release_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["final_axis_convergence_latch_release_lateral_m"] for profile in profiles],
            [20.0, 24.0],
        )
        for profile in profiles:
            self.assertEqual(profile["overrides"]["intercept_capture_release_distance_m"], 8500.0)
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v46_screens_only_high_path_pitch_ceiling(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v46_high_path_pitch_ceiling_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = manifest["profiles"]
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"]["above_profile_energy_guard_pitch_ceiling_deg"] for profile in profiles],
            [-3.0, -3.5],
        )
        for profile in profiles:
            self.assertEqual(profile["overrides"]["intercept_capture_release_distance_m"], 8500.0)
            self.assertFalse(profile["overrides"]["intercept_capture_high_path_recovery_apply_in_approach"])

    def test_engine_v53_restores_only_bounded_approach_high_path_recovery(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v53_approach_high_path_recovery_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json")
        self.assertTrue(overrides["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertEqual(overrides["intercept_capture_release_distance_m"], 8500.0)
        self.assertEqual(overrides["plugin.max_yoke_pitch_ratio"], 0.45)
        self.assertEqual(overrides["plugin.max_yoke_pitch_rate_per_s"], 0.35)
        self.assertEqual(overrides["collection_startup_recovery.startup_command_stabilize_max_pitch_deg"], 6.5)

    def test_engine_v54_attenuates_only_v53_approach_recovery_authority(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v54_soft_approach_high_path_recovery_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json")
        self.assertTrue(overrides["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertEqual(overrides["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.65)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.65)
        self.assertEqual(overrides["plugin.max_yoke_pitch_ratio"], 0.45)
        self.assertEqual(overrides["plugin.max_yoke_pitch_rate_per_s"], 0.35)

    def test_engine_v55_blends_approach_recovery_without_changing_authority(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v55_approach_recovery_blend_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json")
        self.assertTrue(overrides["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertEqual(overrides["intercept_capture_high_path_recovery_approach_blend_distance_m"], 1200.0)
        self.assertNotIn("intercept_capture_high_path_recovery_target_vs_gain_per_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_pitch_gain_deg_per_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_max_extra_descent_mps", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_max_pitch_assist_deg", overrides)

    def test_engine_v56_arms_recovery_at_zero_demand_threshold(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v56_continuous_early_error_recovery_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json")
        self.assertEqual(overrides["above_profile_capture_error_m"], 10.0)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_approach_blend_distance_m"], 1200.0)
        self.assertNotIn("above_profile_capture_distance_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_target_vs_gain_per_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_pitch_gain_deg_per_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_max_extra_descent_mps", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_max_pitch_assist_deg", overrides)

    def test_engine_v57_separates_recovery_latch_and_demand_thresholds(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads(
            (root / "config/pid_profiles/engine_v57_hysteretic_high_path_recovery_screen.json").read_text(
                encoding="utf-8"
            )
        )
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "config/pid_profiles/engine_v30_rate_aware_high_path_recovery.json")
        self.assertEqual(overrides["above_profile_capture_error_m"], 10.0)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_demand_start_error_m"], 10.0)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_release_error_m"], 5.0)
        self.assertNotIn("above_profile_capture_distance_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_target_vs_gain_per_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_pitch_gain_deg_per_m", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_max_extra_descent_mps", overrides)
        self.assertNotIn("intercept_capture_high_path_recovery_max_pitch_assist_deg", overrides)

    def test_all_required_replicas_must_pass_for_training_label(self) -> None:
        aggregate = _aggregate_replica_candidate(
            [
                replica(accepted=True, score=10.0),
                replica(accepted=True, score=20.0),
                replica(accepted=True, score=40.0),
            ],
            min_accepted_replicas=3,
        )

        self.assertTrue(aggregate["collect_ok"])
        self.assertTrue(aggregate["quality"]["accepted"])
        self.assertTrue(aggregate["replica_summary"]["eligible_for_training"])
        self.assertEqual(aggregate["score"]["score"], 20.0)

    def test_one_rejected_replica_blocks_the_label(self) -> None:
        aggregate = _aggregate_replica_candidate(
            [
                replica(accepted=True, score=10.0),
                replica(accepted=False, score=50.0),
                replica(accepted=True, score=30.0),
            ],
            min_accepted_replicas=3,
        )

        self.assertFalse(aggregate["quality"]["accepted"])
        self.assertFalse(aggregate["replica_summary"]["eligible_for_training"])
        self.assertEqual(aggregate["replica_summary"]["accepted"], 2)
        self.assertEqual(aggregate["score"]["score"], 30.0)

    def test_early_stop_when_required_replica_acceptance_is_unreachable(self) -> None:
        replicas = [replica(accepted=False, score=50.0)]

        self.assertFalse(
            _replica_acceptance_still_possible(
                replicas,
                requested_replicas=3,
                min_accepted_replicas=3,
                requires_reference_agreement=False,
            )
        )

        aggregate = _aggregate_replica_candidate(
            replicas,
            min_accepted_replicas=3,
            requested_replicas=3,
            early_stop_reason="required_accepted_replicas_unreachable",
        )

        self.assertFalse(aggregate["quality"]["accepted"])
        self.assertFalse(aggregate["collect_ok"])
        self.assertEqual(aggregate["replica_summary"]["requested"], 3)
        self.assertEqual(aggregate["replica_summary"]["completed"], 1)
        self.assertTrue(aggregate["replica_summary"]["early_stopped"])

    def test_early_stop_keeps_running_when_remaining_replicas_can_qualify(self) -> None:
        self.assertTrue(
            _replica_acceptance_still_possible(
                [replica(accepted=False, score=50.0)],
                requested_replicas=3,
                min_accepted_replicas=2,
                requires_reference_agreement=False,
            )
        )

    def test_shield_safety_scenarios_keep_the_full_replica_series(self) -> None:
        self.assertTrue(_requires_full_safety_replica_series({"supervision_role": "shield_safety_only"}))
        self.assertTrue(_requires_full_safety_replica_series({"supervision_role": "rollout_safety_only"}))
        self.assertFalse(_requires_full_safety_replica_series({"supervision_role": "pid_correction"}))

    def test_one_reference_disagreement_blocks_required_reference_label(self) -> None:
        accepted_reference = replica(accepted=True, score=10.0)
        accepted_reference["reference_agreement"] = {"diagnosis": "reference_agreement_ok"}
        rejected_reference = replica(accepted=True, score=20.0)
        rejected_reference["reference_agreement"] = {"diagnosis": "geometric_profile_ok_but_cockpit_ils_off"}
        aggregate = _aggregate_replica_candidate(
            [accepted_reference, rejected_reference, accepted_reference],
            min_accepted_replicas=3,
            requires_reference_agreement=True,
        )

        self.assertFalse(aggregate["quality"]["accepted"])
        self.assertFalse(aggregate["replica_summary"]["eligible_for_training"])
        self.assertEqual(aggregate["replica_summary"]["accepted"], 2)
        self.assertEqual(aggregate["replica_summary"]["reference_agreement_failures"], 1)
        self.assertEqual(
            aggregate["replica_summary"]["training_eligibility_reason"],
            "reference_agreement_not_ok",
        )

    def test_missing_score_and_failed_collection_are_recorded_not_crashes(self) -> None:
        aggregate = _aggregate_replica_candidate(
            [
                replica(accepted=True, score=10.0),
                replica(accepted=False, score=None, collect_ok=False),
            ],
            min_accepted_replicas=1,
        )

        self.assertFalse(aggregate["collect_ok"])
        self.assertFalse(aggregate["quality"]["accepted"])
        self.assertFalse(aggregate["replica_summary"]["all_completed"])
        self.assertEqual(aggregate["score"]["score"], 10.0)

    def test_diagnostic_candidate_is_never_training_eligible(self) -> None:
        aggregate = _aggregate_replica_candidate(
            [replica(accepted=True, score=10.0)],
            min_accepted_replicas=1,
            training_eligible=False,
        )

        self.assertTrue(aggregate["quality"]["accepted"])
        self.assertFalse(aggregate["replica_summary"]["eligible_for_training"])
        self.assertEqual(aggregate["replica_summary"]["training_eligibility_reason"], "diagnostic_only")

    def test_strict_tz_selection_verdict_blocks_generic_only_replica(self) -> None:
        generic_only = replica(accepted=True, score=1.0)
        generic_only["quality"].update(
            {
                "generic_accepted": True,
                "strict_tz_accepted": False,
                "selection_acceptance": "strict_tz",
                "selection_accepted": False,
            }
        )
        strict_pass = replica(accepted=True, score=5.0)
        strict_pass["quality"].update(
            {
                "generic_accepted": True,
                "strict_tz_accepted": True,
                "selection_acceptance": "strict_tz",
                "selection_accepted": True,
            }
        )

        aggregate = _aggregate_replica_candidate(
            [generic_only, strict_pass],
            min_accepted_replicas=2,
        )
        best, policy = _choose_best_candidate(
            [
                {
                    "profile": "generic_only",
                    "collect_ok": True,
                    "score": {"score": 1.0},
                    "quality": generic_only["quality"],
                },
                {
                    "profile": "strict_pass",
                    "collect_ok": True,
                    "score": {"score": 5.0},
                    "quality": strict_pass["quality"],
                },
            ]
        )

        self.assertFalse(aggregate["quality"]["accepted"])
        self.assertEqual(aggregate["replica_summary"]["accepted"], 1)
        self.assertEqual(aggregate["replica_summary"]["generic_accepted"], 2)
        self.assertEqual(aggregate["replica_summary"]["selection_rejected"], 1)
        self.assertEqual(aggregate["replica_summary"]["strict_tz_failed"], 1)
        self.assertEqual(best["profile"], "strict_pass")
        self.assertEqual(policy, "accepted_then_score")


if __name__ == "__main__":
    unittest.main()
