from __future__ import annotations

import json
import tempfile
import unittest
from argparse import Namespace
from pathlib import Path
from unittest.mock import patch

from scripts.build_step3_pid_corrections_dataset import (
    _export_candidate,
    _reference_disagreement_features,
    build_dataset,
)
from scripts.build_neural_pid_observer_targets import build_observer_targets
from scripts.build_neural_pid_ppo_episodes import build_ppo_episodes
from scripts.build_neural_pid_ppo_rollout_buffer import build_ppo_rollout_buffer
from scripts.evaluate_neural_pid_tuner import evaluate_model
from scripts.neural_pid_actor_heads import build_actor_head_readiness
from scripts.analyze_reference_agreement import analyze_reference_agreement
from scripts.neural_pid_freeze_validation import build_freeze_validation
from scripts.neural_pid_shadow_advisory import build_advisory
from scripts.neural_pid_objective import evaluate_neural_pid_objective
from scripts.neural_pid_observer import estimate_observer_features
from scripts.neural_pid_ppo_readiness import build_ppo_readiness
from scripts.neural_pid_shield import shield_pid_corrections
from scripts.neural_pid_v1_collection_status import build_status, render_markdown
from scripts.neural_pid_v1_readiness_gate import build_readiness_gate
from scripts.neural_pid_strategy_status import build_strategy_status
from scripts.plan_neural_pid_v1_readiness_collection import build_readiness_collection_plan
from scripts.probe_xppython_telemetry import default_telemetry_port
from scripts.refresh_neural_pid_v1_artifacts import refresh
from scripts.run_neural_pid_v1_collection_batch import build_sweep_command, run_batch
from scripts.run_neural_pid_v1_collection_loop import run_collection_loop
from scripts.run_pid_candidate_sweep import (
    _choose_best_candidate,
    _diagnose_collect_result,
    _maybe_build_shadow_advisory,
    _score_collection,
    _with_pid_tuning_diagnosis,
    run_sweep,
)
from scripts.summarize_neural_pid_shadow_comparisons import summarize_shadow_comparisons
from scripts.train_neural_pid_tuner import build_feature_schema, train_model
from scripts.train_neural_pid_tuner import evaluate_feature_ood
from scripts.train_neural_pid_multihead_tuner import predict_multihead_corrections, train_multihead_model
from scripts.train_neural_pid_observer import (
    predict_observer_hidden_state,
    predict_observer_physics_residuals,
    train_observer_model,
)
from scripts.update_readiness_repair_backlog import (
    _quality_reasons,
    _reference_diagnosis_from_agreement,
    update_repair_backlog,
)


def _write_reference_telemetry(path: Path, *, geometric_bias_m: float) -> None:
    rows = []
    for index in range(20):
        distance = 80.0 if index == 19 else 6200.0 - index * 300.0
        real_gerr = 10.0 - index
        rows.append(
            {
                "seq": index,
                "phase": "GLIDESLOPE_TRACK",
                "errors": {
                    "glideslope_dots": real_gerr / 20.0,
                    "geometric_error_m": real_gerr + geometric_bias_m,
                    "real_geometric_error_m": real_gerr,
                    "heading_deg": 0.5,
                },
                "state": {
                    "distance_to_threshold_m": distance,
                    "weight_on_wheels": False,
                    "radio_altitude_m": 30.0 if index == 19 else (100.0 if index == 18 else 15.0),
                    "lateral_deviation_m": 2.0,
                    "vertical_speed_mps": -2.5,
                },
            }
        )
    path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")


def _row(index: int, holdout: bool = False) -> dict:
    fault = "sensor_bias" if index % 2 else "engine_asymmetry"
    scenario = f"{'holdout_' if holdout else ''}scenario_{index:04d}"
    return {
        "schema_version": 1,
        "label_id": f"label_{scenario}",
        "conditions": {
            "scenario_name": scenario,
            "spawn_distance_nm": 10.0 + index,
            "lateral_offset_nm": 0.2 * index,
            "intercept_angle_deg": 3.0 + index,
            "initial_speed_kt": 150.0 + index,
            "weather": {
                "wind_dir_deg": 30.0 * index,
                "wind_speed_kt": 5.0 + index,
                "gust_kt": 1.0,
                "turbulence": 0.1,
            },
            "faults_enabled": [fault],
            "fault_category": fault,
            "faults": {
                "enabled": [fault],
                "bias": 0.1 * index,
                "effectiveness": 1.0 - 0.05 * index,
            },
        },
        "target": {
            "best_profile": f"profile_{index}",
            "best_pid_corrections_from_v2_baseline": {
                "pid.localizer.kp": 0.1 * index,
                "geometric_profile_altitude_bias_m": -5.0 * index,
            },
        },
        "observer": {
            "neural_pid_observer": {
                "available": True,
                "observer_kind": "deterministic_pd_pinn_scaffold",
                "hidden_state_estimates": {
                    "final_cross_track_rms_m": 10.0 + index,
                    "sensor_glideslope_bias_median_m": -2.0 * index,
                    "energy_residual_rms": 1.5 * index,
                },
                "physics_residuals": {
                    "glideslope_bias_removed_residual_max_m": 0.1 * index,
                },
                "quality_flags": {
                    "has_control_response_observation": True,
                },
            },
        },
        "quality": {
            "usable_for_supervised_training": True,
            "quality_weight": 1.0 if index < 3 else 0.5,
            "features": {"quality_weight": 1.0 if index < 3 else 0.5},
        },
    }


def _observer_target_row(index: int, holdout: bool = False) -> dict:
    scenario = f"{'holdout_' if holdout else ''}observer_scenario_{index:04d}"
    return {
        "schema_version": 1,
        "row_id": f"observer_label_{scenario}",
        "scenario": {
            "scenario_name": scenario,
            "fault_category": "engine_asymmetry" if index % 2 else "wind_gust",
            "faults_enabled": ["engine_asymmetry"] if index % 2 else ["wind_gust"],
        },
        "observer_input_features": {
            "observer.hidden_state.cross_track_rms_m": 20.0 + index,
            "observer.hidden_state.heading_error_rms_deg": 0.5 * index,
            "observer.hidden_state.speed_error_rms_kt": 2.0 + index,
            "observer.physics_residuals.energy_residual_rms": 0.25 * index,
            "objective.threshold.lateral_deviation_m": -3.0 + index,
        },
        "hidden_state_targets": {
            "runway_crosswind_kt": -4.0 + 0.5 * index,
            "runway_headwind_kt": 3.0 + 0.25 * index,
            "wind_speed_kt": 5.0 + index,
            "has_engine_asymmetry": 1.0 if index % 2 else 0.0,
            "engine_asymmetry_ratio": 0.1 * index if index % 2 else 0.0,
            "control_effectiveness": 1.0 - 0.02 * index,
            "gross_weight_kg": None,
        },
        "physics_residual_targets": {
            "energy_residual_rms": 0.25 * index,
            "glideslope_bias_removed_residual_max_m": 0.1 * index,
        },
        "training_contract": {
            "live_control_consumes_observer": False,
            "ppo_training_allowed": False,
        },
    }


class NeuralPidTunerTests(unittest.TestCase):
    def test_reference_agreement_accepts_unbiased_clean_telemetry(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            _write_reference_telemetry(telemetry, geometric_bias_m=0.0)

            report = analyze_reference_agreement(telemetry)

            self.assertEqual(report["diagnosis"], "reference_agreement_ok")
            self.assertTrue(report["gates"]["geometric_real_offset_abs_le_8m"])
            self.assertTrue(report["gates"]["raw_ils_threshold_abs_le_0_5dot"])

    def test_reference_agreement_detects_stable_profile_bias(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            _write_reference_telemetry(telemetry, geometric_bias_m=-36.0)

            report = analyze_reference_agreement(telemetry)

            self.assertEqual(report["diagnosis"], "profile_bias_or_reference_offset")
            self.assertFalse(report["gates"]["geometric_real_offset_abs_le_8m"])
            self.assertTrue(report["gates"]["geometric_real_residual_max_abs_le_10m"])

    def test_reference_agreement_excludes_terminal_and_post_touchdown_packets_from_correlation(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            _write_reference_telemetry(telemetry, geometric_bias_m=0.0)
            rows = [json.loads(line) for line in telemetry.read_text(encoding="utf-8").splitlines() if line]
            rows.extend(
                {
                    "seq": 100 + index,
                    "phase": "ROLLOUT",
                    "errors": {
                        "glideslope_dots": 0.1 if index == 0 else (-2.0 if index % 2 else 2.0),
                        "geometric_error_m": 0.0,
                        "real_geometric_error_m": 0.0,
                    },
                    "state": {
                        "distance_to_threshold_m": 0.0,
                        "weight_on_wheels": True,
                        "radio_altitude_m": 0.0,
                    },
                }
                for index in range(20)
            )
            telemetry.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")

            report = analyze_reference_agreement(telemetry)

        self.assertEqual(report["diagnosis"], "reference_agreement_ok")
        self.assertEqual(report["reference_correlation_min_distance_m"], 1000.0)
        self.assertEqual(report["paired_final_sample_count"], 18)

    def test_reference_agreement_uses_airborne_30m_ils_not_flare_packets(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            rows = [
                {
                    "seq": 1,
                    "phase": "APPROACH",
                    "errors": {
                        "glideslope_dots": -0.2,
                        "geometric_error_m": 2.0,
                        "real_geometric_error_m": 2.0,
                    },
                    "state": {
                        "distance_to_threshold_m": 240.0,
                        "weight_on_wheels": False,
                        "baro_altitude_m": 200.0,
                        "radio_altitude_m": 30.0,
                    },
                },
                {
                    "seq": 2,
                    "phase": "FLARE",
                    "errors": {
                        "glideslope_dots": -2.4,
                        "geometric_error_m": 1.0,
                        "real_geometric_error_m": 1.0,
                    },
                    "state": {
                        "distance_to_threshold_m": 0.0,
                        "weight_on_wheels": False,
                        "radio_altitude_m": 2.0,
                    },
                },
                {
                    "seq": 3,
                    "phase": "ROLLOUT",
                    "errors": {
                        "glideslope_dots": 2.4,
                        "geometric_error_m": 0.0,
                        "real_geometric_error_m": 0.0,
                    },
                    "state": {
                        "distance_to_threshold_m": 0.0,
                        "weight_on_wheels": True,
                        "radio_altitude_m": 0.0,
                    },
                },
            ]
            telemetry.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")

            report = analyze_reference_agreement(telemetry)

        self.assertEqual(report["threshold"]["measurement_source"], "closest_airborne_at_threshold_radio_altitude")
        self.assertEqual(report["threshold"]["distance_to_threshold_m"], 240.0)
        self.assertEqual(report["threshold"]["raw_ils_glideslope_dots"], -0.2)
        self.assertEqual(report["threshold"]["estimated_surface_elevation_m"], 170.0)
        self.assertTrue(report["gates"]["raw_ils_threshold_abs_le_0_5dot"])

    def test_reference_agreement_requires_an_airborne_30m_ils_packet(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            telemetry.write_text(
                json.dumps(
                    {
                        "seq": 1,
                        "phase": "FLARE",
                        "errors": {"glideslope_dots": 0.0, "geometric_error_m": 0.0},
                        "state": {"distance_to_threshold_m": 0.0, "weight_on_wheels": False},
                    }
                )
                + "\n",
                encoding="utf-8",
            )

            report = analyze_reference_agreement(telemetry)

        self.assertIsNone(report["threshold"]["measurement_source"])
        self.assertFalse(report["gates"]["raw_ils_threshold_abs_le_0_5dot"])

    def test_reference_agreement_does_not_use_flare_needle_for_30m_gate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            rows = [
                {
                    "seq": 1,
                    "phase": "APPROACH",
                    "errors": {"glideslope_dots": 0.2, "geometric_error_m": -4.0, "real_geometric_error_m": -4.0},
                    "state": {"distance_to_threshold_m": 250.0, "weight_on_wheels": False, "radio_altitude_m": 30.4},
                },
                {
                    "seq": 2,
                    "phase": "FLARE",
                    "errors": {"glideslope_dots": -2.5, "geometric_error_m": -3.0, "real_geometric_error_m": -3.0},
                    "state": {"distance_to_threshold_m": 20.0, "weight_on_wheels": False, "radio_altitude_m": 14.0},
                },
            ]
            telemetry.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")

            report = analyze_reference_agreement(telemetry)

        self.assertEqual(report["threshold"]["distance_to_threshold_m"], 250.0)
        self.assertEqual(report["threshold"]["raw_ils_glideslope_dots"], 0.2)
        self.assertTrue(report["gates"]["raw_ils_threshold_abs_le_0_5dot"])

    def test_reference_agreement_reports_upstream_airborne_ils_saturation_without_relaxing_gates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            rows = [
                {
                    "seq": 1,
                    "errors": {"glideslope_dots": -0.4, "real_geometric_error_m": -4.0},
                    "state": {"distance_to_threshold_m": 900.0, "weight_on_wheels": False, "radio_altitude_m": 62.0},
                },
                {
                    "seq": 2,
                    "errors": {"glideslope_dots": -2.5, "real_geometric_error_m": -5.0},
                    "state": {"distance_to_threshold_m": 430.0, "weight_on_wheels": False, "radio_altitude_m": 34.0},
                },
                {
                    "seq": 3,
                    "errors": {"glideslope_dots": -2.5, "real_geometric_error_m": -5.0},
                    "state": {"distance_to_threshold_m": 20.0, "weight_on_wheels": False, "radio_altitude_m": 12.0},
                },
            ]
            telemetry.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")

            report = analyze_reference_agreement(telemetry)

        saturation = report["raw_ils_saturation"]
        self.assertTrue(saturation["saturated"])
        self.assertEqual(saturation["onset_distance_to_threshold_m"], 430.0)
        self.assertEqual(saturation["raw_ils_glideslope_dots"], -2.5)
        self.assertEqual(saturation["real_geometric_error_m"], -5.0)
        self.assertFalse(report["gates"]["raw_ils_threshold_abs_le_0_5dot"])

    def test_reference_agreement_understands_logged_ils_control_polarity(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            telemetry = Path(tmp) / "telemetry.jsonl"
            rows = []
            for index in range(20):
                distance = 6200.0 - index * 300.0
                real_gerr = 10.0 - index
                rows.append(
                    {
                        "seq": index,
                        "phase": "GLIDESLOPE_TRACK",
                        "guidance": {"glideslope_vertical_sign": 1.0},
                        "errors": {
                            # With sign +1 the controller expects a negative
                            # raw dot while the aircraft is below the path.
                            "glideslope_dots": -real_gerr / 20.0,
                            "geometric_error_m": real_gerr,
                            "real_geometric_error_m": real_gerr,
                            "heading_deg": 0.5,
                        },
                        "state": {
                            "distance_to_threshold_m": distance,
                            "radio_altitude_m": 15.0,
                            "lateral_deviation_m": 2.0,
                            "vertical_speed_mps": -2.5,
                        },
                    }
                )
            telemetry.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")

            report = analyze_reference_agreement(telemetry)

        self.assertEqual(report["agreement"]["glideslope_vertical_sign"], 1.0)
        self.assertEqual(report["agreement"]["glideslope_vertical_sign_source"], "telemetry")
        self.assertGreater(report["agreement"]["normalized_raw_ils_vs_real_corr"], 0.99)
        self.assertTrue(report["gates"]["raw_ils_control_polarity_agrees_or_insufficient"])

    def test_reference_agreement_refines_low_correlation_with_stable_runtime_nav(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            telemetry = root / "telemetry.jsonl"
            rows = []
            for index in range(20):
                rows.append(
                    {
                        "seq": index,
                        "phase": "GLIDESLOPE_TRACK",
                        "guidance": {"glideslope_vertical_sign": 1.0},
                        "errors": {
                            "glideslope_dots": float((index % 4) - 1.5),
                            "geometric_error_m": float(index - 10),
                            "real_geometric_error_m": float(index - 10),
                        },
                        "state": {"distance_to_threshold_m": 6200.0 - index * 300.0},
                    }
                )
            telemetry.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            nav_status = root / "nav_runtime_status_samples.json"
            nav_status.write_text(
                json.dumps(
                    [
                        {
                            "reply": {
                                "position": {"distance_to_threshold_m": 1200.0},
                                "nav1": {"frequency_hz_10khz": 10910.0},
                                "glideslope": {
                                    "selected_source": "hsi_vdef_dots",
                                    "hsi_flag": 0.0,
                                    "nav1_flag": 0.0,
                                },
                            }
                        }
                        for _ in range(5)
                    ]
                ),
                encoding="utf-8",
            )

            report = analyze_reference_agreement(telemetry, nav_status)

        self.assertEqual(report["diagnosis"], "stable_ils_geometry_reference_disagreement")
        self.assertTrue(report["runtime_nav"]["stable_valid_ils"])
        self.assertFalse(report["gates"]["raw_real_correlation_abs_ge_0_35_or_insufficient"])

    def test_reference_agreement_ignores_terminal_invalid_nav_reply(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text(
                "\n".join(
                    json.dumps(
                        {
                            "seq": index,
                            "phase": "GLIDESLOPE_TRACK",
                            "guidance": {"glideslope_vertical_sign": 1.0},
                            "errors": {
                                "glideslope_dots": float((index % 4) - 1.5),
                                "geometric_error_m": float(index - 10),
                                "real_geometric_error_m": float(index - 10),
                            },
                            "state": {"distance_to_threshold_m": 6200.0 - index * 300.0},
                        }
                    )
                    for index in range(20)
                )
                + "\n",
                encoding="utf-8",
            )
            nav_status = root / "nav_runtime_status_samples.json"
            valid_reply = {
                "position": {"distance_to_threshold_m": 1200.0},
                "nav1": {"frequency_hz_10khz": 10910.0},
                "glideslope": {
                    "selected_source": "hsi_vdef_dots",
                    "hsi_flag": 0.0,
                    "nav1_flag": 0.0,
                },
            }
            terminal_reply = {
                "position": {"distance_to_threshold_m": 0.0},
                "nav1": {"frequency_hz_10khz": 10910.0},
                "glideslope": {
                    "selected_source": "hsi_vdef_dots",
                    "hsi_flag": 1.0,
                    "nav1_flag": 1.0,
                },
            }
            nav_status.write_text(
                json.dumps([{"reply": valid_reply} for _ in range(5)] + [{"reply": terminal_reply}]),
                encoding="utf-8",
            )

            report = analyze_reference_agreement(telemetry, nav_status)

        self.assertTrue(report["runtime_nav"]["stable_valid_ils"])
        self.assertEqual(report["runtime_nav"]["reply_count"], 6)
        self.assertEqual(report["runtime_nav"]["approach_reply_count"], 5)
        self.assertEqual(report["runtime_nav"]["excluded_terminal_reply_count"], 1)

    def test_xppython_telemetry_default_port_comes_from_bridge_config(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / "PI_ISMPU_UDP_Bridge.json"
            config.write_text(json.dumps({"state_target_port": 50121}), encoding="utf-8")

            self.assertEqual(default_telemetry_port(config), 50121)

    def test_xppython_telemetry_default_port_falls_back_to_state_bind_port(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / "PI_ISMPU_UDP_Bridge.json"
            config.write_text(json.dumps({"state_bind_port": "50131"}), encoding="utf-8")

            self.assertEqual(default_telemetry_port(config), 50131)

    def test_xppython_telemetry_default_port_uses_explicit_fallback_for_missing_config(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "missing.json"

            self.assertEqual(default_telemetry_port(missing, fallback=50141), 50141)

    def test_feature_schema_includes_faults_and_weather(self) -> None:
        schema = build_feature_schema([_row(0), _row(1, holdout=True)])

        self.assertIn("weather.wind_speed_kt", schema["numeric_features"])
        self.assertIn("faults.bias", schema["numeric_features"])
        self.assertIn("observer.hidden_state.final_cross_track_rms_m", schema["numeric_features"])
        self.assertIn("observer.physics_residuals.glideslope_bias_removed_residual_max_m", schema["numeric_features"])
        self.assertIn("observer.quality_flags.has_control_response_observation", schema["numeric_features"])
        self.assertNotIn("conditions.random_seed", schema["numeric_features"])
        self.assertIn("fault_category=engine_asymmetry", schema["feature_names"])
        self.assertIn("fault_category=sensor_bias", schema["feature_names"])
        self.assertIn("observer_kind=deterministic_pd_pinn_scaffold", schema["feature_names"])

    def test_train_and_evaluate_write_artifacts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            rows = [_row(0), _row(1), _row(2), _row(3, holdout=True), _row(4, holdout=True)]
            dataset.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            out_dir = root / "model"

            train_metrics = train_model(dataset_path=dataset, out_dir=out_dir, alpha=10.0)
            eval_metrics = evaluate_model(model_path=out_dir / "model.json", dataset_path=dataset, out_dir=out_dir)

            self.assertEqual(train_metrics["row_count"], 5)
            self.assertEqual(eval_metrics["row_count"], 5)
            self.assertTrue((out_dir / "model.json").exists())
            self.assertTrue((out_dir / "metrics.json").exists())
            self.assertTrue((out_dir / "evaluation_metrics.json").exists())
            self.assertTrue((out_dir / "quality_report.md").exists())
            self.assertIn("fault_category_lookup_baseline", eval_metrics["test"])
            self.assertIn("normalized_mae_improvement_vs_fault_category_lookup", eval_metrics["test"])
            self.assertIn("Neural-PID Tuner Quality Report", (out_dir / "quality_report.md").read_text())
            prediction = json.loads((out_dir / "evaluation_predictions.jsonl").read_text(encoding="utf-8").splitlines()[0])
            self.assertIn("fault_category_lookup_prediction", prediction)

    def test_train_with_restricted_target_keys_and_shadow_advisory(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            rows = [_row(0), _row(1), _row(2), _row(3, holdout=True), _row(4, holdout=True)]
            dataset.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            target_keys = root / "target_keys.json"
            target_keys.write_text(
                json.dumps({"target_keys": ["pid.localizer.kp", "geometric_profile_altitude_bias_m"]}),
                encoding="utf-8",
            )
            out_dir = root / "model"
            metrics = train_model(dataset_path=dataset, out_dir=out_dir, alpha=10.0, target_keys_path=target_keys)

            self.assertEqual(metrics["target_count"], 2)
            model = json.loads((out_dir / "model.json").read_text(encoding="utf-8"))
            self.assertEqual(model["target_keys"], ["pid.localizer.kp", "geometric_profile_altitude_bias_m"])

            scenario = root / "scenario.json"
            scenario.write_text(json.dumps([rows[0]["conditions"]]), encoding="utf-8")
            advisory_summary = build_advisory(out_dir / "model.json", scenario, root / "shadow", run_id="unit")
            advisory_path = root / "shadow" / "unit" / "advisory.jsonl"
            advisory = json.loads(advisory_path.read_text(encoding="utf-8").splitlines()[0])

            self.assertEqual(advisory_summary["scenario_count"], 1)
            self.assertFalse(advisory["applied_to_controller"])
            self.assertEqual(set(advisory["predicted_pid_corrections"]), set(model["target_keys"]))
            self.assertIn("shield", advisory)
            self.assertIn("feature_ood", advisory)
            self.assertEqual(set(advisory["shielded_pid_corrections"]), set(model["target_keys"]))
            self.assertFalse(advisory["fallback_to_baseline_required"])
            self.assertFalse(advisory["feature_ood"]["fallback_to_baseline_required"])

    def test_train_multihead_tuner_partitions_model_outputs_by_head(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            dataset.write_text(
                "\n".join(json.dumps(_row(index, holdout=index >= 4)) for index in range(6)) + "\n",
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(
                json.dumps({"target_keys": ["pid.localizer.kp", "geometric_profile_altitude_bias_m"]}),
                encoding="utf-8",
            )
            heads = root / "heads.json"
            heads.write_text(
                json.dumps(
                    {
                        "actor_output_kind": "pid_correction_deltas",
                        "may_output_direct_controls": False,
                        "heads": [
                            {"name": "lateral_localizer", "keys": ["pid.localizer.kp"]},
                            {"name": "vertical_profile", "keys": ["geometric_profile_altitude_bias_m"]},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            out_dir = root / "multihead"

            metrics = train_multihead_model(
                dataset_path=dataset,
                out_dir=out_dir,
                alpha=10.0,
                target_keys_path=target_keys,
                actor_heads_path=heads,
            )

            model = json.loads((out_dir / "model.json").read_text(encoding="utf-8"))
            prediction_rows = (out_dir / "evaluation_predictions.jsonl").read_text(encoding="utf-8").splitlines()
            prediction = predict_multihead_corrections(model, _row(0))

            self.assertEqual(metrics["algorithm"], "weighted_multihead_ridge_numpy")
            self.assertEqual(metrics["target_count"], 2)
            self.assertEqual(metrics["head_count"], 2)
            self.assertEqual([head["name"] for head in model["heads"]], ["lateral_localizer", "vertical_profile"])
            self.assertIn("heads", metrics["test"])
            self.assertIn("lateral_localizer", metrics["test"]["heads"])
            self.assertIn("vertical_profile", metrics["test"]["heads"])
            self.assertEqual(set(prediction), {"pid.localizer.kp", "geometric_profile_altitude_bias_m"})
            self.assertEqual(len(prediction_rows), 6)
            self.assertTrue((out_dir / "quality_report.md").exists())

    def test_shadow_advisory_accepts_multihead_model_without_control_application(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            rows = [_row(index, holdout=index >= 4) for index in range(6)]
            dataset.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            target_keys = root / "target_keys.json"
            target_keys.write_text(
                json.dumps({"target_keys": ["pid.localizer.kp", "geometric_profile_altitude_bias_m"]}),
                encoding="utf-8",
            )
            heads = root / "heads.json"
            heads.write_text(
                json.dumps(
                    {
                        "actor_output_kind": "pid_correction_deltas",
                        "may_output_direct_controls": False,
                        "heads": [
                            {"name": "lateral_localizer", "keys": ["pid.localizer.kp"]},
                            {"name": "vertical_profile", "keys": ["geometric_profile_altitude_bias_m"]},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            model_dir = root / "multihead"
            train_multihead_model(
                dataset_path=dataset,
                out_dir=model_dir,
                alpha=10.0,
                target_keys_path=target_keys,
                actor_heads_path=heads,
            )
            scenario = root / "scenario.json"
            scenario.write_text(json.dumps([rows[0]["conditions"]]), encoding="utf-8")

            summary = build_advisory(model_dir / "model.json", scenario, root / "shadow", run_id="multihead")
            advisory = json.loads((root / "shadow" / "multihead" / "advisory.jsonl").read_text(encoding="utf-8").splitlines()[0])

            self.assertEqual(summary["scenario_count"], 1)
            self.assertEqual(summary["target_count"], 2)
            self.assertFalse(advisory["applied_to_controller"])
            self.assertEqual(advisory["advisory_mode"], "shadow_only")
            self.assertEqual(advisory["model_algorithm"], "weighted_multihead_ridge_numpy")
            self.assertEqual(set(advisory["predicted_pid_corrections"]), {"pid.localizer.kp", "geometric_profile_altitude_bias_m"})
            self.assertEqual(set(advisory["shielded_pid_corrections"]), {"pid.localizer.kp", "geometric_profile_altitude_bias_m"})
            self.assertIn("feature_ood", advisory)
            self.assertFalse(advisory["fallback_to_baseline_required"])

    def test_shadow_advisory_blocks_feature_ood_without_correction_shield_fallback(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            rows = [_row(0), _row(1), _row(2), _row(3, holdout=True), _row(4, holdout=True)]
            dataset.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            target_keys = root / "target_keys.json"
            target_keys.write_text(
                json.dumps({"target_keys": ["pid.localizer.kp", "geometric_profile_altitude_bias_m"]}),
                encoding="utf-8",
            )
            out_dir = root / "model"
            train_model(dataset_path=dataset, out_dir=out_dir, alpha=10.0, target_keys_path=target_keys)

            model = json.loads((out_dir / "model.json").read_text(encoding="utf-8"))
            extreme = rows[0]["conditions"].copy()
            extreme["scenario_name"] = "feature_ood_unit"
            extreme["spawn_distance_nm"] = 999.0
            extreme["initial_speed_kt"] = 999.0
            self.assertTrue(
                evaluate_feature_ood(
                    model,
                    {"conditions": extreme},
                    config={"enabled": True, "max_normalized_l2": 0.01},
                )["fallback_to_baseline_required"]
            )

            scenario = root / "scenario.json"
            scenario.write_text(json.dumps([extreme]), encoding="utf-8")
            shield_config = root / "shield.json"
            shield_config.write_text(
                json.dumps(
                    {
                        "name": "unit_feature_ood_shield",
                        "feature_ood": {
                            "enabled": True,
                            "max_normalized_l2": 0.01,
                            "fallback_to_baseline_on_ood": True,
                        },
                    }
                ),
                encoding="utf-8",
            )

            summary = build_advisory(
                out_dir / "model.json",
                scenario,
                root / "shadow",
                run_id="feature_ood",
                shield_config_path=shield_config,
            )
            advisory = json.loads(
                (root / "shadow" / "feature_ood" / "advisory.jsonl").read_text(encoding="utf-8").splitlines()[0]
            )

            self.assertTrue(advisory["feature_ood"]["fallback_to_baseline_required"])
            self.assertTrue(advisory["fallback_to_baseline_required"])
            self.assertIn("feature_ood", advisory["fallback_reasons"])
            self.assertEqual(summary["shield_fallback_count"], 0)
            self.assertEqual(summary["feature_ood_fallback_count"], 1)
            self.assertEqual(summary["safety_fallback_count"], 1)

    def test_neural_pid_shield_clips_rate_limits_and_flags_ood(self) -> None:
        config = {
            "name": "unit_shield",
            "penalty_hard_bound": 1.0,
            "penalty_rate_limit": 0.5,
            "penalty_ood": 3.0,
            "hard_bounds": {
                "pid.localizer.kp": {"min": -1.0, "max": 1.0},
                "max_roll_command_deg": {"min": -2.0, "max": 2.0},
            },
            "rate_limits": {
                "pid.localizer.kp": 0.25,
            },
            "ood": {"enabled": True, "max_normalized_l2": 0.8},
        }

        result = shield_pid_corrections(
            {"pid.localizer.kp": 2.4, "max_roll_command_deg": 2.0},
            previous={"pid.localizer.kp": 0.1},
            config=config,
        )

        self.assertEqual(result["shielded_pid_corrections"]["pid.localizer.kp"], 0.35)
        self.assertEqual(result["shielded_pid_corrections"]["max_roll_command_deg"], 2.0)
        self.assertIn("hard_bound", result["activated_kinds"])
        self.assertIn("rate_limit", result["activated_kinds"])
        self.assertIn("ood", result["activated_kinds"])
        self.assertTrue(result["fallback_to_baseline_required"])

    def test_neural_pid_objective_prefers_stable_centerline_tracking(self) -> None:
        def record(
            seq: int,
            distance: float,
            lateral: float,
            gerr: float,
            ias_mps: float,
            vs_mps: float,
            heading_error: float,
            pitch_cmd: float,
            roll_cmd: float,
        ) -> dict:
            return {
                "seq": seq,
                "errors": {
                    "real_geometric_error_m": gerr,
                    "geometric_error_m": gerr,
                    "heading_deg": heading_error,
                },
                "state": {
                    "distance_to_threshold_m": distance,
                    "lateral_deviation_m": lateral,
                    "ias_mps": ias_mps,
                    "vertical_speed_mps": vs_mps,
                    "weight_on_wheels": False,
                },
                "command": {
                    "pitch_cmd_deg": pitch_cmd,
                    "roll_cmd_deg": roll_cmd,
                    "throttle_norm": 0.45,
                    "speedbrake_cmd_ratio": 0.0,
                },
            }

        good = [
            record(1, 9000.0, 14.0, 4.0, 72.0, -3.0, 1.2, -1.0, 2.0),
            record(2, 5000.0, 8.0, 2.5, 72.0, -3.5, 0.9, -1.2, 1.5),
            record(3, 100.0, 6.0, 1.0, 71.0, -3.8, 0.5, -1.0, 0.8),
        ]
        bad = [
            record(1, 9000.0, 180.0, -70.0, 88.0, -11.0, 12.0, -11.0, 17.0),
            record(2, 5000.0, 140.0, -55.0, 90.0, -12.0, 10.0, -11.2, 17.2),
            record(3, 100.0, 80.0, -40.0, 91.0, -9.0, 8.0, -10.8, 16.8),
        ]

        good_result = evaluate_neural_pid_objective(good)
        bad_result = evaluate_neural_pid_objective(bad)

        self.assertLess(good_result["total_loss"], bad_result["total_loss"])
        self.assertLess(good_result["components"]["path_lateral"]["weighted"], bad_result["components"]["path_lateral"]["weighted"])
        self.assertLess(good_result["components"]["saturation"]["weighted"], bad_result["components"]["saturation"]["weighted"])

    def test_neural_pid_objective_penalizes_threshold_ballooning(self) -> None:
        def record(vs_mps: float) -> dict:
            return {
                "seq": 1,
                "errors": {
                    "real_geometric_error_m": -2.0,
                    "geometric_error_m": -2.0,
                    "heading_deg": 0.4,
                },
                "state": {
                    "distance_to_threshold_m": 80.0,
                    "lateral_deviation_m": 4.0,
                    "ias_mps": 72.0,
                    "vertical_speed_mps": vs_mps,
                    "weight_on_wheels": False,
                },
                "command": {
                    "pitch_cmd_deg": -0.4,
                    "roll_cmd_deg": 0.1,
                    "throttle_norm": 0.25,
                    "speedbrake_cmd_ratio": 0.0,
                },
            }

        descending = evaluate_neural_pid_objective([record(-1.2)])
        climbing = evaluate_neural_pid_objective([record(1.4)])

        self.assertEqual(descending["components"]["threshold_upward_vs"]["weighted"], 0.0)
        self.assertGreater(climbing["components"]["threshold_upward_vs"]["weighted"], 0.0)
        self.assertGreater(climbing["total_loss"], descending["total_loss"])
        self.assertAlmostEqual(climbing["diagnostics"]["threshold_upward_vs_excess_mps"], 1.1)

    def test_neural_pid_objective_penalizes_threshold_glideslope_saturation(self) -> None:
        def record(gs_dots: float) -> dict:
            return {
                "seq": 1,
                "errors": {
                    "real_geometric_error_m": -2.0,
                    "geometric_error_m": -2.0,
                    "glideslope_dots": gs_dots,
                    "heading_deg": 0.4,
                },
                "state": {
                    "distance_to_threshold_m": 60.0,
                    "lateral_deviation_m": 4.0,
                    "ias_mps": 72.0,
                    "vertical_speed_mps": -2.2,
                    "weight_on_wheels": False,
                },
                "command": {
                    "pitch_cmd_deg": -0.4,
                    "roll_cmd_deg": 0.1,
                    "throttle_norm": 0.25,
                    "speedbrake_cmd_ratio": 0.0,
                },
            }

        centered = evaluate_neural_pid_objective([record(0.1)])
        saturated = evaluate_neural_pid_objective([record(-2.5)])

        self.assertEqual(centered["components"]["threshold_glideslope_saturation"]["weighted"], 0.0)
        self.assertGreater(saturated["components"]["threshold_glideslope_saturation"]["weighted"], 0.0)
        self.assertGreater(saturated["total_loss"], centered["total_loss"])
        self.assertAlmostEqual(saturated["threshold"]["glideslope_dots"], -2.5)

    def test_neural_pid_objective_penalizes_parallel_offset_final_track(self) -> None:
        def record(heading_error: float) -> dict:
            return {
                "seq": 1,
                "phase": "APPROACH",
                "errors": {
                    "real_geometric_error_m": 2.0,
                    "geometric_error_m": 2.0,
                    "heading_deg": heading_error,
                },
                "state": {
                    "distance_to_threshold_m": 5000.0,
                    "lateral_deviation_m": 80.0,
                    "ias_mps": 72.0,
                    "vertical_speed_mps": -3.0,
                    "weight_on_wheels": False,
                },
                "command": {
                    "pitch_cmd_deg": -0.8,
                    "roll_cmd_deg": 2.0,
                    "throttle_norm": 0.35,
                    "speedbrake_cmd_ratio": 0.0,
                },
            }

        converging = evaluate_neural_pid_objective([record(9.0)])
        parallel = evaluate_neural_pid_objective([record(2.0)])

        self.assertEqual(converging["components"]["parallel_offset"]["weighted"], 0.0)
        self.assertGreater(parallel["components"]["parallel_offset"]["weighted"], 0.0)
        self.assertEqual(parallel["diagnostics"]["parallel_offset_count"], 1)

    def test_candidate_sweep_diagnosis_tags_parallel_lateral_offset(self) -> None:
        result = {
            "stage": "midcourse_reject",
            "unsafe_reason": "midcourse_reject:parallel_latdev_abs_ge_55_m_heading_abs_le_4_deg",
            "midcourse_reject_snapshot": {
                "distance_to_threshold_m": 4148.2,
                "localizer_dots": -0.22,
                "lateral_deviation_m": 55.3,
                "heading_error_deg": -1.8,
                "geometric_error_m": -23.0,
                "ias_mps": 80.1,
                "vertical_speed_mps": -3.9,
                "pitch_cmd_deg": -2.684,
                "roll_cmd_deg": -3.366,
                "throttle_norm": 0.18,
                "speedbrake_cmd_ratio": 0.0,
            },
        }

        diagnosis = _diagnose_collect_result(result)

        self.assertIn("lateral_offset_high", diagnosis["tags"])
        self.assertIn("parallel_lateral_offset", diagnosis["tags"])
        self.assertIn("near-runway heading", diagnosis["summary"])

    def test_neural_pid_objective_penalizes_shield_fallback(self) -> None:
        records = [
            {
                "seq": 1,
                "errors": {"real_geometric_error_m": 1.0, "geometric_error_m": 1.0, "heading_deg": 0.2},
                "state": {
                    "distance_to_threshold_m": 100.0,
                    "lateral_deviation_m": 2.0,
                    "ias_mps": 72.0,
                    "vertical_speed_mps": -2.5,
                    "weight_on_wheels": False,
                },
                "command": {
                    "pitch_cmd_deg": -0.5,
                    "roll_cmd_deg": 0.2,
                    "throttle_norm": 0.4,
                    "speedbrake_cmd_ratio": 0.0,
                },
            }
        ]

        clean = evaluate_neural_pid_objective(records)
        fallback = evaluate_neural_pid_objective(
            records,
            shield_report={"penalty": 3.0, "activation_count": 1, "fallback_to_baseline_required": True},
        )

        self.assertGreater(fallback["total_loss"], clean["total_loss"] + 10.0)
        self.assertEqual(fallback["diagnostics"]["shield_activation_count"], 1)
        self.assertTrue(fallback["diagnostics"]["shield_fallback_to_baseline_required"])

    def test_neural_pid_objective_does_not_treat_rollout_as_pre_threshold_touchdown(self) -> None:
        result = evaluate_neural_pid_objective(
            [
                {
                    "seq": 1,
                    "phase": "ROLLOUT",
                    "errors": {"real_geometric_error_m": 1.0, "geometric_error_m": 1.0, "heading_deg": 0.2},
                    "state": {
                        "distance_to_threshold_m": 400.0,
                        "lateral_deviation_m": 5.0,
                        "ias_mps": 30.0,
                        "vertical_speed_mps": -0.1,
                        "weight_on_wheels": True,
                    },
                    "command": {
                        "pitch_cmd_deg": -1.0,
                        "roll_cmd_deg": 0.0,
                        "throttle_norm": 0.0,
                        "speedbrake_cmd_ratio": 1.0,
                    },
                }
            ]
        )

        self.assertEqual(result["diagnostics"]["pre_threshold_wow_count"], 0)

    def test_neural_pid_observer_estimates_bias_energy_and_response_features(self) -> None:
        def record(seq: int, distance: float, lateral: float, heading: float, roll: float, roll_cmd: float) -> dict:
            return {
                "seq": seq,
                "errors": {
                    "real_geometric_error_m": 4.0 - seq * 0.2,
                    "geometric_error_m": 14.0 - seq * 0.2,
                    "heading_deg": heading,
                },
                "state": {
                    "distance_to_threshold_m": distance,
                    "lateral_deviation_m": lateral,
                    "ias_mps": 78.0,
                    "vertical_speed_mps": -3.0,
                    "roll_deg": roll,
                },
                "command": {
                    "roll_cmd_deg": roll_cmd,
                    "throttle_norm": 0.08,
                    "speedbrake_cmd_ratio": 0.10,
                },
            }

        records = [
            record(1, 9000.0, 80.0, -5.0, 0.0, 4.0),
            record(2, 7000.0, 55.0, -3.5, 1.5, 4.0),
            record(3, 5000.0, 30.0, -2.0, 2.5, 3.0),
            record(4, 3000.0, 15.0, -1.0, 2.8, 2.0),
        ]

        result = estimate_observer_features(records)
        estimates = result["hidden_state_estimates"]

        self.assertEqual(result["observer_kind"], "deterministic_pd_pinn_scaffold")
        self.assertEqual(result["used_sample_count"], 4)
        self.assertAlmostEqual(estimates["sensor_glideslope_bias_median_m"], 10.0)
        self.assertGreater(estimates["final_cross_track_rms_m"], 0.0)
        self.assertGreater(estimates["heading_response_ratio_proxy"], 0.0)
        self.assertGreater(estimates["energy_residual_rms"], 0.0)
        self.assertGreater(estimates["low_throttle_fast_ratio"], 0.0)
        self.assertTrue(result["quality_flags"]["has_control_response_observation"])

    def test_candidate_sweep_score_collection_adds_neural_pid_objective(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            collection = root / "collection"
            scenario_dir = collection / "0000_unit"
            scenario_dir.mkdir(parents=True)
            telemetry = scenario_dir / "telemetry.jsonl"
            telemetry.write_text(
                json.dumps(
                    {
                        "seq": 1,
                        "phase": "APPROACH",
                        "errors": {
                            "real_geometric_error_m": 2.0,
                            "geometric_error_m": 2.0,
                            "localizer_dots": 0.01,
                            "heading_deg": 0.2,
                        },
                        "state": {
                            "distance_to_threshold_m": 100.0,
                            "lateral_deviation_m": 3.0,
                            "radio_altitude_m": 17.0,
                            "ias_mps": 72.0,
                            "vertical_speed_mps": -2.8,
                            "weight_on_wheels": False,
                        },
                        "command": {
                            "pitch_cmd_deg": -0.8,
                            "roll_cmd_deg": 0.2,
                            "throttle_norm": 0.42,
                            "speedbrake_cmd_ratio": 0.0,
                        },
                    }
                )
                + "\n",
                encoding="utf-8",
            )
            controller_config = root / "pid.json"
            controller_config.write_text("{}", encoding="utf-8")

            with (
                patch("scripts.run_pid_candidate_sweep.export_collection"),
                patch(
                    "scripts.run_pid_candidate_sweep.check_collection",
                    return_value=[{"accepted": True, "threshold": {"lateral_deviation_m": 3.0}}],
                ),
            ):
                result = _score_collection(collection, controller_config, "unit")

            self.assertIn("neural_pid_objective", result)
            self.assertIsNone(result["neural_pid_objective_error"])
            self.assertGreater(result["neural_pid_objective"]["total_loss"], 0.0)
            self.assertEqual(result["neural_pid_objective"]["threshold"]["lateral_deviation_m"], 3.0)

    def test_step3_dataset_preserves_selected_candidate_neural_pid_objective(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sweeps = root / "sweeps"
            sweep = sweeps / "unit_sweep"
            sweep.mkdir(parents=True)
            baseline = root / "pid_v2_accepted.json"
            base_config = root / "base.json"
            candidate_config = root / "candidate.json"
            baseline.write_text(json.dumps({"pid": {"localizer": {"kp": 1.0}}}), encoding="utf-8")
            base_config.write_text(json.dumps({"pid": {"localizer": {"kp": 1.0}}}), encoding="utf-8")
            candidate_config.write_text(json.dumps({"pid": {"localizer": {"kp": 1.2}}}), encoding="utf-8")
            (sweep / "manifest.json").write_text(
                json.dumps({"base_profile": "pid_v2_accepted", "profiles": "profiles.json"}),
                encoding="utf-8",
            )
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [
                        {
                            "scenario": {
                                "name": "objective_case",
                                "random_seed": 7,
                                "faults": {"enabled": []},
                            },
                            "candidate_results": [
                                {
                                    "profile": "pid_v2_accepted",
                                    "config": str(base_config),
                                    "score": {"score": 10.0},
                                    "quality": {"accepted": False, "threshold": {}, "warnings": [], "flags": []},
                                },
                                {
                                    "profile": "pid_objective_best",
                                    "config": str(candidate_config),
                                    "score": {"score": 4.0},
                                    "quality": {"accepted": True, "threshold": {}, "warnings": [], "flags": []},
                                    "telemetry_jsonl": "runs/unit/telemetry.jsonl",
                                    "neural_pid_objective": {
                                        "schema_version": 1,
                                        "total_loss": 1.25,
                                        "reward": -1.25,
                                        "components": {
                                            "path_lateral": {"weighted": 0.1},
                                            "threshold_upward_vs": {"weighted": 0.0},
                                        },
                                        "diagnostics": {"xte_rms_m": 3.0},
                                        "threshold": {"lateral_deviation_m": 2.0},
                                    },
                                },
                            ],
                            "best_profile": "pid_objective_best",
                            "best_score": 4.0,
                            "selection_policy": "accepted_then_score",
                            "best_quality_accepted": True,
                            "usable_for_supervised_training": True,
                            "label_quality": "accepted",
                            "best_quality_features": {
                                "accepted": True,
                                "quality_weight": 1.0,
                                "flags": [],
                                "warnings": [],
                                "threshold": {},
                            },
                            "best_pid_corrections": {"pid.localizer.kp": 0.2},
                        }
                    ]
                ),
                encoding="utf-8",
            )

            summary = build_dataset(sweeps, root / "dataset", baseline)
            rows = [
                json.loads(line)
                for line in (root / "dataset" / "best_pid_corrections_dataset.jsonl").read_text(encoding="utf-8").splitlines()
                if line.strip()
            ]

            self.assertEqual(summary["row_count"], 1)
            self.assertEqual(summary["neural_pid_objective_metrics"]["rows_with_objective"], 1)
            self.assertEqual(summary["neural_pid_objective_metrics"]["threshold_upward_vs_rows_with_component"], 1)
            self.assertEqual(summary["neural_pid_objective_metrics"]["threshold_upward_vs_rows_missing_component"], 0)
            self.assertEqual(summary["neural_pid_objective_metrics"]["total_loss_min"], 1.25)
            self.assertEqual(rows[0]["objective"]["neural_pid_objective"]["total_loss"], 1.25)
            self.assertEqual(rows[0]["objective"]["neural_pid_objective"]["diagnostics"]["xte_rms_m"], 3.0)
            self.assertAlmostEqual(rows[0]["target"]["best_pid_corrections_from_v2_baseline"]["pid.localizer.kp"], 0.2)

    def test_step3_dataset_prefers_lower_neural_objective_after_quality_weight(self) -> None:
        def candidate(name: str, score: float, total_loss: float) -> dict:
            return {
                "profile": name,
                "score": {"score": score},
                "quality": {
                    "accepted": True,
                    "flags": [],
                    "warnings": [],
                    "threshold_violations": [],
                    "threshold": {"vertical_speed_mps": -2.0, "real_geometric_error_m": -5.0},
                    "early_segment": {
                        "max_abs_vertical_speed_mps": 8.0,
                        "min_vertical_speed_mps": -8.0,
                        "vertical_drop_mps": 8.0,
                        "min_ias_kt": 140.0,
                    },
                    "final_segment": {"max_abs_vertical_speed_mps": 5.0},
                },
                "neural_pid_objective": {
                    "schema_version": 1,
                    "total_loss": total_loss,
                    "reward": -total_loss,
                    "components": {},
                    "diagnostics": {},
                    "threshold": {},
                },
            }

        selected, features, policy = _export_candidate(
            {
                "best_profile": "legacy_score_best",
                "selection_policy": "accepted_then_score",
                "candidate_results": [
                    candidate("legacy_score_best", score=1.0, total_loss=8.0),
                    candidate("ppo_objective_best", score=5.0, total_loss=2.0),
                ],
            }
        )

        self.assertEqual(selected["profile"], "ppo_objective_best")
        self.assertEqual(policy, "quality_weight_then_objective_then_score")
        self.assertEqual(features["quality_weight"], 1.0)

    def test_step3_dataset_guard_rejects_threshold_glideslope_saturation(self) -> None:
        selected, features, _policy = _export_candidate(
            {
                "best_profile": "pegged_gs",
                "selection_policy": "accepted_then_score",
                "candidate_results": [
                    {
                        "profile": "pegged_gs",
                        "score": {"score": 1.0},
                        "quality": {
                            "accepted": True,
                            "flags": [],
                            "warnings": [],
                            "threshold_violations": [],
                            "threshold": {
                                "vertical_speed_mps": -2.0,
                                "real_geometric_error_m": -5.0,
                                "glideslope_dots": -2.5,
                                "localizer_dots": 0.05,
                                "lateral_deviation_m": 2.0,
                                "heading_error_deg": 0.5,
                            },
                            "early_segment": {
                                "max_abs_vertical_speed_mps": 8.0,
                                "min_vertical_speed_mps": -8.0,
                                "vertical_drop_mps": 8.0,
                                "min_ias_kt": 140.0,
                            },
                            "final_segment": {"max_abs_vertical_speed_mps": 5.0},
                        },
                        "neural_pid_objective": {
                            "schema_version": 1,
                            "total_loss": 1.0,
                            "components": {"threshold_upward_vs": {"weighted": 0.0}},
                        },
                    }
                ],
            }
        )

        self.assertEqual(selected["profile"], "pegged_gs")
        self.assertFalse(features["accepted"])
        self.assertEqual(features["quality_weight"], 0.0)
        self.assertIn("threshold_glideslope_saturated", features["flags"])
        self.assertIn("threshold_glideslope_saturated", features["threshold_violations"])
        self.assertEqual(features["pid_tuning_diagnosis"]["primary"], "threshold_glideslope_saturated")

    def test_step3_dataset_marks_reference_repair_without_reclassifying_pid(self) -> None:
        _selected, features, _policy = _export_candidate(
            {
                "best_profile": "biased_reference",
                "selection_policy": "accepted_then_score",
                "candidate_results": [
                    {
                        "profile": "biased_reference",
                        "score": {"score": 1.0},
                        "quality": {
                            "accepted": True,
                            "flags": [],
                            "warnings": [],
                            "threshold_violations": [],
                            "threshold": {
                                "vertical_speed_mps": -2.0,
                                "real_geometric_error_m": -10.0,
                                "glideslope_dots": 0.3,
                                "localizer_dots": 0.05,
                                "lateral_deviation_m": 2.0,
                                "heading_error_deg": 0.5,
                            },
                            "early_segment": {
                                "max_abs_vertical_speed_mps": 8.0,
                                "min_vertical_speed_mps": -8.0,
                                "vertical_drop_mps": 8.0,
                                "min_ias_kt": 140.0,
                            },
                            "final_segment": {"max_abs_vertical_speed_mps": 5.0},
                        },
                        "reference_agreement": {
                            "schema_version": 1,
                            "diagnosis": "profile_bias_or_reference_offset",
                            "gates": {
                                "raw_ils_threshold_abs_le_0_5dot": False,
                                "real_gerr_threshold_abs_le_12m": True,
                                "geometric_real_offset_abs_le_8m": False,
                                "geometric_real_residual_max_abs_le_10m": True,
                            },
                            "agreement": {"geometric_minus_real_offset_median_m": -28.0},
                            "threshold": {
                                "raw_ils_glideslope_dots": 2.009,
                                "real_geometric_error_m": -10.0,
                            },
                        },
                    }
                ],
            }
        )

        disagreement = features["reference_disagreement"]
        self.assertTrue(features["accepted"])
        self.assertTrue(disagreement["requires_reference_repair"])
        self.assertEqual(
            disagreement["reference_repair_reason"],
            "biased_geometry_tracks_real_path_but_cockpit_ils_fails",
        )
        self.assertEqual(disagreement["profile_bias_m"], -28.0)
        self.assertEqual(disagreement["raw_ils_threshold_abs_dots"], 2.009)

    def test_sweep_candidate_adds_reference_diagnosis(self) -> None:
        candidate = _with_pid_tuning_diagnosis(
            {
                "quality": {"accepted": False, "threshold": {"glideslope_dots": 2.0}},
                "score": {"score": 10.0},
                "reference_agreement": {
                    "diagnosis": "profile_bias_or_reference_offset",
                    "gates": {
                        "raw_ils_threshold_abs_le_0_5dot": False,
                        "real_gerr_threshold_abs_le_12m": True,
                        "geometric_real_offset_abs_le_8m": False,
                        "geometric_real_residual_max_abs_le_10m": True,
                    },
                    "agreement": {"geometric_minus_real_offset_median_m": -28.0},
                    "threshold": {
                        "raw_ils_glideslope_dots": 2.009,
                        "real_geometric_error_m": -10.0,
                    },
                },
            }
        )

        diagnosis = candidate["reference_diagnosis"]
        self.assertTrue(diagnosis["requires_reference_repair"])
        self.assertEqual(diagnosis["profile_bias_m"], -28.0)
        self.assertEqual(
            diagnosis["reference_repair_reason"],
            "biased_geometry_tracks_real_path_but_cockpit_ils_fails",
        )

    def test_cockpit_ils_close_but_real_geometry_miss_requires_reference_repair(self) -> None:
        agreement = {
            "available": True,
            "diagnosis": "cockpit_ils_ok_but_geometric_profile_miss",
            "gates": {
                "raw_ils_threshold_abs_le_0_5dot": True,
                "real_gerr_threshold_abs_le_12m": False,
                "geometric_real_offset_abs_le_8m": True,
                "geometric_real_residual_max_abs_le_10m": True,
            },
            "threshold": {
                "raw_ils_glideslope_dots": 0.31,
                "real_geometric_error_m": -14.0,
            },
        }

        dataset_diagnosis = _reference_disagreement_features(agreement)
        sweep_diagnosis = _with_pid_tuning_diagnosis(
            {
                "quality": {"accepted": False, "threshold": {"glideslope_dots": 0.31}},
                "score": {"score": 10.0},
                "reference_agreement": agreement,
            }
        )["reference_diagnosis"]
        backlog_diagnosis = _reference_diagnosis_from_agreement(agreement)

        for diagnosis in (dataset_diagnosis, sweep_diagnosis, backlog_diagnosis):
            self.assertTrue(diagnosis["requires_reference_repair"])
            self.assertEqual(
                diagnosis["reference_repair_reason"],
                "cockpit_ils_close_but_real_geometry_misses_threshold",
            )

    def test_sweep_candidate_diagnoses_lateral_guidance_arbitration_conflict(self) -> None:
        candidate = _with_pid_tuning_diagnosis(
            {
                "quality": {
                    "accepted": False,
                    "flags": [
                        "threshold_not_in_acceptance_window",
                        "threshold_lateral_deviation_out_of_window",
                    ],
                    "warnings": [],
                    "threshold_violations": ["threshold_lateral_deviation_out_of_window"],
                    "threshold": {
                        "localizer_dots": 0.2,
                        "lateral_deviation_m": -18.0,
                        "heading_error_deg": 2.5,
                        "real_geometric_error_m": -8.0,
                        "radio_altitude_m": 24.0,
                        "vertical_speed_mps": -2.0,
                    },
                    "lateral_guidance_arbitration": {
                        "records": 180,
                        "source_counts": {
                            "drift_compensation": 80,
                            "final_axis_convergence": 30,
                            "localizer": 70,
                        },
                        "source_switch_count": 8,
                        "final_axis_source_count": 30,
                        "final_axis_source_ratio": 0.166,
                        "drift_compensation_source_count": 80,
                        "drift_compensation_source_ratio": 0.444,
                        "max_abs_lateral_deviation_m": 45.0,
                        "axis_drift_switch_conflict": True,
                    },
                    "pre_threshold": {
                        "max_abs_roll_cmd_deg": 6.0,
                        "max_abs_pitch_cmd_deg": 5.0,
                    },
                },
                "score": {"score": 10.0},
            }
        )

        diagnosis = candidate["pid_tuning_diagnosis"]
        self.assertEqual(diagnosis["primary"], "lateral_guidance_arbitration_conflict")
        self.assertIn("lateral_guidance_arbitration_conflict", diagnosis["tags"])
        self.assertEqual(
            diagnosis["evidence"]["lateral_guidance_source_counts"]["drift_compensation"],
            80,
        )

    def test_repair_backlog_reasons_include_reference_repair(self) -> None:
        reasons = _quality_reasons(
            {
                "selection_policy": "score_no_accepted",
                "candidate_results": [
                    {
                        "quality_accepted": False,
                        "reference_diagnosis": {
                            "available": True,
                            "diagnosis": "profile_bias_or_reference_offset",
                            "requires_reference_repair": True,
                            "reference_repair_reason": "biased_geometry_tracks_real_path_but_cockpit_ils_fails",
                        },
                    },
                    {
                        "quality_accepted": False,
                        "reference_agreement": {
                            "diagnosis": "profile_bias_or_reference_offset",
                            "gates": {
                                "raw_ils_threshold_abs_le_0_5dot": False,
                                "real_gerr_threshold_abs_le_12m": True,
                                "geometric_real_offset_abs_le_8m": False,
                                "geometric_real_residual_max_abs_le_10m": True,
                            },
                        },
                    }
                ],
            }
        )

        self.assertIn("reference:profile_bias_or_reference_offset", reasons)
        self.assertIn("reference_reason:biased_geometry_tracks_real_path_but_cockpit_ils_fails", reasons)
        self.assertIn("reference_repair_required:2/2", reasons)

    def test_repair_backlog_reasons_include_pid_diagnosis(self) -> None:
        reasons = _quality_reasons(
            {
                "selection_policy": "score_no_accepted",
                "candidate_results": [
                    {
                        "quality_accepted": False,
                        "pid_tuning_diagnosis": {
                            "primary": "lateral_guidance_arbitration_conflict",
                            "tags": ["lateral_guidance_arbitration_conflict"],
                        },
                    }
                ],
            }
        )

        self.assertIn("pid:lateral_guidance_arbitration_conflict", reasons)

    def test_step3_dataset_rejects_clean_no_bias_label_without_reference_agreement(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sweeps = root / "sweeps"
            sweep = sweeps / "unit_sweep"
            sweep.mkdir(parents=True)
            baseline = root / "pid_v2_accepted.json"
            config = root / "candidate.json"
            baseline.write_text(json.dumps({"pid": {"localizer": {"kp": 1.0}}}), encoding="utf-8")
            config.write_text(json.dumps({"pid": {"localizer": {"kp": 1.1}}}), encoding="utf-8")
            (sweep / "manifest.json").write_text(json.dumps({"base_profile": "pid_candidate"}), encoding="utf-8")
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [
                        {
                            "scenario": {
                                "name": "xppython_06r_clean_no_bias_reference",
                                "dataset_layer": "manual_clean_reference",
                                "reference_mode": "ils_reference",
                                "faults": {"enabled": []},
                            },
                            "candidate_results": [
                                {
                                    "profile": "pid_candidate",
                                    "config": str(config),
                                    "score": {"score": 3.0},
                                    "quality": {
                                        "accepted": True,
                                        "flags": [],
                                        "warnings": [],
                                        "threshold_violations": [],
                                        "threshold": {
                                            "vertical_speed_mps": -2.0,
                                            "real_geometric_error_m": 5.0,
                                        },
                                        "early_segment": {
                                            "max_abs_vertical_speed_mps": 8.0,
                                            "min_vertical_speed_mps": -8.0,
                                            "vertical_drop_mps": 8.0,
                                            "min_ias_kt": 140.0,
                                        },
                                        "final_segment": {"max_abs_vertical_speed_mps": 5.0},
                                    },
                                    "reference_agreement": {
                                        "schema_version": 1,
                                        "diagnosis": "profile_bias_or_reference_offset",
                                        "gates": {"geometric_real_offset_abs_le_8m": False},
                                        "agreement": {"geometric_minus_real_offset_median_m": -32.0},
                                        "threshold": {"raw_ils_glideslope_dots": -2.5},
                                    },
                                }
                            ],
                            "best_profile": "pid_candidate",
                            "best_score": 3.0,
                            "selection_policy": "accepted_then_score",
                            "best_quality_accepted": True,
                            "usable_for_supervised_training": True,
                            "label_quality": "accepted",
                            "best_quality_features": {
                                "accepted": True,
                                "quality_weight": 1.0,
                                "flags": [],
                                "warnings": [],
                                "threshold": {},
                            },
                        }
                    ]
                ),
                encoding="utf-8",
            )

            summary = build_dataset(sweeps, root / "dataset", baseline)
            rows_path = root / "dataset" / "best_pid_corrections_dataset.jsonl"

            self.assertEqual(summary["row_count"], 0)
            self.assertEqual(summary["diagnostic_or_rejected_rows_seen"], 1)
            self.assertEqual(rows_path.read_text(encoding="utf-8"), "")

    def test_step3_dataset_keeps_clean_no_bias_label_with_reference_agreement_ok(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sweeps = root / "sweeps"
            sweep = sweeps / "unit_sweep"
            sweep.mkdir(parents=True)
            baseline = root / "pid_v2_accepted.json"
            config = root / "candidate.json"
            baseline.write_text(json.dumps({"pid": {"localizer": {"kp": 1.0}}}), encoding="utf-8")
            config.write_text(json.dumps({"pid": {"localizer": {"kp": 1.1}}}), encoding="utf-8")
            (sweep / "manifest.json").write_text(json.dumps({"base_profile": "pid_candidate"}), encoding="utf-8")
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [
                        {
                            "scenario": {
                                "name": "xppython_06r_clean_no_bias_reference",
                                "dataset_layer": "manual_clean_reference",
                                "reference_mode": "ils_reference",
                                "faults": {"enabled": []},
                            },
                            "candidate_results": [
                                {
                                    "profile": "pid_candidate",
                                    "config": str(config),
                                    "score": {"score": 3.0},
                                    "quality": {
                                        "accepted": True,
                                        "flags": [],
                                        "warnings": [],
                                        "threshold_violations": [],
                                        "threshold": {
                                            "vertical_speed_mps": -2.0,
                                            "real_geometric_error_m": 5.0,
                                        },
                                        "early_segment": {
                                            "max_abs_vertical_speed_mps": 8.0,
                                            "min_vertical_speed_mps": -8.0,
                                            "vertical_drop_mps": 8.0,
                                            "min_ias_kt": 140.0,
                                        },
                                        "final_segment": {"max_abs_vertical_speed_mps": 5.0},
                                    },
                                    "reference_agreement": {
                                        "schema_version": 1,
                                        "diagnosis": "reference_agreement_ok",
                                        "gates": {"geometric_real_offset_abs_le_8m": True},
                                        "agreement": {"geometric_minus_real_offset_median_m": 0.0},
                                        "threshold": {"raw_ils_glideslope_dots": 0.1},
                                    },
                                }
                            ],
                            "best_profile": "pid_candidate",
                            "best_score": 3.0,
                            "selection_policy": "accepted_then_score",
                            "best_quality_accepted": True,
                            "usable_for_supervised_training": True,
                            "label_quality": "accepted",
                            "best_quality_features": {
                                "accepted": True,
                                "quality_weight": 1.0,
                                "flags": [],
                                "warnings": [],
                                "threshold": {},
                            },
                        }
                    ]
                ),
                encoding="utf-8",
            )

            summary = build_dataset(sweeps, root / "dataset", baseline)
            row = json.loads((root / "dataset" / "best_pid_corrections_dataset.jsonl").read_text(encoding="utf-8").splitlines()[0])

            self.assertEqual(summary["row_count"], 1)
            self.assertEqual(row["quality"]["features"]["reference_agreement"]["diagnosis"], "reference_agreement_ok")
            self.assertEqual(row["conditions"]["reference_mode"], "ils_reference")

    def test_step3_dataset_backfills_neural_pid_objective_from_telemetry(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sweeps = root / "sweeps"
            sweep = sweeps / "unit_sweep"
            telemetry_dir = root / "telemetry"
            sweep.mkdir(parents=True)
            telemetry_dir.mkdir()
            telemetry = telemetry_dir / "telemetry.jsonl"
            telemetry.write_text(
                json.dumps(
                    {
                        "seq": 1,
                        "phase": "APPROACH",
                        "errors": {"real_geometric_error_m": 2.0, "geometric_error_m": 2.0, "heading_deg": 0.2},
                        "state": {
                            "distance_to_threshold_m": 100.0,
                            "lateral_deviation_m": 3.0,
                            "ias_mps": 72.0,
                            "vertical_speed_mps": -2.8,
                            "weight_on_wheels": False,
                        },
                        "command": {
                            "pitch_cmd_deg": -0.8,
                            "roll_cmd_deg": 0.2,
                            "throttle_norm": 0.42,
                            "speedbrake_cmd_ratio": 0.0,
                        },
                    }
                )
                + "\n",
                encoding="utf-8",
            )
            baseline = root / "pid_v2_accepted.json"
            config = root / "candidate.json"
            baseline.write_text(json.dumps({"pid": {"localizer": {"kp": 1.0}}}), encoding="utf-8")
            config.write_text(json.dumps({"pid": {"localizer": {"kp": 1.1}}}), encoding="utf-8")
            (sweep / "manifest.json").write_text(json.dumps({"base_profile": "pid_candidate"}), encoding="utf-8")
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [
                        {
                            "scenario": {"name": "backfill_case", "faults": {"enabled": []}},
                            "candidate_results": [
                                {
                                    "profile": "pid_candidate",
                                    "config": str(config),
                                    "score": {"score": 3.0},
                                    "quality": {"accepted": True, "threshold": {}, "warnings": [], "flags": []},
                                    "telemetry_jsonl": str(telemetry),
                                    "neural_pid_objective": {
                                        "schema_version": 1,
                                        "total_loss": 999.0,
                                        "reward": -999.0,
                                        "components": {},
                                        "diagnostics": {},
                                        "threshold": {},
                                    },
                                }
                            ],
                            "best_profile": "pid_candidate",
                            "best_score": 3.0,
                            "selection_policy": "accepted_then_score",
                            "best_quality_accepted": True,
                            "usable_for_supervised_training": True,
                            "label_quality": "accepted",
                            "best_quality_features": {
                                "accepted": True,
                                "quality_weight": 1.0,
                                "flags": [],
                                "warnings": [],
                                "threshold": {},
                            },
                        }
                    ]
                ),
                encoding="utf-8",
            )

            summary = build_dataset(sweeps, root / "dataset", baseline)
            row = json.loads((root / "dataset" / "best_pid_corrections_dataset.jsonl").read_text(encoding="utf-8").splitlines()[0])
            objective = row["objective"]["neural_pid_objective"]

            self.assertEqual(summary["neural_pid_objective_metrics"]["rows_with_objective"], 1)
            self.assertEqual(summary["neural_pid_objective_metrics"]["threshold_upward_vs_rows_with_component"], 1)
            self.assertEqual(summary["neural_pid_objective_metrics"]["threshold_upward_vs_rows_missing_component"], 0)
            self.assertEqual(objective["source"], "telemetry_backfill")
            self.assertIsNone(objective["error"])
            self.assertGreater(objective["total_loss"], 0.0)
            self.assertNotEqual(objective["total_loss"], 999.0)
            self.assertIn("threshold_upward_vs", objective["components"])
            self.assertEqual(objective["threshold"]["lateral_deviation_m"], 3.0)

    def test_sweep_selection_policy_can_use_neural_objective(self) -> None:
        candidates = [
            {
                "profile": "legacy_score_best",
                "collect_ok": True,
                "score": {"score": 1.0},
                "quality": {"accepted": True},
                "neural_pid_objective": {"total_loss": 8.0},
            },
            {
                "profile": "ppo_objective_best",
                "collect_ok": True,
                "score": {"score": 5.0},
                "quality": {"accepted": True},
                "neural_pid_objective": {"total_loss": 2.0},
            },
        ]

        legacy_best, legacy_policy = _choose_best_candidate(candidates, "accepted_then_score")
        objective_best, objective_policy = _choose_best_candidate(candidates, "accepted_then_objective")

        self.assertEqual(legacy_best["profile"], "legacy_score_best")
        self.assertEqual(legacy_policy, "accepted_then_score")
        self.assertEqual(objective_best["profile"], "ppo_objective_best")
        self.assertEqual(objective_policy, "accepted_then_objective")

    def test_sweep_shadow_hook_writes_advisory_without_control_application(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            rows = [_row(0), _row(1), _row(2), _row(3, holdout=True), _row(4, holdout=True)]
            dataset.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            out_dir = root / "model"
            train_model(dataset_path=dataset, out_dir=out_dir, alpha=10.0)

            args = Namespace(
                shadow_model=str(out_dir / "model.json"),
                shadow_out_dir=str(root / "sweep" / "shadow_advisory"),
                shadow_run_id="unit_pre_sweep",
            )
            summary = _maybe_build_shadow_advisory(args, [rows[0]["conditions"]], root / "sweep")

            self.assertIsNotNone(summary)
            assert summary is not None
            self.assertFalse(summary["applied_to_controller"])
            advisory_path = root / "sweep" / "shadow_advisory" / "unit_pre_sweep" / "advisory.jsonl"
            advisory = json.loads(advisory_path.read_text(encoding="utf-8").splitlines()[0])
            self.assertFalse(advisory["applied_to_controller"])
            self.assertEqual(advisory["advisory_mode"], "shadow_only")

    def test_shadow_comparison_summary_keeps_safety_and_error_rollups(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / "runs" / "sweeps" / "unit" / "shadow_advisory" / "unit_pre_sweep"
            comparison_dir = run_dir / "comparison"
            comparison_dir.mkdir(parents=True)
            advisory = {
                "scenario_name": "scenario_0001",
                "fault_category": "sensor_bias",
                "applied_to_controller": False,
                "advisory_mode": "shadow_only",
                "predicted_pid_corrections": {"pid.localizer.kp": 0.2},
                "shield": {"fallback_to_baseline_required": False, "activation_count": 0},
                "feature_ood": {
                    "fallback_to_baseline_required": True,
                    "score": 3.2,
                    "max_normalized_l2": 2.5,
                    "ood_blocked": True,
                },
                "fallback_reasons": ["feature_ood"],
                "fallback_to_baseline_required": True,
            }
            (run_dir / "advisory.jsonl").write_text(json.dumps(advisory) + "\n", encoding="utf-8")
            row = {
                "scenario_name": "scenario_0001",
                "matched_sweep": True,
                "fault_category": "sensor_bias",
                "sweep_best_quality_accepted": True,
                "nearest_candidate_to_prediction": "pid_v3",
                "nearest_candidate_matches_actual_best": True,
                "prediction_vs_best_rmse": 0.5,
                "absolute_error": {"pid.localizer.kp": 0.25},
                "actual_best_pid_corrections": {"pid.localizer.kp": -0.05},
            }
            (comparison_dir / "shadow_vs_sweep.jsonl").write_text(json.dumps(row) + "\n", encoding="utf-8")
            (comparison_dir / "summary.json").write_text(
                json.dumps(
                    {
                        "advisory_jsonl": str(run_dir / "advisory.jsonl"),
                        "comparison_jsonl": str(comparison_dir / "shadow_vs_sweep.jsonl"),
                        "advisory_count": 1,
                        "matched_sweep_count": 1,
                        "vector_compared_count": 1,
                        "prediction_vs_best_rmse_mean": 0.5,
                        "fault_categories": {"sensor_bias": 1},
                    }
                ),
                encoding="utf-8",
            )

            out_json = root / "summary.json"
            out_md = root / "summary.md"
            summary = summarize_shadow_comparisons(root / "runs", out_json, out_md)

            self.assertEqual(summary["comparison_run_count"], 1)
            self.assertEqual(summary["advisory_records"], 1)
            self.assertTrue(summary["all_advisories_shadow_only"])
            self.assertEqual(summary["applied_to_controller_true_count"], 0)
            self.assertEqual(summary["shield_fallback_count"], 0)
            self.assertEqual(summary["feature_ood_fallback_count"], 1)
            self.assertEqual(summary["safety_fallback_count"], 1)
            self.assertEqual(summary["fallback_record_count"], 1)
            fallback_record = summary["fallback_records"][0]
            self.assertEqual(fallback_record["scenario_name"], "scenario_0001")
            self.assertEqual(fallback_record["fault_category"], "sensor_bias")
            self.assertEqual(fallback_record["fallback_reasons"], ["feature_ood"])
            self.assertTrue(fallback_record["feature_ood_fallback_to_baseline_required"])
            self.assertTrue(fallback_record["safety_fallback_to_baseline_required"])
            self.assertEqual(fallback_record["feature_ood_score"], 3.2)
            self.assertFalse(summary["all_advisories_passed_safety_without_fallback"])
            self.assertEqual(summary["matched_sweep_count"], 1)
            self.assertEqual(summary["accepted_best_count"], 1)
            self.assertEqual(summary["nearest_profile_match_rate"], 1.0)
            self.assertEqual(summary["prediction_vs_best_rmse_mean"], 0.5)
            self.assertEqual(summary["by_fault_category"]["sensor_bias"]["row_count"], 1)
            self.assertEqual(summary["target_absolute_error"]["pid.localizer.kp"]["mean_absolute_error"], 0.25)
            self.assertTrue(out_json.exists())
            self.assertIn("Neural-PID Shadow Comparison Summary", out_md.read_text(encoding="utf-8"))
            self.assertIn("Fallback Records", out_md.read_text(encoding="utf-8"))

    def test_readiness_gate_blocks_small_or_weak_shadow_dataset(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 36,
                        "focus_fault_counts": {
                            "sensor_bias": 5,
                            "sensor_noise": 1,
                            "stabilizer_bias": 5,
                            "engine_asymmetry": 5,
                            "wind_gust": 3,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 0,
                        "by_fault_category": {},
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 7,
                            "normalized_mae_improvement_vs_zero": -0.01,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": -0.3,
                            "normalized_rmse_improvement_vs_fault_category_lookup": -0.2,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(12)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 36,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 36,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 36,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 4,
                            "threshold_upward_vs_positive_ratio": 4 / 36,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
                min_labels=120,
                min_focus_labels=8,
                min_accepted_shadow_comparisons=10,
                min_shadow_fault_categories=3,
                min_test_rows=20,
            )

            self.assertFalse(gate["ready_for_live_ab"])
            self.assertFalse(gate["ready_for_neural_control"])
            blocker_names = {blocker["name"] for blocker in gate["blockers"]}
            self.assertIn("dataset_min_labels", blocker_names)
            self.assertIn("accepted_shadow_comparisons", blocker_names)
            self.assertIn("model_beats_lookup_mae", blocker_names)
            self.assertTrue((root / "gate.json").exists())
            self.assertIn("Ready for live A/B: `False`", (root / "gate.md").read_text(encoding="utf-8"))

    def test_readiness_gate_allows_live_ab_only_when_all_gates_pass(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 130,
                        "focus_fault_counts": {
                            "sensor_bias": 12,
                            "sensor_noise": 11,
                            "stabilizer_bias": 10,
                            "engine_asymmetry": 13,
                            "wind_gust": 12,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 14,
                        "shield_fallback_count": 0,
                        "feature_ood_fallback_count": 0,
                        "safety_fallback_count": 0,
                        "all_advisories_passed_safety_without_fallback": True,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 25,
                            "normalized_mae_improvement_vs_zero": 0.1,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": 0.05,
                            "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 130,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 130,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 12,
                            "threshold_upward_vs_positive_ratio": 12 / 130,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
            )

            self.assertTrue(gate["ready_for_live_ab"])
            self.assertFalse(gate["ready_for_neural_control"])
            self.assertEqual(gate["blockers"], [])
            self.assertEqual(gate["warnings"], [])

            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 14,
                        "shield_fallback_count": 0,
                        "feature_ood_fallback_count": 1,
                        "safety_fallback_count": 1,
                        "all_advisories_passed_shield_without_fallback": True,
                        "all_advisories_passed_safety_without_fallback": False,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            blocked_gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "blocked_gate.json",
                out_md=root / "blocked_gate.md",
            )

            self.assertFalse(blocked_gate["ready_for_live_ab"])
            self.assertIn("shadow_shield_safety", {blocker["name"] for blocker in blocked_gate["blockers"]})

    def test_readiness_gate_blocks_live_ab_when_vertical_identifiability_is_not_approved(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(json.dumps({"current_label_count": 130, "focus_fault_counts": {
                "sensor_bias": 12, "sensor_noise": 12, "stabilizer_bias": 12, "engine_asymmetry": 12, "wind_gust": 12,
            }}), encoding="utf-8")
            shadow = root / "shadow.json"
            shadow.write_text(json.dumps({
                "all_advisories_shadow_only": True, "applied_to_controller_true_count": 0, "accepted_best_count": 14,
                "shield_fallback_count": 0, "feature_ood_fallback_count": 0, "safety_fallback_count": 0,
                "all_advisories_passed_safety_without_fallback": True,
                "by_fault_category": {"sensor_bias": {"accepted_best_count": 4}, "stabilizer_bias": {"accepted_best_count": 5}, "engine_asymmetry": {"accepted_best_count": 5}},
            }), encoding="utf-8")
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"test": {
                "row_count": 25, "normalized_mae_improvement_vs_zero": 0.1, "normalized_rmse_improvement_vs_zero": 0.2,
                "normalized_mae_improvement_vs_fault_category_lookup": 0.05, "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
            }}), encoding="utf-8")
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(json.dumps({"row_count": 130, "neural_pid_objective_metrics": {
                "rows_with_objective": 130, "rows_missing_objective": 0,
                "threshold_upward_vs_rows_with_component": 130, "threshold_upward_vs_rows_missing_component": 0,
                "threshold_upward_vs_positive_count": 0, "threshold_upward_vs_positive_ratio": 0.0,
                "threshold_glideslope_saturation_rows_with_component": 130, "threshold_glideslope_saturation_rows_missing_component": 0,
                "threshold_glideslope_saturation_positive_count": 0, "threshold_glideslope_saturation_positive_ratio": 0.0,
            }}), encoding="utf-8")
            vertical = root / "vertical.json"
            vertical.write_text(json.dumps({"ready_for_adaptive_vertical_gain": False, "approved_for_live_ab": False}), encoding="utf-8")

            gate = build_readiness_gate(
                status_json=status, shadow_comparison_json=shadow, model_evaluation_json=evaluation,
                target_keys_json=target_keys, dataset_summary_json=dataset_summary,
                vertical_identifiability_json=vertical, out_json=root / "gate.json", out_md=root / "gate.md",
            )

            self.assertFalse(gate["ready_for_live_ab"])
            self.assertIn("vertical_identifiability", {blocker["name"] for blocker in gate["blockers"]})

    def test_readiness_gate_blocks_clean_reference_labels_without_agreement_ok(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 130,
                        "focus_fault_counts": {
                            "sensor_bias": 12,
                            "sensor_noise": 11,
                            "stabilizer_bias": 10,
                            "engine_asymmetry": 13,
                            "wind_gust": 12,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 14,
                        "shield_fallback_count": 0,
                        "feature_ood_fallback_count": 0,
                        "safety_fallback_count": 0,
                        "all_advisories_passed_safety_without_fallback": True,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 25,
                            "normalized_mae_improvement_vs_zero": 0.1,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": 0.05,
                            "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 130,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 130,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 12,
                            "threshold_upward_vs_positive_ratio": 12 / 130,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                        "reference_agreement_metrics": {
                            "clean_reference_rows": 2,
                            "clean_reference_ok_rows": 1,
                            "clean_reference_missing_rows": 0,
                            "clean_reference_not_ok_rows": 1,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
            )

            self.assertFalse(gate["ready_for_live_ab"])
            self.assertIn("clean_reference_agreement_coverage", {blocker["name"] for blocker in gate["blockers"]})
            self.assertIn("Clean reference agreement", (root / "gate.md").read_text(encoding="utf-8"))

    def test_freeze_validation_requires_enough_unseen_rows_and_beats_lookup(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            predictions = root / "predictions.jsonl"
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "fault_category_lookup_baseline": {
                            "categories": {
                                "wind_gust": {"train_row_count": 3},
                                "engine_asymmetry": {"train_row_count": 3},
                                "sensor_bias_noise": {"train_row_count": 3},
                                "stabilizer_bias": {"train_row_count": 3},
                                "gear_misconfig": {"train_row_count": 3},
                            }
                        },
                        "all": {
                            "model": {
                                "per_target": {
                                    "gain_a": {"target_std": 1.0},
                                    "gain_b": {"target_std": 2.0},
                                }
                            }
                        },
                    }
                ),
                encoding="utf-8",
            )

            fault_categories = [
                "wind_gust",
                "engine_asymmetry",
                "sensor_bias_noise",
                "stabilizer_bias",
                "gear_misconfig",
            ]
            rows = []
            for index in range(20):
                rows.append(
                    {
                        "row_id": f"row_{index}",
                        "split": "test",
                        "scenario_name": f"xppython_06r_quality_v1_holdout_unseen_{index:04d}",
                        "fault_category": fault_categories[index % len(fault_categories)],
                        "quality_weight": 1.0,
                        "actual_best_profile": f"best_{index}",
                        "nearest_train_profile": f"other_{index}",
                        "target": {"gain_a": 1.0, "gain_b": 2.0},
                        "absolute_error": {"gain_a": 0.1, "gain_b": 0.2},
                        "absolute_error_fault_category_lookup": {"gain_a": 0.5, "gain_b": 1.0},
                    }
                )
            predictions.write_text(
                "".join(json.dumps(row) + "\n" for row in rows),
                encoding="utf-8",
            )

            good = build_freeze_validation(
                predictions_path=predictions,
                evaluation_path=evaluation,
                out_json=root / "freeze.json",
                out_md=root / "freeze.md",
                min_unseen_rows=20,
                min_unseen_fault_categories=5,
            )

            self.assertTrue(good["freeze_allowed"])
            self.assertTrue(good["adaptation_not_lookup_evidence"])
            self.assertGreater(good["observed"]["improvements"]["normalized_mae_vs_lookup"], 0.0)
            self.assertIn("Freeze allowed: `True`", (root / "freeze.md").read_text(encoding="utf-8"))

            predictions.write_text(
                "".join(json.dumps(row) + "\n" for row in rows[:4]),
                encoding="utf-8",
            )
            blocked = build_freeze_validation(
                predictions_path=predictions,
                evaluation_path=evaluation,
                out_json=root / "blocked_freeze.json",
                out_md=root / "blocked_freeze.md",
                min_unseen_rows=20,
                min_unseen_fault_categories=5,
            )

            self.assertFalse(blocked["freeze_allowed"])
            self.assertIn("unseen_row_count", {blocker["name"] for blocker in blocked["blockers"]})

    def test_strategy_status_blocks_ppo_while_dataset_and_model_are_not_ready(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 55,
                        "next_batch_count": 24,
                        "next_live_command": "python .\\scripts\\run_neural_pid_v1_collection_batch.py --start 0",
                    }
                ),
                encoding="utf-8",
            )
            readiness = root / "readiness.json"
            readiness.write_text(
                json.dumps(
                    {
                        "ready_for_live_ab": False,
                        "ready_for_neural_control": False,
                        "thresholds": {"min_labels": 120},
                        "observed": {
                            "target_count": 12,
                            "shield_fallback_count": 0,
                            "shield_activation_count": 0,
                            "accepted_shadow_count": 19,
                            "accepted_shadow_fault_categories": ["none", "wind_gust", "sensor_bias"],
                            "model_improvements": {
                                "normalized_mae_vs_zero": -0.1,
                                "normalized_rmse_vs_zero": 0.2,
                                "normalized_mae_vs_lookup": -0.2,
                                "normalized_rmse_vs_lookup": -0.1,
                            },
                        },
                        "checks": [
                            {"name": "shadow_advisory_safety", "passed": True},
                            {"name": "shadow_shield_safety", "passed": True},
                            {"name": "accepted_shadow_comparisons", "passed": True},
                            {"name": "accepted_shadow_fault_coverage", "passed": True},
                            {"name": "model_test_rows", "passed": False},
                            {"name": "model_beats_zero_mae", "passed": False},
                            {"name": "model_beats_zero_rmse", "passed": True},
                            {"name": "model_beats_lookup_mae", "passed": False},
                            {"name": "model_beats_lookup_rmse", "passed": False},
                        ],
                        "blockers": [{"name": "dataset_min_labels"}, {"name": "model_beats_lookup_mae"}],
                    }
                ),
                encoding="utf-8",
            )
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 55,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 55,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 55,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 7,
                            "threshold_upward_vs_positive_ratio": 7 / 55,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"target_count": 12, "test": {"row_count": 11}}), encoding="utf-8")
            shield = root / "shield.json"
            shield.write_text(json.dumps({"name": "unit_shield"}), encoding="utf-8")
            baseline_manifest = root / "baseline_manifest.json"
            baseline_manifest.write_text("{}", encoding="utf-8")
            baseline_profile = root / "baseline_profile.json"
            baseline_profile.write_text("{}", encoding="utf-8")
            scenario_pool = root / "scenarios.json"
            scenario_pool.write_text("[]", encoding="utf-8")
            architecture_doc = root / "architecture.md"
            architecture_doc.write_text("# Architecture", encoding="utf-8")

            strategy = build_strategy_status(
                status_json=status,
                readiness_json=readiness,
                dataset_summary_json=dataset_summary,
                model_evaluation_json=evaluation,
                shield_config=shield,
                baseline_manifest=baseline_manifest,
                baseline_profile=baseline_profile,
                scenario_pool=scenario_pool,
                architecture_doc=architecture_doc,
                observer_model=root / "missing_observer_model.json",
                observer_metrics=root / "missing_observer_metrics.json",
                out_json=root / "strategy.json",
                out_md=root / "strategy.md",
            )

            stages = {stage["key"]: stage for stage in strategy["stages"]}
            self.assertEqual(strategy["active_stage"], "optimizer_dataset")
            self.assertFalse(strategy["ppo_finetuning_allowed"])
            self.assertFalse(strategy["direct_neural_control_allowed"])
            self.assertEqual(stages["optimizer_dataset"]["status"], "in_progress")
            self.assertEqual(stages["supervised_pidnn"]["status"], "blocked")
            self.assertIn("model test split is too small for live A/B readiness", stages["supervised_pidnn"]["blockers"])
            self.assertTrue(
                any(
                    blocker.startswith("supervised PIDNN has not beaten zero/lookup baselines")
                    for blocker in stages["supervised_pidnn"]["blockers"]
                )
            )
            self.assertEqual(stages["live_ab"]["status"], "blocked")
            self.assertEqual(stages["observer_scaffold"]["status"], "complete")
            self.assertEqual(stages["ppo_finetuning"]["status"], "blocked")
            self.assertIn("PPO fine-tuning allowed: `False`", (root / "strategy.md").read_text(encoding="utf-8"))

    def test_ppo_readiness_keeps_training_blocked_but_exposes_offline_loss_terms(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            contract = root / "ppo_contract.json"
            contract.write_text(
                json.dumps(
                    {
                        "training_enabled": False,
                        "actor": {
                            "output_kind": "pid_correction_deltas",
                            "target_keys_config": "config/neural_pid_target_v1.json",
                            "may_output_direct_controls": False,
                            "forbidden_outputs": ["pitch_cmd_deg", "roll_cmd_deg", "throttle_norm"],
                        },
                        "loss_terms": {
                            "L_ppo": {
                                "enabled": False,
                                "blocked_reason": "unit gate",
                            },
                            "L_smooth": {
                                "enabled": True,
                                "source": "scripts/neural_pid_objective.py",
                                "objective_components": ["smooth", "saturation"],
                            },
                            "L_phys": {
                                "enabled": True,
                                "source": "scripts/neural_pid_observer.py",
                                "objective_components": ["physics_residual"],
                            },
                            "L_shield": {
                                "enabled": True,
                                "source": "scripts/neural_pid_shield.py",
                                "objective_components": ["shield"],
                            },
                        },
                        "hard_gates": {"min_labels": 120},
                    }
                ),
                encoding="utf-8",
            )
            strategy = root / "strategy.json"
            strategy.write_text(
                json.dumps(
                    {
                        "active_stage": "optimizer_dataset",
                        "ppo_finetuning_allowed": False,
                        "summary": {"label_count": 63, "ready_for_live_ab": False},
                        "stages": [
                            {"key": "supervised_pidnn", "status": "blocked"},
                            {"key": "shield", "status": "complete"},
                            {"key": "shadow_mode", "status": "complete"},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            readiness = root / "readiness.json"
            readiness.write_text(json.dumps({"ready_for_live_ab": False}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 63,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 63,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 63,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 8,
                            "threshold_upward_vs_positive_ratio": 8 / 63,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"test": {"row_count": 13}}), encoding="utf-8")

            report = build_ppo_readiness(
                contract_path=contract,
                strategy_status_path=strategy,
                readiness_path=readiness,
                dataset_summary_path=dataset_summary,
                model_evaluation_path=evaluation,
                observer_model_path=root / "missing_observer_model.json",
                observer_metrics_path=root / "missing_observer_metrics.json",
                out_json=root / "ppo_readiness.json",
                out_md=root / "ppo_readiness.md",
            )

            self.assertFalse(report["training_allowed"])
            self.assertFalse(report["direct_neural_control_allowed"])
            self.assertFalse(report["actor_output_contract"]["may_output_direct_controls"])
            self.assertIn("contract_training_enabled", report["blockers"])
            self.assertIn("dataset_min_labels", report["blockers"])
            self.assertIn("live_ab_ready", report["blockers"])
            self.assertIn("observer_model_ready", report["blockers"])
            self.assertIn("observer_pinn_ready", report["blockers"])
            self.assertFalse(report["loss_terms"]["L_ppo"]["enabled_for_ppo_training"])
            self.assertTrue(report["loss_terms"]["L_smooth"]["enabled_for_offline_diagnostics"])
            self.assertTrue(report["loss_terms"]["L_phys"]["enabled_for_offline_diagnostics"])
            self.assertTrue(report["loss_terms"]["L_shield"]["enabled_for_offline_diagnostics"])
            self.assertTrue((root / "ppo_readiness.json").exists())
            self.assertIn("Training allowed: `False`", (root / "ppo_readiness.md").read_text(encoding="utf-8"))

    def test_build_ppo_episodes_exports_critic_loss_and_observer_contract(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            records = [
                {
                    "seq": index,
                    "state": {
                        "distance_to_threshold_m": 6000.0 - index * 1000.0,
                        "lateral_deviation_m": 4.0 + index,
                        "ias_mps": 72.0,
                        "vertical_speed_mps": -3.0,
                        "roll_deg": 0.4 * index,
                        "weight_on_wheels": False,
                    },
                    "errors": {
                        "real_geometric_error_m": 2.0,
                        "geometric_error_m": 2.5,
                        "heading_deg": 1.0,
                    },
                    "command": {
                        "pitch_cmd_deg": -1.0,
                        "roll_cmd_deg": 2.0,
                        "throttle_norm": 0.2,
                        "speedbrake_cmd_ratio": 0.0,
                    },
                }
                for index in range(6)
            ]
            objective = evaluate_neural_pid_objective(records)
            observer = estimate_observer_features(records)
            dataset = root / "dataset.jsonl"
            dataset.write_text(
                json.dumps(
                    {
                        "label_id": "unit_episode",
                        "source": {
                            "sweep_dir": "runs/sweeps/unit",
                            "profile_results_json": "runs/sweeps/unit/profile_results.json",
                            "manifest_json": "runs/sweeps/unit/manifest.json",
                            "best_telemetry_jsonl": "runs/sweeps/unit/runs/profile/scenario/telemetry.jsonl",
                        },
                        "conditions": {
                            "scenario_name": "unit_scenario",
                            "fault_category": "wind_gust",
                            "faults_enabled": ["wind_gust"],
                        },
                        "phase": {"scope": "full_approach_to_threshold"},
                        "target": {
                            "best_profile": "pid_unit",
                            "best_pid_corrections_from_v2_baseline": {
                                "pid.localizer.kp": 0.1,
                                "geometric_profile_altitude_bias_m": 4.0,
                            },
                        },
                        "objective": {"neural_pid_objective": objective},
                        "observer": {"neural_pid_observer": observer},
                        "quality": {
                            "usable_for_supervised_training": True,
                            "quality_weight": 1.0,
                            "label_quality": "accepted",
                            "features": {"warnings": []},
                        },
                    }
                )
                + "\n",
                encoding="utf-8",
            )

            summary = build_ppo_episodes(
                dataset_path=dataset,
                out_jsonl=root / "ppo_episodes.jsonl",
                out_summary_json=root / "ppo_episodes_summary.json",
                out_summary_md=root / "ppo_episodes_summary.md",
            )

            episode = json.loads((root / "ppo_episodes.jsonl").read_text(encoding="utf-8").splitlines()[0])
            self.assertEqual(summary["episode_count"], 1)
            self.assertFalse(summary["ppo_training_allowed"])
            self.assertFalse(summary["direct_neural_control_allowed"])
            self.assertEqual(episode["actor_label"]["output_kind"], "pid_correction_deltas")
            self.assertFalse(episode["actor_label"]["may_output_direct_controls"])
            self.assertFalse(episode["training_contract"]["ppo_training_allowed"])
            self.assertFalse(episode["training_contract"]["direct_neural_control_allowed"])
            self.assertIn("lateral_deviation", episode["critic_components"])
            self.assertIn("glideslope_error", episode["critic_components"])
            self.assertIn("threshold_upward_vs", episode["critic_components"])
            self.assertIn("threshold_glideslope_saturation", episode["critic_components"])
            self.assertIn("course_instability", episode["critic_components"])
            self.assertIn("threshold_upward_vs", episode["critic_components"]["course_instability"]["component_names"])
            self.assertIn(
                "threshold_glideslope_saturation",
                episode["critic_components"]["course_instability"]["component_names"],
            )
            self.assertIn("L_ppo", episode["loss_terms"])
            self.assertFalse(episode["loss_terms"]["L_ppo"]["enabled_for_training"])
            self.assertIn("L_smooth", episode["loss_terms"])
            self.assertIn("L_phys", episode["loss_terms"])
            self.assertIn("L_shield", episode["loss_terms"])
            self.assertTrue(episode["observer"]["available"])
            self.assertIn("hidden_state_estimates", episode["observer"])
            self.assertTrue((root / "ppo_episodes_summary.md").exists())

    def test_build_ppo_rollout_buffer_exports_tick_observations_and_rewards(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            telemetry = root / "runs" / "unit" / "telemetry.jsonl"
            telemetry.parent.mkdir(parents=True)
            telemetry_records = [
                {
                    "seq": 10 + index,
                    "phase": "APPROACH",
                    "guidance": {
                        "vertical_mode": "track_geometric_glideslope",
                        "lateral_guidance_source": "localizer",
                        "reference_altitude_m": 1000.0 - 10.0 * index,
                    },
                    "errors": {
                        "real_geometric_error_m": 3.0 - index,
                        "geometric_error_m": 5.0 - index,
                        "heading_deg": 0.5 + index,
                        "glideslope_dots": 0.1,
                        "localizer_dots": -0.2,
                    },
                    "state": {
                        "distance_to_threshold_m": 1000.0 if index == 2 else 3000.0 - 100.0 * index,
                        "lateral_deviation_m": 20.0 - index,
                        "ias_mps": 70.0 + index,
                        "ground_speed_mps": 75.0 + index,
                        "vertical_speed_mps": 1.2 if index == 2 else -3.0 - 0.1 * index,
                        "radio_altitude_m": 200.0,
                        "baro_altitude_m": 410.0,
                        "pitch_deg": 2.0,
                        "roll_deg": 0.5,
                        "heading_deg": 75.0,
                        "weight_on_wheels": False,
                    },
                    "command": {
                        "pitch_cmd_deg": -0.5 + 0.1 * index,
                        "roll_cmd_deg": 1.0 + 0.2 * index,
                        "throttle_norm": 0.3,
                        "speedbrake_cmd_ratio": 0.0,
                        "airbrake_cmd_mm": 0.0,
                    },
                }
                for index in range(3)
            ]
            telemetry.write_text("\n".join(json.dumps(record) for record in telemetry_records) + "\n", encoding="utf-8")
            dataset = root / "dataset.jsonl"
            dataset.write_text(
                json.dumps(
                    {
                        "label_id": "unit_rollout",
                        "source": {"best_telemetry_jsonl": str(telemetry)},
                        "conditions": {
                            "scenario_name": "unit_rollout_scenario",
                            "fault_category": "sensor_bias_noise",
                            "faults_enabled": ["sensor_bias", "sensor_noise"],
                            "weather": {"wind_speed_kt": 5.0},
                        },
                        "target": {
                            "best_pid_corrections_from_v2_baseline": {
                                "pid.localizer.kp": 0.2,
                                "plugin.max_speedbrake_ratio": 0.1,
                            }
                        },
                    }
                )
                + "\n",
                encoding="utf-8",
            )

            summary = build_ppo_rollout_buffer(
                dataset_path=dataset,
                out_jsonl=root / "ppo_rollout_buffer.jsonl",
                out_summary_json=root / "ppo_rollout_buffer_summary.json",
                out_summary_md=root / "ppo_rollout_buffer_summary.md",
            )

            rows = [
                json.loads(line)
                for line in (root / "ppo_rollout_buffer.jsonl").read_text(encoding="utf-8").splitlines()
            ]
            self.assertEqual(summary["episode_count"], 1)
            self.assertEqual(summary["step_count"], 3)
            self.assertFalse(summary["ppo_training_allowed"])
            self.assertFalse(summary["direct_neural_control_allowed"])
            self.assertEqual(rows[0]["episode_id"], "unit_rollout")
            self.assertEqual(rows[0]["observation"]["lateral_deviation_m"], 20.0)
            self.assertIn("acceleration_proxy", rows[1]["observation"])
            self.assertEqual(rows[1]["observation"]["acceleration_proxy"]["ias_delta_mps_per_seq"], 1.0)
            self.assertEqual(rows[0]["controller_command"]["roll_cmd_deg"], 1.0)
            self.assertEqual(rows[0]["pid_correction_label"]["pid.localizer.kp"], 0.2)
            self.assertIn("lateral_deviation", rows[0]["reward_components"])
            self.assertIn("course_instability", rows[0]["reward_components"])
            self.assertIn("threshold_upward_vs", rows[-1]["reward_components"])
            self.assertGreater(rows[-1]["reward_components"]["threshold_upward_vs"], 0.0)
            self.assertIn("L_ppo", rows[0]["loss_terms"])
            self.assertFalse(rows[0]["loss_terms"]["L_ppo"]["enabled_for_training"])
            self.assertFalse(rows[0]["training_contract"]["direct_neural_control_allowed"])
            self.assertTrue(rows[-1]["done"])
            self.assertTrue((root / "ppo_rollout_buffer_summary.md").exists())

    def test_build_observer_targets_exports_hidden_fault_and_weather_labels(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            row = _row(0)
            row["label_id"] = "observer_target_unit"
            row["conditions"]["weather"] = {
                "wind_dir_deg": 165.079,
                "wind_speed_kt": 12.0,
                "gust_kt": 3.0,
                "turbulence": 0.2,
            }
            row["conditions"]["faults_enabled"] = ["control_degradation", "sensor_bias", "sensor_noise"]
            row["conditions"]["fault_category"] = "control_degradation+sensor_bias+sensor_noise"
            row["conditions"]["faults"] = {
                "enabled": ["control_degradation", "sensor_bias", "sensor_noise"],
                "control_effectiveness": 0.75,
                "pitch_effectiveness": 0.8,
                "roll_effectiveness": 0.7,
                "sensor_biases": {
                    "hdef_dots": 0.12,
                    "vdef_dots": -0.2,
                    "ias_mps": 1.5,
                    "altitude_m": -8.0,
                },
                "sensor_noise_std": 0.05,
            }
            dataset = root / "dataset.jsonl"
            dataset.write_text(json.dumps(row) + "\n", encoding="utf-8")

            summary = build_observer_targets(
                dataset_path=dataset,
                out_jsonl=root / "observer_targets.jsonl",
                out_summary_json=root / "observer_targets_summary.json",
                out_summary_md=root / "observer_targets_summary.md",
            )

            exported = json.loads((root / "observer_targets.jsonl").read_text(encoding="utf-8").splitlines()[0])
            targets = exported["hidden_state_targets"]
            inputs = exported["observer_input_features"]
            self.assertEqual(summary["row_count"], 1)
            self.assertEqual(summary["rows_skipped"], 0)
            self.assertFalse(summary["live_control_consumes_observer"])
            self.assertFalse(summary["ppo_training_allowed"])
            self.assertIn("observer.hidden_state.final_cross_track_rms_m", inputs)
            self.assertIn("observer.physics_residuals.glideslope_bias_removed_residual_max_m", inputs)
            self.assertAlmostEqual(targets["wind_speed_kt"], 12.0)
            self.assertAlmostEqual(targets["runway_crosswind_kt"], 12.0, places=6)
            self.assertAlmostEqual(targets["control_degradation_fraction"], 0.25)
            self.assertAlmostEqual(targets["pitch_degradation_fraction"], 0.2)
            self.assertAlmostEqual(targets["roll_degradation_fraction"], 0.3)
            self.assertAlmostEqual(targets["sensor_bias_vdef_dots"], -0.2)
            self.assertAlmostEqual(targets["sensor_noise_std"], 0.05)
            self.assertFalse(exported["training_contract"]["live_control_consumes_observer"])
            self.assertTrue((root / "observer_targets_summary.md").exists())

    def test_train_observer_model_writes_shadow_only_hidden_state_artifacts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "observer_targets.jsonl"
            rows = [_observer_target_row(index, holdout=index >= 4) for index in range(6)]
            dataset.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            out_dir = root / "observer_model"

            metrics = train_observer_model(dataset_path=dataset, out_dir=out_dir, alpha=10.0)
            model = json.loads((out_dir / "model.json").read_text(encoding="utf-8"))
            prediction = predict_observer_hidden_state(model, rows[0])
            residual_prediction = predict_observer_physics_residuals(model, rows[0])
            prediction_rows = (out_dir / "evaluation_predictions.jsonl").read_text(encoding="utf-8").splitlines()
            first_prediction_row = json.loads(prediction_rows[0])

            self.assertEqual(metrics["algorithm"], "supervised_observer_ridge_pd_pinn_scaffold")
            self.assertEqual(metrics["row_count"], 6)
            self.assertEqual(metrics["split_counts"]["test"], 2)
            self.assertFalse(metrics["training_contract"]["live_control_consumes_observer"])
            self.assertFalse(metrics["training_contract"]["ppo_training_allowed"])
            self.assertFalse(metrics["training_contract"]["direct_neural_control_allowed"])
            self.assertFalse(model["live_control_consumes_observer"])
            self.assertFalse(model["ppo_training_allowed"])
            self.assertFalse(model["pd_pinn_status"]["trained_pinn"])
            self.assertTrue(model["pd_pinn_status"]["uses_physics_residual_auxiliary_loss"])
            self.assertEqual(model["pd_pinn_status"]["physics_residual_target_count"], 2)
            self.assertIn("energy_residual_rms", model["physics_residual_target_keys"])
            self.assertIn("runway_crosswind_kt", model["target_keys"])
            self.assertNotIn("gross_weight_kg", model["target_keys"])
            self.assertIn("runway_crosswind_kt", prediction)
            self.assertIn("energy_residual_rms", residual_prediction)
            self.assertEqual(len(prediction_rows), 6)
            self.assertTrue(metrics["physics_residual_auxiliary"]["enabled"])
            self.assertIn("physics_residual_prediction", first_prediction_row)
            self.assertIn("energy_residual_rms", first_prediction_row["physics_residual_prediction"])
            self.assertTrue((out_dir / "metrics.json").exists())
            self.assertTrue((out_dir / "quality_report.md").exists())

    def test_actor_head_readiness_partitions_targets_and_reports_head_metrics(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target_keys = root / "target_keys.json"
            target_keys.write_text(
                json.dumps(
                    {
                        "target_keys": [
                            "vertical_a",
                            "vertical_b",
                            "lateral_a",
                            "lateral_b",
                            "energy_a",
                        ]
                    }
                ),
                encoding="utf-8",
            )
            heads = root / "heads.json"
            heads.write_text(
                json.dumps(
                    {
                        "actor_output_kind": "pid_correction_deltas",
                        "may_output_direct_controls": False,
                        "forbidden_outputs": ["pitch_cmd_deg", "roll_cmd_deg"],
                        "heads": [
                            {"name": "vertical_profile", "keys": ["vertical_a", "vertical_b"]},
                            {"name": "lateral_localizer", "keys": ["lateral_a", "lateral_b"]},
                            {"name": "energy_drag", "keys": ["energy_a"]},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"test": {"row_count": 21}}), encoding="utf-8")
            predictions = root / "predictions.jsonl"
            prediction_rows = [
                {
                    "split": "test",
                    "quality_weight": 2.0,
                    "target": {
                        "vertical_a": 1.0,
                        "vertical_b": 2.0,
                        "lateral_a": 3.0,
                        "lateral_b": 4.0,
                        "energy_a": 5.0,
                    },
                    "prediction": {
                        "vertical_a": 1.5,
                        "vertical_b": 1.0,
                        "lateral_a": 2.5,
                        "lateral_b": 5.0,
                        "energy_a": 7.0,
                    },
                    "fault_category_lookup_prediction": {
                        "vertical_a": 0.0,
                        "vertical_b": 0.0,
                        "lateral_a": 0.0,
                        "lateral_b": 0.0,
                        "energy_a": 0.0,
                    },
                }
            ]
            predictions.write_text(
                "\n".join(json.dumps(row) for row in prediction_rows) + "\n",
                encoding="utf-8",
            )

            report = build_actor_head_readiness(
                heads_path=heads,
                target_keys_path=target_keys,
                model_evaluation_path=evaluation,
                predictions_path=predictions,
                out_json=root / "actor_head_readiness.json",
                out_md=root / "actor_head_readiness.md",
            )

            self.assertTrue(report["contract_ready"])
            self.assertTrue(report["ready_for_supervised_pidnn_actor"])
            self.assertTrue(report["head_metrics_available"])
            self.assertEqual(report["observed"]["head_count"], 3)
            self.assertEqual(report["observed"]["target_count"], 5)
            self.assertEqual(report["blockers"], [])
            self.assertEqual(report["contract_blockers"], [])
            self.assertEqual(report["head_metrics"]["test"]["heads"]["vertical_profile"]["target_count"], 2)
            self.assertAlmostEqual(report["head_metrics"]["test"]["heads"]["vertical_profile"]["weighted_mae"], 0.75)
            self.assertTrue((root / "actor_head_readiness.json").exists())
            self.assertIn("Contract ready: `True`", (root / "actor_head_readiness.md").read_text(encoding="utf-8"))

    def test_actor_head_readiness_blocks_duplicate_missing_and_direct_outputs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": ["a", "b", "c"]}), encoding="utf-8")
            heads = root / "heads.json"
            heads.write_text(
                json.dumps(
                    {
                        "actor_output_kind": "direct_controls",
                        "may_output_direct_controls": True,
                        "heads": [
                            {"name": "bad", "keys": ["a", "a", "pitch_cmd_deg"]},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"test": {"row_count": 25}}), encoding="utf-8")

            report = build_actor_head_readiness(
                heads_path=heads,
                target_keys_path=target_keys,
                model_evaluation_path=evaluation,
                predictions_path=root / "missing_predictions.jsonl",
                out_json=root / "actor_head_readiness.json",
                out_md=root / "actor_head_readiness.md",
            )

            self.assertFalse(report["contract_ready"])
            self.assertFalse(report["ready_for_supervised_pidnn_actor"])
            self.assertIn("missing_target_keys", report["contract_blockers"])
            self.assertIn("extra_head_keys", report["contract_blockers"])
            self.assertIn("duplicate_head_keys", report["contract_blockers"])
            self.assertIn("actor_output_kind", report["contract_blockers"])
            self.assertIn("may_output_direct_controls", report["contract_blockers"])
            self.assertIn("forbidden_outputs_present", report["contract_blockers"])

    def test_strategy_status_does_not_blame_model_quality_when_only_test_split_is_small(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(json.dumps({"current_label_count": 58, "next_batch_count": 24}), encoding="utf-8")
            readiness = root / "readiness.json"
            readiness.write_text(
                json.dumps(
                    {
                        "ready_for_live_ab": False,
                        "ready_for_neural_control": False,
                        "thresholds": {"min_labels": 120},
                        "observed": {
                            "target_count": 12,
                            "shield_fallback_count": 0,
                            "shield_activation_count": 0,
                            "accepted_shadow_count": 23,
                            "accepted_shadow_fault_categories": ["none", "wind_gust", "sensor_bias"],
                            "model_improvements": {
                                "normalized_mae_vs_zero": 0.1,
                                "normalized_rmse_vs_zero": 0.2,
                                "normalized_mae_vs_lookup": 0.1,
                                "normalized_rmse_vs_lookup": 0.1,
                            },
                        },
                        "checks": [
                            {"name": "shadow_advisory_safety", "passed": True},
                            {"name": "shadow_shield_safety", "passed": True},
                            {"name": "accepted_shadow_comparisons", "passed": True},
                            {"name": "accepted_shadow_fault_coverage", "passed": True},
                            {"name": "model_test_rows", "passed": False},
                            {"name": "model_beats_zero_mae", "passed": True},
                            {"name": "model_beats_zero_rmse", "passed": True},
                            {"name": "model_beats_lookup_mae", "passed": True},
                            {"name": "model_beats_lookup_rmse", "passed": True},
                        ],
                        "blockers": [{"name": "dataset_min_labels"}, {"name": "model_test_rows"}],
                    }
                ),
                encoding="utf-8",
            )
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 58,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 58,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 58,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 7,
                            "threshold_upward_vs_positive_ratio": 7 / 58,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"target_count": 12, "test": {"row_count": 12}}), encoding="utf-8")
            shield = root / "shield.json"
            shield.write_text(json.dumps({"name": "unit_shield"}), encoding="utf-8")
            baseline_manifest = root / "baseline_manifest.json"
            baseline_manifest.write_text("{}", encoding="utf-8")
            baseline_profile = root / "baseline_profile.json"
            baseline_profile.write_text("{}", encoding="utf-8")
            scenario_pool = root / "scenarios.json"
            scenario_pool.write_text("[]", encoding="utf-8")
            architecture_doc = root / "architecture.md"
            architecture_doc.write_text("# Architecture", encoding="utf-8")

            strategy = build_strategy_status(
                status_json=status,
                readiness_json=readiness,
                dataset_summary_json=dataset_summary,
                model_evaluation_json=evaluation,
                shield_config=shield,
                baseline_manifest=baseline_manifest,
                baseline_profile=baseline_profile,
                scenario_pool=scenario_pool,
                architecture_doc=architecture_doc,
                observer_model=root / "missing_observer_model.json",
                observer_metrics=root / "missing_observer_metrics.json",
                out_json=root / "strategy.json",
                out_md=root / "strategy.md",
            )

            supervised = {stage["key"]: stage for stage in strategy["stages"]}["supervised_pidnn"]
            self.assertIn("dataset gate is not complete", supervised["blockers"])
            self.assertIn("model test split is too small for live A/B readiness", supervised["blockers"])
            self.assertFalse(
                any(
                    blocker.startswith("supervised PIDNN has not beaten zero/lookup baselines")
                    for blocker in supervised["blockers"]
                )
            )

    def test_strategy_status_keeps_ppo_blocked_after_live_ab_readiness_without_observer(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(json.dumps({"current_label_count": 130, "next_batch_count": 0}), encoding="utf-8")
            readiness = root / "readiness.json"
            checks = [
                "model_test_rows",
                "model_beats_zero_mae",
                "model_beats_zero_rmse",
                "model_beats_lookup_mae",
                "model_beats_lookup_rmse",
                "shadow_advisory_safety",
                "shadow_shield_safety",
                "accepted_shadow_comparisons",
                "accepted_shadow_fault_coverage",
            ]
            readiness.write_text(
                json.dumps(
                    {
                        "ready_for_live_ab": True,
                        "ready_for_neural_control": False,
                        "thresholds": {"min_labels": 120},
                        "observed": {
                            "target_count": 10,
                            "shield_fallback_count": 0,
                            "shield_activation_count": 0,
                            "accepted_shadow_count": 14,
                            "accepted_shadow_fault_categories": ["none", "wind_gust", "sensor_bias"],
                            "model_improvements": {
                                "normalized_mae_vs_zero": 0.1,
                                "normalized_rmse_vs_zero": 0.2,
                                "normalized_mae_vs_lookup": 0.05,
                                "normalized_rmse_vs_lookup": 0.06,
                            },
                        },
                        "checks": [{"name": name, "passed": True} for name in checks],
                        "blockers": [],
                    }
                ),
                encoding="utf-8",
            )
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 130,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 130,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 12,
                            "threshold_upward_vs_positive_ratio": 12 / 130,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(json.dumps({"target_count": 10, "test": {"row_count": 25}}), encoding="utf-8")
            shield = root / "shield.json"
            shield.write_text(json.dumps({"name": "unit_shield"}), encoding="utf-8")
            baseline_manifest = root / "baseline_manifest.json"
            baseline_manifest.write_text("{}", encoding="utf-8")
            baseline_profile = root / "baseline_profile.json"
            baseline_profile.write_text("{}", encoding="utf-8")
            scenario_pool = root / "scenarios.json"
            scenario_pool.write_text("[]", encoding="utf-8")
            architecture_doc = root / "architecture.md"
            architecture_doc.write_text("# Architecture", encoding="utf-8")
            observer_model = root / "observer_model.json"
            observer_model.write_text(
                json.dumps(
                    {
                        "live_control_consumes_observer": False,
                        "direct_neural_control_allowed": False,
                        "pd_pinn_status": {
                            "trained_pinn": False,
                            "uses_physics_residual_auxiliary_loss": False,
                        },
                    }
                ),
                encoding="utf-8",
            )
            observer_metrics = root / "observer_metrics.json"
            observer_metrics.write_text(
                json.dumps(
                    {
                        "algorithm": "supervised_observer_ridge_pd_pinn_scaffold",
                        "row_count": 130,
                        "feature_count": 20,
                        "target_count": 8,
                        "test": {"model": {"weighted_normalized_mae": 0.5}},
                    }
                ),
                encoding="utf-8",
            )

            strategy = build_strategy_status(
                status_json=status,
                readiness_json=readiness,
                dataset_summary_json=dataset_summary,
                model_evaluation_json=evaluation,
                shield_config=shield,
                baseline_manifest=baseline_manifest,
                baseline_profile=baseline_profile,
                scenario_pool=scenario_pool,
                architecture_doc=architecture_doc,
                observer_model=observer_model,
                observer_metrics=observer_metrics,
                out_json=root / "strategy.json",
                out_md=root / "strategy.md",
            )

            stages = {stage["key"]: stage for stage in strategy["stages"]}
            self.assertEqual(stages["live_ab"]["status"], "ready")
            self.assertEqual(stages["observer_scaffold"]["status"], "complete")
            self.assertEqual(stages["observer_model"]["status"], "complete")
            self.assertEqual(stages["observer"]["status"], "blocked")
            self.assertIn("supervised observer exists", stages["observer"]["blockers"][0])
            self.assertEqual(stages["ppo_finetuning"]["status"], "blocked")
            self.assertEqual(strategy["active_stage"], "live_ab")
            self.assertFalse(strategy["ppo_finetuning_allowed"])
            self.assertFalse(strategy["direct_neural_control_allowed"])

    def test_readiness_gate_blocks_missing_neural_objective_coverage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 130,
                        "focus_fault_counts": {
                            "sensor_bias": 12,
                            "sensor_noise": 11,
                            "stabilizer_bias": 10,
                            "engine_asymmetry": 13,
                            "wind_gust": 12,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 14,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 25,
                            "normalized_mae_improvement_vs_zero": 0.1,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": 0.05,
                            "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 128,
                            "rows_missing_objective": 2,
                            "threshold_upward_vs_rows_with_component": 128,
                            "threshold_upward_vs_rows_missing_component": 2,
                            "threshold_upward_vs_positive_count": 12,
                            "threshold_upward_vs_positive_ratio": 12 / 128,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
            )

            self.assertFalse(gate["ready_for_live_ab"])
            blocker_names = {blocker["name"] for blocker in gate["blockers"]}
            self.assertIn("dataset_objective_coverage", blocker_names)

    def test_readiness_gate_blocks_missing_threshold_upward_vs_component_coverage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 130,
                        "focus_fault_counts": {
                            "sensor_bias": 12,
                            "sensor_noise": 11,
                            "stabilizer_bias": 10,
                            "engine_asymmetry": 13,
                            "wind_gust": 12,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 14,
                        "shield_fallback_count": 0,
                        "safety_fallback_count": 0,
                        "all_advisories_passed_safety_without_fallback": True,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 25,
                            "normalized_mae_improvement_vs_zero": 0.1,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": 0.05,
                            "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 130,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 80,
                            "threshold_upward_vs_rows_missing_component": 50,
                            "threshold_upward_vs_positive_count": 10,
                            "threshold_upward_vs_positive_ratio": 10 / 80,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
            )

            self.assertFalse(gate["ready_for_live_ab"])
            blocker_names = {blocker["name"] for blocker in gate["blockers"]}
            self.assertIn("threshold_upward_vs_component_coverage", blocker_names)
            self.assertIn("Threshold upward-VS coverage", (root / "gate.md").read_text(encoding="utf-8"))

    def test_readiness_gate_warns_on_high_threshold_upward_vs_ratio_without_blocking(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 130,
                        "focus_fault_counts": {
                            "sensor_bias": 12,
                            "sensor_noise": 11,
                            "stabilizer_bias": 10,
                            "engine_asymmetry": 13,
                            "wind_gust": 12,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "accepted_best_count": 14,
                        "shield_fallback_count": 0,
                        "safety_fallback_count": 0,
                        "all_advisories_passed_safety_without_fallback": True,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 25,
                            "normalized_mae_improvement_vs_zero": 0.1,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": 0.05,
                            "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 130,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 130,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 70,
                            "threshold_upward_vs_positive_ratio": 70 / 130,
                            "threshold_upward_vs_weighted_max": 9.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 5,
                            "threshold_glideslope_saturation_positive_ratio": 5 / 130,
                            "threshold_glideslope_saturation_weighted_max": 3.0,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
            )

            self.assertTrue(gate["ready_for_live_ab"])
            self.assertEqual(gate["blockers"], [])
            self.assertIn("threshold_upward_vs_positive_ratio", {warning["name"] for warning in gate["warnings"]})

    def test_readiness_gate_blocks_shadow_shield_fallback(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = root / "status.json"
            status.write_text(
                json.dumps(
                    {
                        "current_label_count": 130,
                        "focus_fault_counts": {
                            "sensor_bias": 12,
                            "sensor_noise": 11,
                            "stabilizer_bias": 10,
                            "engine_asymmetry": 13,
                            "wind_gust": 12,
                        },
                    }
                ),
                encoding="utf-8",
            )
            shadow = root / "shadow.json"
            shadow.write_text(
                json.dumps(
                    {
                        "all_advisories_shadow_only": True,
                        "applied_to_controller_true_count": 0,
                        "shield_activation_count": 2,
                        "shield_fallback_count": 1,
                        "all_advisories_passed_shield_without_fallback": False,
                        "accepted_best_count": 14,
                        "by_fault_category": {
                            "sensor_bias": {"accepted_best_count": 4},
                            "stabilizer_bias": {"accepted_best_count": 5},
                            "engine_asymmetry": {"accepted_best_count": 5},
                        },
                    }
                ),
                encoding="utf-8",
            )
            evaluation = root / "evaluation.json"
            evaluation.write_text(
                json.dumps(
                    {
                        "test": {
                            "row_count": 25,
                            "normalized_mae_improvement_vs_zero": 0.1,
                            "normalized_rmse_improvement_vs_zero": 0.2,
                            "normalized_mae_improvement_vs_fault_category_lookup": 0.05,
                            "normalized_rmse_improvement_vs_fault_category_lookup": 0.06,
                        }
                    }
                ),
                encoding="utf-8",
            )
            target_keys = root / "target_keys.json"
            target_keys.write_text(json.dumps({"target_keys": [f"k{i}" for i in range(10)]}), encoding="utf-8")
            dataset_summary = root / "dataset_summary.json"
            dataset_summary.write_text(
                json.dumps(
                    {
                        "row_count": 130,
                        "neural_pid_objective_metrics": {
                            "rows_with_objective": 130,
                            "rows_missing_objective": 0,
                            "threshold_upward_vs_rows_with_component": 130,
                            "threshold_upward_vs_rows_missing_component": 0,
                            "threshold_upward_vs_positive_count": 12,
                            "threshold_upward_vs_positive_ratio": 12 / 130,
                            "threshold_upward_vs_weighted_max": 2.0,
                            "threshold_glideslope_saturation_rows_with_component": 130,
                            "threshold_glideslope_saturation_rows_missing_component": 0,
                            "threshold_glideslope_saturation_positive_count": 4,
                            "threshold_glideslope_saturation_positive_ratio": 4 / 130,
                            "threshold_glideslope_saturation_weighted_max": 2.0,
                        },
                    }
                ),
                encoding="utf-8",
            )

            gate = build_readiness_gate(
                status_json=status,
                shadow_comparison_json=shadow,
                model_evaluation_json=evaluation,
                target_keys_json=target_keys,
                dataset_summary_json=dataset_summary,
                out_json=root / "gate.json",
                out_md=root / "gate.md",
            )

            self.assertFalse(gate["ready_for_live_ab"])
            blocker_names = {blocker["name"] for blocker in gate["blockers"]}
            self.assertIn("shadow_shield_safety", blocker_names)

    def test_readiness_collection_plan_prioritizes_current_deficits(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            labeled = _row(0)
            labeled["conditions"]["faults_enabled"] = ["sensor_bias"]
            labeled["conditions"]["fault_category"] = "sensor_bias"
            labeled["conditions"]["lateral_offset_nm"] = 0.1
            labeled["conditions"]["initial_speed_kt"] = 158.0
            labeled["conditions"]["weather"] = {"wind_speed_kt": 2.0, "gust_kt": 1.0}
            dataset.write_text(json.dumps(labeled) + "\n", encoding="utf-8")
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "low_priority_clean",
                            "dataset_layer": "clean_baseline",
                            "lateral_offset_nm": 0.1,
                            "initial_speed_kt": 158.0,
                            "weather": {"wind_speed_kt": 1.0, "gust_kt": 1.0},
                            "faults": {"enabled": []},
                        },
                        {
                            "name": "deficit_combo",
                            "dataset_layer": "holdout_unseen",
                            "lateral_offset_nm": 1.5,
                            "initial_speed_kt": 149.0,
                            "altitude_error_m": 45.0,
                            "weather": {"wind_speed_kt": 14.0, "gust_kt": 9.0},
                            "faults": {"enabled": ["sensor_noise", "wind_gust"]},
                        },
                        {
                            "name": "single_deficit",
                            "dataset_layer": "single_approach_faults",
                            "lateral_offset_nm": 0.2,
                            "initial_speed_kt": 159.0,
                            "weather": {"wind_speed_kt": 2.0, "gust_kt": 2.0},
                            "faults": {"enabled": ["engine_asymmetry"]},
                        },
                    ]
                ),
                encoding="utf-8",
            )
            readiness = root / "readiness.json"
            readiness.write_text(
                json.dumps(
                    {
                        "ready_for_live_ab": False,
                        "blockers": [{"name": "focus_fault_label_floor"}, {"name": "dataset_min_labels"}],
                        "observed": {
                            "focus_fault_counts": {
                                "sensor_bias": 1,
                                "sensor_noise": 0,
                                "stabilizer_bias": 0,
                                "engine_asymmetry": 0,
                                "wind_gust": 0,
                            }
                        },
                    }
                ),
                encoding="utf-8",
            )

            plan = build_readiness_collection_plan(
                dataset_path=dataset,
                scenarios_path=scenarios,
                readiness_path=readiness,
                out_dir=root / "plan",
                batch_size=2,
                min_focus_labels=2,
                min_large_lateral_labels=1,
                min_high_low_energy_labels=1,
                min_wind_stress_labels=1,
            )

            self.assertEqual(plan["recommended_batch"][0]["scenario_name"], "deficit_combo")
            self.assertIn("readiness_focus_deficit:sensor_noise:2", plan["recommended_batch"][0]["priority_reasons"])
            self.assertIn("readiness_stress_deficit:large_lateral_offset:1", plan["recommended_batch"][0]["priority_reasons"])
            self.assertEqual(plan["focus_deficits"]["sensor_bias"], 1)
            self.assertEqual(plan["focus_deficits"]["sensor_noise"], 2)
            self.assertTrue((root / "plan" / "readiness_next_batch_scenarios.json").exists())
            self.assertIn("--scenarios", plan["next_live_loop_command"])

    def test_readiness_collection_plan_skips_repair_backlog(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            dataset.write_text("", encoding="utf-8")
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "hard_rejected_case",
                            "dataset_layer": "holdout_unseen",
                            "lateral_offset_nm": 1.6,
                            "initial_speed_kt": 149.0,
                            "weather": {"wind_speed_kt": 18.0, "gust_kt": 10.0},
                            "faults": {"enabled": ["engine_asymmetry", "stabilizer_bias"]},
                        },
                        {
                            "name": "next_collectable_case",
                            "dataset_layer": "single_approach_faults",
                            "lateral_offset_nm": 0.4,
                            "initial_speed_kt": 158.0,
                            "weather": {"wind_speed_kt": 4.0, "gust_kt": 2.0},
                            "faults": {"enabled": ["engine_asymmetry"]},
                        },
                    ]
                ),
                encoding="utf-8",
            )
            readiness = root / "readiness.json"
            readiness.write_text(json.dumps({"ready_for_live_ab": False, "blockers": []}), encoding="utf-8")
            backlog = root / "repair_backlog.json"
            backlog.write_text(
                json.dumps(
                    {
                        "scenarios": [
                            {
                                "scenario_name": "hard_rejected_case",
                                "status": "needs_profile_repair",
                                "reason": "no accepted PID profile",
                                "last_run": "runs/sweeps/example",
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )

            plan = build_readiness_collection_plan(
                dataset_path=dataset,
                scenarios_path=scenarios,
                readiness_path=readiness,
                out_dir=root / "plan",
                batch_size=2,
                repair_backlog_path=backlog,
            )

            self.assertEqual(plan["repair_backlog_count"], 1)
            self.assertEqual(plan["excluded_for_repair_count"], 1)
            self.assertEqual(plan["recommended_batch"][0]["scenario_name"], "next_collectable_case")
            next_batch = json.loads((root / "plan" / "readiness_next_batch_scenarios.json").read_text(encoding="utf-8"))
            self.assertEqual([item["name"] for item in next_batch], ["next_collectable_case"])

            override_plan = build_readiness_collection_plan(
                dataset_path=dataset,
                scenarios_path=scenarios,
                readiness_path=readiness,
                out_dir=root / "override_plan",
                batch_size=2,
                repair_backlog_path=backlog,
                include_repair_backlog=True,
            )
            self.assertEqual(override_plan["excluded_for_repair_count"], 0)
            self.assertEqual(override_plan["recommended_batch"][0]["scenario_name"], "hard_rejected_case")

    def test_collection_batch_records_telemetry_unavailable_without_sweep(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(json.dumps([_row(0)["conditions"]]), encoding="utf-8")
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "pid_v2_accepted", "config": "missing.json"}]}), encoding="utf-8")
            model = root / "model.json"
            model.write_text(json.dumps({"target_keys": []}), encoding="utf-8")
            out_root = root / "runs"

            args = Namespace(
                scenarios=str(scenarios),
                profiles=str(profiles),
                shadow_model=str(model),
                out_root=str(out_root),
                batch_id="unit_batch",
                start=0,
                limit=1,
                max_seconds=10.0,
                first_telemetry_timeout_s=1.0,
                probe_host="127.0.0.1",
                probe_port=9,
                probe_timeout_s=0.1,
                probe_min_packets=1,
                skip_probe=False,
                wait_for_telemetry=False,
                wait_timeout_s=0.2,
                wait_interval_s=0.1,
                post_spawn_precheck=False,
                post_spawn_retries=0,
                health_check_after_s=60.0,
                health_check_max_abs_hdef=1.2,
                health_check_max_abs_gerr_m=85.0,
                health_check_min_ias_mps=58.0,
                health_check_max_ias_mps=92.0,
                health_check_max_abs_vs_mps=14.0,
                early_reject=False,
                early_reject_after_s=90.0,
                early_reject_max_abs_hdef=2.3,
                early_reject_max_abs_gerr_m=140.0,
                early_reject_min_ias_mps=50.0,
                early_reject_max_ias_mps=98.0,
                early_reject_max_abs_vs_mps=18.0,
                dry_run=False,
            )
            result = run_batch(args)

            self.assertEqual(result["status"], "telemetry_unavailable")
            self.assertFalse(result["applied_neural_pid_to_controller"])
            self.assertFalse(result["dry_run"])
            self.assertEqual(result["start"], 0)
            self.assertEqual(result["limit"], 1)
            self.assertEqual(result["selected_count"], 1)
            self.assertEqual(result["selected_range"], {"start": 0, "end_exclusive": 1, "count": 1})
            self.assertEqual(result["telemetry_wait"]["attempt_count"], 1)
            self.assertFalse(result["telemetry_wait"]["ok"])
            manifest = out_root / "unit_batch" / "collection_manifest.json"
            self.assertTrue(manifest.exists())
            self.assertFalse((out_root / "unit_batch" / "profile_results.json").exists())

    def test_collection_batch_can_wait_for_telemetry_before_guarding_out(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(json.dumps([_row(0)["conditions"]]), encoding="utf-8")
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "pid_v2_accepted", "config": "missing.json"}]}), encoding="utf-8")
            model = root / "model.json"
            model.write_text(json.dumps({"target_keys": []}), encoding="utf-8")

            args = Namespace(
                scenarios=str(scenarios),
                profiles=str(profiles),
                shadow_model=str(model),
                out_root=str(root / "runs"),
                batch_id="wait_unit_batch",
                start=0,
                limit=1,
                max_seconds=10.0,
                first_telemetry_timeout_s=1.0,
                probe_host="127.0.0.1",
                probe_port=9,
                probe_timeout_s=0.05,
                probe_min_packets=1,
                skip_probe=False,
                wait_for_telemetry=True,
                wait_timeout_s=0.12,
                wait_interval_s=0.05,
                post_spawn_precheck=False,
                post_spawn_retries=0,
                health_check_after_s=60.0,
                health_check_max_abs_hdef=1.2,
                health_check_max_abs_gerr_m=85.0,
                health_check_min_ias_mps=58.0,
                health_check_max_ias_mps=92.0,
                health_check_max_abs_vs_mps=14.0,
                early_reject=False,
                early_reject_after_s=90.0,
                early_reject_max_abs_hdef=2.3,
                early_reject_max_abs_gerr_m=140.0,
                early_reject_min_ias_mps=50.0,
                early_reject_max_ias_mps=98.0,
                early_reject_max_abs_vs_mps=18.0,
                dry_run=False,
            )

            result = run_batch(args)

            self.assertEqual(result["status"], "telemetry_unavailable")
            self.assertTrue(result["telemetry_wait"]["enabled"])
            self.assertGreaterEqual(result["telemetry_wait"]["attempt_count"], 1)
            self.assertFalse(result["telemetry_wait"]["ok"])
            self.assertFalse(result["applied_neural_pid_to_controller"])

    def test_collection_batch_routes_single_sensor_scenario_to_sensor_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "sensor_case",
                            "faults": {"enabled": ["sensor_bias", "sensor_noise"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            sensor_profiles = root / "sensor_profiles.json"
            sensor_profiles.write_text(json.dumps({"profiles": [{"name": "sensor"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles=str(sensor_profiles),
                    sensor_large_offset_profiles=str(root / "sensor_large_profiles.json"),
                    disable_sensor_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(sensor_profiles))

    def test_collection_batch_defers_faults_until_after_extended_spawn_precheck(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps([{"name": "stabilizer_case", "faults": {"enabled": ["stabilizer_bias"]}}]),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "baseline"}]}), encoding="utf-8")
            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios), profiles=str(profiles), shadow_model="", start=0, limit=1,
                    max_seconds=10.0, first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0, health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0, health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0, health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=True, post_spawn_retries=0,
                    post_spawn_probe_timeout_s=8.0, post_spawn_probe_min_packets=6,
                    post_spawn_max_ias_error_kt=35.0, post_spawn_min_ias_kt=110.0,
                    post_spawn_max_abs_vs_mps=10.0, post_spawn_max_distance_error_m=2500.0,
                    post_spawn_stability_tail_packets=12, early_reject=False, dry_run=True,
                ),
                root / "runs",
            )

        self.assertIn("--defer-fault-profile-until-post-spawn", command)
        self.assertEqual(command[command.index("--replicates") + 1], "3")
        self.assertEqual(command[command.index("--min-accepted-replicas") + 1], "0")
        self.assertEqual(command[command.index("--screening-replicates") + 1], "1")
        self.assertEqual(command[command.index("--post-spawn-retries") + 1], "0")
        self.assertEqual(command[command.index("--post-spawn-probe-timeout-s") + 1], "8.0")
        self.assertEqual(command[command.index("--post-spawn-probe-min-packets") + 1], "6")
        self.assertEqual(command[command.index("--post-spawn-stability-tail-packets") + 1], "12")

    def test_collection_batch_routes_large_offset_stabilizer_case_to_lateral_grid(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "stabilizer_large_offset",
                            "lateral_offset_nm": 0.55,
                            "faults": {"enabled": ["stabilizer_bias"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "baseline"}]}), encoding="utf-8")
            lateral_profiles = root / "stabilizer_lateral.json"
            lateral_profiles.write_text(json.dumps({"profiles": [{"name": "lateral"}]}), encoding="utf-8")
            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios), profiles=str(profiles), shadow_model="", start=0, limit=1,
                    max_seconds=10.0, first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0, health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0, health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0, health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False, post_spawn_retries=0, early_reject=False, dry_run=True,
                    stabilizer_large_offset_profiles=str(lateral_profiles),
                    stabilizer_large_offset_threshold_nm=0.45,
                ),
                root / "runs",
            )

        self.assertEqual(command[command.index("--profiles") + 1], str(lateral_profiles))

    def test_collection_batch_routes_loc_invalid_to_geometry_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "loc_invalid_case",
                            "lateral_offset_nm": 0.45,
                            "faults": {"enabled": ["loc_invalid"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            loc_invalid_profiles = root / "loc_invalid_profiles.json"
            loc_invalid_profiles.write_text(json.dumps({"profiles": [{"name": "loc_invalid_geo"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    loc_invalid_profiles=str(loc_invalid_profiles),
                    disable_sensor_profile_routing=False,
                    large_offset_profiles=str(root / "large_profiles.json"),
                    large_offset_profile_threshold_nm=0.6,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(loc_invalid_profiles))
            self.assertEqual(command[command.index("--large-offset-profiles") + 1], str(loc_invalid_profiles))

    def test_collection_batch_routes_clean_weather_mass_to_vertical_balance_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "xppython_06r_quality_v1_weather_mass_speed_offset_0008",
                            "dataset_layer": "weather_mass_speed_offset",
                            "lateral_offset_nm": 0.1,
                            "faults": {"enabled": []},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            clean_profiles = root / "clean_vertical_profiles.json"
            clean_profiles.write_text(json.dumps({"profiles": [{"name": "clean_vertical"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    loc_invalid_profiles="",
                    clean_vertical_balance_profiles=str(clean_profiles),
                    disable_sensor_profile_routing=False,
                    disable_clean_vertical_balance_profile_routing=False,
                    large_offset_profiles=str(root / "large_profiles.json"),
                    large_offset_profile_threshold_nm=0.6,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(clean_profiles))

    def test_collection_batch_routes_refined_weather_offset_to_final_axis_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "xppython_06r_quality_v1_weather_mass_speed_offset_refined_0026",
                            "dataset_layer": "weather_mass_speed_offset_refined",
                            "lateral_offset_nm": 0.324,
                            "intercept_angle_deg": -0.1,
                            "initial_speed_kt": 151.3,
                            "weather": {
                                "wind_speed_kt": 5.3,
                                "gust_kt": 2.1,
                            },
                            "faults": {"enabled": []},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            clean_profiles = root / "clean_vertical_profiles.json"
            clean_profiles.write_text(json.dumps({"profiles": [{"name": "clean_vertical"}]}), encoding="utf-8")
            weather_axis_profiles = root / "weather_axis_profiles.json"
            weather_axis_profiles.write_text(json.dumps({"profiles": [{"name": "weather_axis"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    loc_invalid_profiles="",
                    clean_vertical_balance_profiles=str(clean_profiles),
                    weather_final_axis_profiles=str(weather_axis_profiles),
                    disable_sensor_profile_routing=False,
                    disable_clean_vertical_balance_profile_routing=False,
                    disable_weather_final_axis_profile_routing=False,
                    large_offset_profiles=str(root / "large_profiles.json"),
                    large_offset_profile_threshold_nm=0.6,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(weather_axis_profiles))

    def test_collection_batch_routes_windy_weather_mass_to_final_axis_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "xppython_06r_quality_v1_weather_mass_speed_offset_0010",
                            "dataset_layer": "weather_mass_speed_offset",
                            "lateral_offset_nm": 0.3,
                            "intercept_angle_deg": -12.2,
                            "initial_speed_kt": 164.2,
                            "weather": {
                                "wind_speed_kt": 13.3,
                                "gust_kt": 4.3,
                            },
                            "faults": {"enabled": []},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            clean_profiles = root / "clean_vertical_profiles.json"
            clean_profiles.write_text(json.dumps({"profiles": [{"name": "clean_vertical"}]}), encoding="utf-8")
            weather_axis_profiles = root / "weather_axis_profiles.json"
            weather_axis_profiles.write_text(json.dumps({"profiles": [{"name": "weather_axis"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    loc_invalid_profiles="",
                    clean_vertical_balance_profiles=str(clean_profiles),
                    weather_final_axis_profiles=str(weather_axis_profiles),
                    disable_sensor_profile_routing=False,
                    disable_clean_vertical_balance_profile_routing=False,
                    disable_weather_final_axis_profile_routing=False,
                    large_offset_profiles=str(root / "large_profiles.json"),
                    large_offset_profile_threshold_nm=0.6,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(weather_axis_profiles))

    def test_collection_batch_routes_clean_no_bias_to_ils_reference_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "xppython_06r_clean_no_bias_reference",
                            "dataset_layer": "manual_clean_reference",
                            "reference_mode": "ils_reference",
                            "lateral_offset_nm": 0.0,
                            "faults": {"enabled": []},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            clean_ils_profiles = root / "clean_ils_profiles.json"
            clean_ils_profiles.write_text(json.dumps({"profiles": [{"name": "clean_ils"}]}), encoding="utf-8")
            clean_vertical_profiles = root / "clean_vertical_profiles.json"
            clean_vertical_profiles.write_text(json.dumps({"profiles": [{"name": "clean_vertical"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    loc_invalid_profiles="",
                    clean_ils_reference_profiles=str(clean_ils_profiles),
                    clean_vertical_balance_profiles=str(clean_vertical_profiles),
                    disable_sensor_profile_routing=False,
                    disable_clean_ils_reference_profile_routing=False,
                    disable_clean_vertical_balance_profile_routing=False,
                    large_offset_profiles=str(root / "large_profiles.json"),
                    large_offset_profile_threshold_nm=0.6,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(clean_ils_profiles))
            self.assertEqual(command[command.index("--large-offset-profiles") + 1], str(clean_ils_profiles))

    def test_collection_batch_routes_sensor_control_degradation_to_combined_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "sensor_control_case",
                            "lateral_offset_nm": 0.2,
                            "faults": {"enabled": ["control_degradation", "sensor_bias", "sensor_noise"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            sensor_profiles = root / "sensor_profiles.json"
            sensor_profiles.write_text(json.dumps({"profiles": [{"name": "sensor"}]}), encoding="utf-8")
            combined_profiles = root / "combined_profiles.json"
            combined_profiles.write_text(json.dumps({"profiles": [{"name": "combined"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles=str(sensor_profiles),
                    sensor_control_degradation_profiles=str(combined_profiles),
                    sensor_large_offset_profiles=str(root / "sensor_large_profiles.json"),
                    disable_sensor_profile_routing=False,
                    large_offset_profiles=str(root / "large_profiles.json"),
                    control_degradation_large_offset_profiles=str(root / "control_large_profiles.json"),
                    large_offset_profile_threshold_nm=0.7,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(combined_profiles))

    def test_collection_batch_passes_midcourse_reject_options_to_sweep(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(json.dumps([{"name": "midcourse_case"}]), encoding="utf-8")
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    disable_sensor_profile_routing=False,
                    large_offset_profiles=str(profiles),
                    large_offset_profile_threshold_nm=0.7,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    midcourse_reject_after_s=150.0,
                    midcourse_reject_min_distance_m=4500.0,
                    midcourse_reject_max_distance_m=13000.0,
                    midcourse_reject_max_abs_latdev_m=120.0,
                    midcourse_reject_max_abs_heading_error_deg=8.0,
                    midcourse_reject_max_abs_gerr_m=90.0,
                    midcourse_reject_min_gerr_m=-70.0,
                    midcourse_reject_max_gerr_m=60.0,
                    midcourse_reject_min_ias_mps=55.0,
                    midcourse_reject_max_ias_mps=95.0,
                    midcourse_reject_min_vs_mps=-15.0,
                    midcourse_reject_max_vs_mps=4.0,
                    midcourse_reject_max_abs_vs_mps=16.0,
                    midcourse_reject_max_abs_pitch_cmd_deg=12.0,
                    midcourse_reject_max_abs_roll_cmd_deg=18.0,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--midcourse-reject-after-s") + 1], "150.0")
            self.assertEqual(command[command.index("--midcourse-reject-max-abs-latdev-m") + 1], "120.0")
            self.assertEqual(command[command.index("--midcourse-reject-min-gerr-m") + 1], "-70.0")
            self.assertEqual(command[command.index("--midcourse-reject-max-ias-mps") + 1], "95.0")

    def test_collection_batch_routes_sensor_large_offset_to_sensor_large_bank(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "sensor_large_case",
                            "lateral_offset_nm": 1.1,
                            "faults": {"enabled": ["sensor_bias", "sensor_noise"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            sensor_profiles = root / "sensor_profiles.json"
            sensor_profiles.write_text(json.dumps({"profiles": [{"name": "sensor"}]}), encoding="utf-8")
            large_profiles = root / "large_profiles.json"
            large_profiles.write_text(json.dumps({"profiles": [{"name": "large"}]}), encoding="utf-8")
            sensor_large_profiles = root / "sensor_large_profiles.json"
            sensor_large_profiles.write_text(json.dumps({"profiles": [{"name": "sensor_large"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles=str(sensor_profiles),
                    sensor_large_offset_profiles=str(sensor_large_profiles),
                    disable_sensor_profile_routing=False,
                    large_offset_profiles=str(large_profiles),
                    large_offset_profile_threshold_nm=0.7,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(sensor_profiles))
            self.assertEqual(command[command.index("--large-offset-profiles") + 1], str(sensor_large_profiles))

    def test_collection_batch_routes_control_degradation_large_offset_to_control_bank(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            scenarios.write_text(
                json.dumps(
                    [
                        {
                            "name": "control_large_case",
                            "lateral_offset_nm": 1.35,
                            "faults": {"enabled": ["control_degradation"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": [{"name": "standard"}]}), encoding="utf-8")
            large_profiles = root / "large_profiles.json"
            large_profiles.write_text(json.dumps({"profiles": [{"name": "large"}]}), encoding="utf-8")
            control_large_profiles = root / "control_large_profiles.json"
            control_large_profiles.write_text(json.dumps({"profiles": [{"name": "control_large"}]}), encoding="utf-8")

            command = build_sweep_command(
                Namespace(
                    scenarios=str(scenarios),
                    profiles=str(profiles),
                    sensor_profiles="",
                    sensor_large_offset_profiles="",
                    control_degradation_large_offset_profiles=str(control_large_profiles),
                    disable_sensor_profile_routing=False,
                    large_offset_profiles=str(large_profiles),
                    large_offset_profile_threshold_nm=0.7,
                    disable_large_offset_profile_routing=False,
                    shadow_model="",
                    out_root=str(root / "runs"),
                    batch_id="unit_batch",
                    start=0,
                    limit=1,
                    max_seconds=10.0,
                    first_telemetry_timeout_s=1.0,
                    health_check_after_s=60.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    early_reject=False,
                    dry_run=True,
                ),
                root / "runs" / "unit_batch",
            )

            self.assertEqual(command[command.index("--profiles") + 1], str(profiles))
            self.assertEqual(command[command.index("--large-offset-profiles") + 1], str(control_large_profiles))

    def test_candidate_sweep_routes_large_lateral_scenario_to_repair_bank(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenario_path = root / "scenarios.json"
            scenario_path.write_text(
                json.dumps(
                    [
                        {
                            "name": "large_offset_case",
                            "lateral_offset_nm": 1.2,
                            "faults": {"enabled": ["wind_gust"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            config = root / "pid.json"
            config.write_text(json.dumps({"pid": {}}), encoding="utf-8")
            profiles = root / "profiles.json"
            profiles.write_text(
                json.dumps({"profiles": [{"name": "pid_v2_accepted", "config": str(config)}]}),
                encoding="utf-8",
            )
            large_profiles = root / "large_profiles.json"
            large_profiles.write_text(
                json.dumps(
                    {
                        "profiles": [
                            {"name": "pid_v2_accepted", "config": str(config)},
                            {"name": "large_offset_candidate", "config": str(config)},
                        ]
                    }
                ),
                encoding="utf-8",
            )

            manifest = run_sweep(
                Namespace(
                    scenarios=str(scenario_path),
                    profiles=str(profiles),
                    large_offset_profiles=str(large_profiles),
                    large_offset_profile_threshold_nm=0.7,
                    disable_large_offset_profile_routing=False,
                    base_profile="pid_v2_accepted",
                    out_dir=str(root / "sweep"),
                    start=0,
                    limit=1,
                    max_seconds=1.0,
                    first_telemetry_timeout_s=1.0,
                    stop_after_threshold_s=1.0,
                    stop_after_wow_s=1.0,
                    min_stop_after_spawn_s=1.0,
                    abort_roll_deg=18.0,
                    abort_vs_mps=24.0,
                    post_spawn_precheck=False,
                    post_spawn_retries=0,
                    post_spawn_probe_timeout_s=1.0,
                    post_spawn_probe_min_packets=1,
                    post_spawn_max_ias_error_kt=35.0,
                    post_spawn_min_ias_kt=110.0,
                    post_spawn_max_abs_vs_mps=10.0,
                    post_spawn_max_distance_error_m=2500.0,
                    early_reject_after_s=-1.0,
                    early_reject_min_distance_m=3000.0,
                    early_reject_max_abs_hdef=0.0,
                    early_reject_max_abs_gerr_m=0.0,
                    early_reject_min_ias_mps=0.0,
                    early_reject_max_ias_mps=0.0,
                    early_reject_max_abs_vs_mps=0.0,
                    early_reject_large_lateral_min_start_m=0.0,
                    early_reject_large_lateral_min_progress_ratio=0.0,
                    midcourse_reject_after_s=-1.0,
                    midcourse_reject_min_distance_m=2500.0,
                    midcourse_reject_max_distance_m=9000.0,
                    midcourse_reject_max_abs_latdev_m=0.0,
                    midcourse_reject_max_abs_heading_error_deg=0.0,
                    midcourse_reject_max_abs_gerr_m=0.0,
                    midcourse_reject_min_gerr_m=0.0,
                    midcourse_reject_max_gerr_m=0.0,
                    midcourse_reject_min_ias_mps=0.0,
                    midcourse_reject_max_ias_mps=0.0,
                    midcourse_reject_min_vs_mps=0.0,
                    midcourse_reject_max_vs_mps=0.0,
                    midcourse_reject_max_abs_vs_mps=0.0,
                    midcourse_reject_max_abs_pitch_cmd_deg=0.0,
                    midcourse_reject_max_abs_roll_cmd_deg=0.0,
                    health_check_after_s=-1.0,
                    health_check_min_distance_m=2500.0,
                    health_check_max_abs_hdef=1.2,
                    health_check_max_abs_gerr_m=85.0,
                    health_check_min_ias_mps=58.0,
                    health_check_max_ias_mps=92.0,
                    health_check_max_abs_vs_mps=14.0,
                    shadow_model="",
                    shadow_out_dir="",
                    shadow_run_id="",
                    no_shadow_compare=True,
                    dry_run=True,
                )
            )

            rows = json.loads((root / "sweep" / "profile_results.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["large_offset_profile_routing"]["profiles"], str(large_profiles))
            self.assertEqual(rows[0]["profile_routing"], "large_offset")
            self.assertEqual([item["profile"] for item in rows[0]["candidate_results"]], ["pid_v2_accepted", "large_offset_candidate"])

    def test_collection_loop_dry_run_plans_next_shadow_batch(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset" / "best_pid_corrections_dataset.jsonl"
            dataset.parent.mkdir()
            dataset.write_text("\n".join(json.dumps(row) for row in [_row(0), _row(1), _row(2)]) + "\n", encoding="utf-8")
            queue_summary = root / "plan" / "summary.json"
            queue_summary.parent.mkdir()
            queue_summary.write_text(json.dumps({"target_min_labels": 5, "target_max_labels": 7}), encoding="utf-8")
            next_batch = root / "plan" / "next_batch.json"
            next_batch.write_text(
                json.dumps([{"name": "queued_engine", "fault_category": "engine_asymmetry"}]),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(json.dumps({"profiles": []}), encoding="utf-8")
            model = root / "model.json"
            model.write_text(json.dumps({"target_keys": []}), encoding="utf-8")

            args = Namespace(
                scenarios=str(next_batch),
                profiles=str(profiles),
                sensor_profiles=str(root / "sensor_profiles.json"),
                sensor_large_offset_profiles=str(root / "sensor_large_profiles.json"),
                disable_sensor_profile_routing=False,
                shadow_model=str(model),
                out_root=str(root / "sweeps"),
                dataset=str(dataset),
                queue_summary=str(queue_summary),
                collection_plan_dir=str(root / "plan"),
                status_json=str(root / "plan" / "status.json"),
                status_md=str(root / "plan" / "status.md"),
                manifest=str(root / "plan" / "last_loop.json"),
                all_scenarios=str(next_batch),
                reference_baseline=str(root / "baseline.json"),
                target_keys=str(root / "target_keys.json"),
                model_dir=str(root / "model_dir"),
                target_min_labels=5,
                target_max_labels=7,
                alpha=100.0,
                force_train=False,
                max_batches=2,
                batch_limit=1,
                batch_id="",
                max_seconds=10.0,
                first_telemetry_timeout_s=1.0,
                probe_host="127.0.0.1",
                probe_port=9,
                probe_timeout_s=0.05,
                probe_min_packets=1,
                skip_probe=False,
                wait_for_telemetry=True,
                wait_timeout_s=0.12,
                wait_interval_s=0.05,
                post_spawn_precheck=True,
                post_spawn_retries=1,
                post_spawn_probe_timeout_s=3.0,
                post_spawn_probe_min_packets=2,
                post_spawn_max_ias_error_kt=22.0,
                post_spawn_min_ias_kt=125.0,
                post_spawn_max_abs_vs_mps=8.0,
                post_spawn_max_distance_error_m=1800.0,
                health_check_after_s=60.0,
                health_check_max_abs_hdef=1.2,
                health_check_max_abs_gerr_m=85.0,
                health_check_min_ias_mps=58.0,
                health_check_max_ias_mps=92.0,
                health_check_max_abs_vs_mps=14.0,
                early_reject=True,
                early_reject_after_s=90.0,
                early_reject_max_abs_hdef=2.3,
                early_reject_max_abs_gerr_m=140.0,
                early_reject_min_ias_mps=50.0,
                early_reject_max_ias_mps=98.0,
                early_reject_max_abs_vs_mps=18.0,
                midcourse_reject_after_s=150.0,
                midcourse_reject_min_distance_m=2500.0,
                midcourse_reject_max_distance_m=9000.0,
                midcourse_reject_max_abs_latdev_m=120.0,
                midcourse_reject_max_abs_heading_error_deg=12.0,
                midcourse_reject_max_abs_gerr_m=0.0,
                midcourse_reject_min_gerr_m=-70.0,
                midcourse_reject_max_gerr_m=60.0,
                midcourse_reject_min_ias_mps=55.0,
                midcourse_reject_max_ias_mps=95.0,
                midcourse_reject_min_vs_mps=-15.0,
                midcourse_reject_max_vs_mps=4.0,
                midcourse_reject_max_abs_vs_mps=16.0,
                midcourse_reject_max_abs_pitch_cmd_deg=12.0,
                midcourse_reject_max_abs_roll_cmd_deg=18.0,
                dry_run=True,
            )

            manifest = run_collection_loop(args)

            self.assertEqual(manifest["mode"], "dry_run")
            self.assertEqual(manifest["stop_reason"], "dry_run")
            self.assertEqual(manifest["launched_batches"], 0)
            self.assertEqual(manifest["final_label_count"], 3)
            self.assertEqual(manifest["events"][0]["event"], "status_checked")
            self.assertEqual(manifest["events"][1]["event"], "batch_planned")
            self.assertFalse(manifest["events"][1]["applied_neural_pid_to_controller"])
            self.assertIn("--shadow-model", manifest["events"][1]["command"])
            self.assertIn("--post-spawn-min-ias-kt", manifest["events"][1]["command"])
            self.assertIn("125.0", manifest["events"][1]["command"])
            self.assertIn("--post-spawn-max-abs-vs-mps", manifest["events"][1]["command"])
            self.assertIn("8.0", manifest["events"][1]["command"])
            self.assertIn("--midcourse-reject-after-s", manifest["events"][1]["command"])
            self.assertIn("150.0", manifest["events"][1]["command"])
            self.assertIn("--midcourse-reject-max-abs-latdev-m", manifest["events"][1]["command"])
            self.assertIn("120.0", manifest["events"][1]["command"])
            self.assertTrue((root / "plan" / "last_loop.json").exists())
            self.assertFalse((root / "sweeps").exists())

    def test_collection_status_summarizes_dataset_shadow_and_guard(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            dataset.write_text(
                "\n".join(json.dumps(row) for row in [_row(0), _row(1), _row(2)]) + "\n",
                encoding="utf-8",
            )
            queue_summary = root / "summary.json"
            queue_summary.write_text(
                json.dumps({"target_min_labels": 5, "target_max_labels": 7}),
                encoding="utf-8",
            )
            next_batch = root / "next_batch.json"
            next_batch.write_text(
                json.dumps(
                    [
                        {
                            "name": "queued_stabilizer",
                            "fault_category": "stabilizer_bias",
                            "faults": {"enabled": ["stabilizer_bias"]},
                        },
                        {
                            "name": "queued_sensor_wind",
                            "fault_category": "sensor_bias+sensor_noise+wind_gust",
                            "faults": {"enabled": ["sensor_bias", "sensor_noise", "wind_gust"]},
                        },
                    ]
                ),
                encoding="utf-8",
            )
            shadow_dir = root / "shadow" / "preflight"
            shadow_dir.mkdir(parents=True)
            (shadow_dir / "summary.json").write_text(
                json.dumps(
                    {
                        "run_id": "preflight",
                        "created_at": "2026-07-04T00:00:00",
                        "scenario_count": 2,
                        "target_count": 12,
                        "applied_to_controller": False,
                        "advisory_jsonl": str(shadow_dir / "advisory.jsonl"),
                    }
                ),
                encoding="utf-8",
            )
            (shadow_dir / "advisory.jsonl").write_text("{}", encoding="utf-8")
            sweep_dir = root / "sweeps" / "guard"
            sweep_dir.mkdir(parents=True)
            (sweep_dir / "collection_manifest.json").write_text(
                json.dumps(
                    {
                        "created_at": "2026-07-04T00:01:00",
                        "status": "telemetry_unavailable",
                        "selected_count": 1,
                        "probe": {"stage": "timeout", "packet_count": 0},
                        "applied_neural_pid_to_controller": False,
                    }
                ),
                encoding="utf-8",
            )

            status = build_status(dataset, queue_summary, next_batch, root / "shadow", root / "sweeps")
            markdown = render_markdown(status)

            self.assertEqual(status["current_label_count"], 3)
            self.assertEqual(status["needed_for_min"], 2)
            self.assertEqual(status["next_batch_count"], 2)
            self.assertEqual(status["latest_shadow_run"]["run_id"], "preflight")
            self.assertEqual(status["latest_collection_manifest"]["status"], "telemetry_unavailable")
            self.assertFalse(status["latest_collection_manifest"]["applied_neural_pid_to_controller"])
            self.assertEqual(status["next_collection_recommendation"]["kind"], "run_next_live_batch")
            self.assertEqual(status["next_collection_recommendation"]["next_start"], 0)
            self.assertIn("--start 0", status["next_live_command"])
            self.assertIn("--wait-for-telemetry", status["next_live_command"])
            self.assertIn("Neural-PID v1 Collection Status", markdown)

            completed_dir = root / "sweeps" / "completed_live"
            completed_dir.mkdir()
            (completed_dir / "profile_results.json").write_text("[]", encoding="utf-8")
            (completed_dir / "collection_manifest.json").write_text(
                json.dumps(
                    {
                        "created_at": "2026-07-04T00:02:00",
                        "status": "completed",
                        "dry_run": False,
                        "start": 0,
                        "limit": 1,
                        "selected_count": 1,
                        "profile_results": str(completed_dir / "profile_results.json"),
                        "applied_neural_pid_to_controller": False,
                    }
                ),
                encoding="utf-8",
            )

            status_after_live = build_status(dataset, queue_summary, next_batch, root / "shadow", root / "sweeps")

            self.assertEqual(status_after_live["next_collection_recommendation"]["kind"], "run_next_live_batch")
            self.assertEqual(status_after_live["next_collection_recommendation"]["next_start"], 0)

            (completed_dir / "profile_results.json").write_text(
                json.dumps(
                    [
                        {
                            "scenario": {"name": "queued_stabilizer"},
                            "best_quality_accepted": True,
                            "candidate_results": [{"score": {"accepted": True}}],
                        }
                    ]
                ),
                encoding="utf-8",
            )
            status_after_accepted_live = build_status(
                dataset,
                queue_summary,
                next_batch,
                root / "shadow",
                root / "sweeps",
            )
            self.assertEqual(
                status_after_accepted_live["next_collection_recommendation"]["kind"],
                "refresh_after_completed_live_batch",
            )
            self.assertEqual(status_after_accepted_live["next_collection_recommendation"]["pending_refresh_indices"], [0])
            self.assertEqual(
                status_after_accepted_live["next_collection_recommendation"]["pending_refresh_scenarios"],
                ["queued_stabilizer"],
            )
            self.assertEqual(
                status_after_accepted_live["next_live_command"],
                "python .\\scripts\\refresh_neural_pid_v1_artifacts.py",
            )
            refresh_manifest = root / "plan" / "last_refresh.json"
            refresh_manifest.parent.mkdir(parents=True, exist_ok=True)
            refresh_manifest.write_text(json.dumps({"created_at": "2026-07-04T00:03:00"}), encoding="utf-8")
            status_after_refresh = build_status(
                dataset,
                queue_summary,
                next_batch,
                root / "shadow",
                root / "sweeps",
                refresh_manifest_path=refresh_manifest,
            )
            self.assertEqual(status_after_refresh["next_collection_recommendation"]["kind"], "run_next_live_batch")
            self.assertEqual(status_after_refresh["next_collection_recommendation"]["next_start"], 1)

    def test_collection_status_counts_legacy_sensor_bias_noise_as_both_focus_faults(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            legacy_sensor_row = _row(0)
            legacy_sensor_row["conditions"]["faults_enabled"] = ["sensor_bias", "sensor_noise"]
            legacy_sensor_row["conditions"]["fault_category"] = "sensor_bias_noise"
            dataset.write_text(json.dumps(legacy_sensor_row) + "\n", encoding="utf-8")
            queue_summary = root / "summary.json"
            queue_summary.write_text(json.dumps({"target_min_labels": 5, "target_max_labels": 7}), encoding="utf-8")
            next_batch = root / "next_batch.json"
            next_batch.write_text(
                json.dumps(
                    [
                        {
                            "name": "queued_legacy_sensor",
                            "fault_category": "sensor_bias_noise",
                        }
                    ]
                ),
                encoding="utf-8",
            )

            status = build_status(dataset, queue_summary, next_batch, root / "shadow", root / "sweeps")

            self.assertEqual(status["focus_fault_counts"]["sensor_bias"], 1)
            self.assertEqual(status["focus_fault_counts"]["sensor_noise"], 1)
            self.assertEqual(status["next_batch_focus_fault_counts"]["sensor_bias"], 1)
            self.assertEqual(status["next_batch_focus_fault_counts"]["sensor_noise"], 1)

    def test_collection_status_marks_old_running_manifest_as_stale_without_rewriting_original_status(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = root / "dataset.jsonl"
            dataset.write_text("", encoding="utf-8")
            queue_summary = root / "summary.json"
            queue_summary.write_text(json.dumps({"target_min_labels": 5, "target_max_labels": 7}), encoding="utf-8")
            next_batch = root / "next_batch.json"
            next_batch.write_text("[]", encoding="utf-8")
            sweep_dir = root / "sweeps" / "stale_batch"
            sweep_dir.mkdir(parents=True)
            (sweep_dir / "collection_manifest.json").write_text(
                json.dumps(
                    {
                        "created_at": "2026-07-04T00:00:00",
                        "status": "running",
                        "dry_run": False,
                        "profile_results": str(sweep_dir / "profile_results.json"),
                        "applied_neural_pid_to_controller": False,
                    }
                ),
                encoding="utf-8",
            )

            status = build_status(
                dataset,
                queue_summary,
                next_batch,
                root / "shadow",
                root / "sweeps",
                stale_running_after_s=1.0,
            )
            markdown = render_markdown(status)

            latest = status["latest_collection_manifest"]
            self.assertEqual(latest["status"], "running")
            self.assertEqual(latest["effective_status"], "stale_running")
            self.assertTrue(latest["stale_running"])
            self.assertEqual(status["stale_running_count"], 1)
            self.assertIn("Latest effective status: `stale_running`", markdown)

    def test_refresh_artifacts_dry_run_does_not_write_manifest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset_dir = root / "dataset"
            dataset_dir.mkdir()
            dataset = dataset_dir / "best_pid_corrections_dataset.jsonl"
            dataset.write_text(
                "\n".join(json.dumps(row) for row in [_row(0), _row(1), _row(2), _row(3)]) + "\n",
                encoding="utf-8",
            )
            (dataset_dir / "summary.json").write_text(
                json.dumps({"row_count": 4, "total_live_profile_result_rows_seen": 8}),
                encoding="utf-8",
            )
            plan_dir = root / "plan"
            plan_dir.mkdir()
            (plan_dir / "summary.json").write_text(
                json.dumps({"target_min_labels": 5, "target_max_labels": 7}),
                encoding="utf-8",
            )
            (plan_dir / "next_batch_scenarios.json").write_text("[]", encoding="utf-8")
            scenarios = root / "scenarios.json"
            scenarios.write_text("[]", encoding="utf-8")
            args = Namespace(
                sweeps_dir=str(root / "sweeps"),
                dataset_dir=str(dataset_dir),
                dataset=str(dataset),
                reference_baseline=str(root / "baseline.json"),
                scenarios=str(scenarios),
                collection_plan_dir=str(plan_dir),
                target_keys=str(root / "target_keys.json"),
                model_dir=str(root / "model"),
                status_json=str(plan_dir / "status.json"),
                status_md=str(plan_dir / "status.md"),
                manifest=str(plan_dir / "last_refresh.json"),
                target_min_labels=5,
                target_max_labels=7,
                alpha=100.0,
                force_train=False,
                dry_run=True,
            )

            result = refresh(args)

            self.assertEqual(result["mode"], "dry_run")
            self.assertEqual(result["current_dataset_summary"]["row_count"], 4)
            self.assertEqual(result["current_status"]["current_label_count"], 4)
            self.assertFalse((plan_dir / "last_refresh.json").exists())

    def test_repair_backlog_tracks_orphan_rejected_quality_reports(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = (
                root
                / "sweeps"
                / "interrupted_batch"
                / "runs"
                / "pid_loc_invalid"
                / "0001_xppython_06r_quality_v1_holdout_unseen_0003"
            )
            run_dir.mkdir(parents=True)
            (run_dir / "quality_report.json").write_text(
                json.dumps(
                    [
                        {
                            "name": "xppython_06r_quality_v1_holdout_unseen_0003",
                            "accepted": False,
                            "flags": [
                                "threshold_not_in_acceptance_window",
                                "threshold_lateral_deviation_out_of_window",
                            ],
                            "warnings": ["early_vertical_drop"],
                            "threshold_violations": ["threshold_lateral_deviation_out_of_window"],
                        }
                    ]
                ),
                encoding="utf-8",
            )

            backlog = update_repair_backlog(root / "sweeps", root / "backlog.json")

            self.assertEqual(backlog["quality_reports_seen"], 1)
            self.assertEqual(backlog["scenario_count"], 1)
            scenario = backlog["scenarios"][0]
            self.assertEqual(scenario["scenario_name"], "xppython_06r_quality_v1_holdout_unseen_0003")
            self.assertEqual(scenario["last_best_profile"], "pid_loc_invalid")
            self.assertEqual(scenario["history"][0]["selection_policy"], "quality_report_rejected")
            self.assertIn(
                "threshold:threshold_lateral_deviation_out_of_window",
                scenario["history"][0]["reasons"],
            )


if __name__ == "__main__":
    unittest.main()
