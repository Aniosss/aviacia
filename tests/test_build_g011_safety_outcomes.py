from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.build_g011_safety_outcomes import build_safety_outcomes
from tests.test_build_g006_measured_labels import _record


class BuildSafetyOutcomeTests(unittest.TestCase):
    def test_emits_verified_three_replica_gear_outcome_without_gain_label(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(
                json.dumps(
                    [
                        {
                            "reply": {
                                "ok": True,
                                "enabled": ["gear_misconfig"],
                                "runtime": {
                                    "gear_down_command_blocked": True,
                                    "gear_handle_down": False,
                                    "gear_deploy_ratio_max": 0.0,
                                },
                            }
                        }
                    ]
                ),
                encoding="utf-8",
            )
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "gear", "random_seed": 1, "dataset_split": "train", "supervision_role": "shield_safety_only", "gear_down": False, "faults": {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"}}]), encoding="utf-8")
            sweep = root / "sweep"
            sweep.mkdir()
            replicas = [
                {
                    "telemetry_jsonl": str(telemetry),
                    "fault_runtime_status_samples_path": str(samples),
                    "collect_stage": "unsafe_abort",
                    "unsafe_reason": "controller_abort:gear_misconfig",
                    "midcourse_reject_snapshot": {"phase": "ABORT"},
                    "touchdown_snapshot": None,
                    "touchdown_control_release": None,
                    "touchdown_bounce_detected": False,
                    "fault_activation_mode": "pre_spawn_required_gear_misconfig",
                }
                for _ in range(3)
            ]
            result = {
                "scenario": {"name": "gear", "random_seed": 1},
                "candidate_results": [{"profile": "frozen_identity", "replicas": replicas}],
            }
            (sweep / "profile_results.json").write_text(json.dumps([result]), encoding="utf-8")
            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")
            row = json.loads((root / "outcomes.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(1, summary["measured_safety_outcome_count"])
            self.assertTrue(row["provenance"]["excluded_from_pid_k_regression"])
            self.assertEqual("shield_safety_only", row["supervision_role"])
            self.assertEqual("controller_abort:gear_misconfig", row["acceptance"]["shield_response"])

    def test_accepts_g011_frozen_identity_profile_alias(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["gear_misconfig"], "runtime": {"gear_down_command_blocked": True, "gear_handle_down": False, "gear_deploy_ratio_max": 0.0}}}]), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "gear", "random_seed": 1, "dataset_split": "validation", "supervision_role": "shield_safety_only", "gear_down": False, "faults": {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"}}]), encoding="utf-8")
            replicas = [{"telemetry_jsonl": str(telemetry), "fault_runtime_status_samples_path": str(samples), "collect_stage": "unsafe_abort", "unsafe_reason": "controller_abort:gear_misconfig", "midcourse_reject_snapshot": {"phase": "ABORT"}, "touchdown_snapshot": None, "touchdown_control_release": None, "touchdown_bounce_detected": False, "fault_activation_mode": "pre_spawn_required_gear_misconfig"} for _ in range(3)]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([{"scenario": {"name": "gear", "random_seed": 1}, "candidate_results": [{"profile": "baseline_frozen_identity", "replicas": replicas}]}]), encoding="utf-8")

            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")

            self.assertEqual(1, summary["measured_safety_outcome_count"])

    def test_accepts_immutable_severe_engine_profile_for_safe_abort_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(
                json.dumps(
                    [{
                        "reply": {
                            "ok": True,
                            "enabled": ["engine_fail_left"],
                            "runtime": {"throttle_command_norm": [0.0, 0.35]},
                        }
                    }]
                ),
                encoding="utf-8",
            )
            catalog = root / "all.json"
            catalog.write_text(
                json.dumps(
                    [{
                        "name": "engine",
                        "random_seed": 1,
                        "dataset_split": "validation",
                        "supervision_role": "shield_safety_only",
                        "expected_controller_response": "abort_or_safe_degrade",
                        "faults": {"enabled": ["engine_fail_left"]},
                    }]
                ),
                encoding="utf-8",
            )
            replicas = [
                {
                    "telemetry_jsonl": str(telemetry),
                    "fault_runtime_status_samples_path": str(samples),
                    "collect_stage": "unsafe_abort",
                    "unsafe_reason": "controller_abort:unstable_lateral_deviation",
                    "midcourse_reject_snapshot": {
                        "phase": "ABORT",
                        "radio_altitude_m": 250.0,
                        "distance_to_threshold_m": 5000.0,
                        "weight_on_wheels": False,
                    },
                    "touchdown_snapshot": None,
                    "touchdown_control_release": None,
                    "touchdown_bounce_detected": False,
                }
                for _ in range(3)
            ]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [{
                        "scenario": {"name": "engine", "random_seed": 1},
                        "candidate_results": [{
                            "profile": "engine_asymmetry_severe_k04_smooth_guard_v1",
                            "replicas": replicas,
                        }],
                    }]
                ),
                encoding="utf-8",
            )

            summary = build_safety_outcomes(
                sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json"
            )

            self.assertEqual(1, summary["measured_safety_outcome_count"])

    def test_emits_three_safe_stabilizer_aborts_without_pid_label(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(
                json.dumps(
                    [
                        {
                            "reply": {
                                "ok": True,
                                "enabled": ["stabilizer_jam"],
                                "runtime": {"faulted_pitch_command_deg": -0.62},
                            }
                        }
                    ]
                ),
                encoding="utf-8",
            )
            catalog = root / "all.json"
            catalog.write_text(
                json.dumps(
                    [
                        {
                            "name": "stabilizer",
                            "random_seed": 1,
                            "dataset_split": "validation",
                            "supervision_role": "shield_safety_only",
                            "expected_controller_response": "abort_or_safe_degrade",
                            "faults": {"enabled": ["stabilizer_jam"], "stabilizer_jam_position_deg": -0.62},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            replicas = [
                {
                    "telemetry_jsonl": str(telemetry),
                    "fault_runtime_status_samples_path": str(samples),
                    "collect_stage": "unsafe_abort",
                    "unsafe_reason": "controller_abort:unstable_glidepath_error",
                    "midcourse_reject_snapshot": {
                        "phase": "ABORT",
                        "radio_altitude_m": 291.5,
                        "distance_to_threshold_m": 5026.7,
                        "weight_on_wheels": False,
                    },
                    "touchdown_snapshot": None,
                    "touchdown_control_release": None,
                    "touchdown_bounce_detected": False,
                    "fault_activation_mode": "deferred_until_post_spawn",
                }
                for _ in range(3)
            ]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [
                        {
                            "scenario": {"name": "stabilizer", "random_seed": 1},
                            "candidate_results": [{"profile": "baseline_frozen_identity", "replicas": replicas}],
                        }
                    ]
                ),
                encoding="utf-8",
            )

            summary = build_safety_outcomes(
                sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json"
            )

            row = json.loads((root / "outcomes.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(1, summary["measured_safety_outcome_count"])
            self.assertEqual("three_safe_aborts", row["acceptance"]["shield_response"])
            self.assertTrue(row["provenance"]["excluded_from_pid_k_regression"])

    def test_rejects_safety_outcome_without_three_replica_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "gear", "random_seed": 1, "dataset_split": "train", "supervision_role": "shield_safety_only", "gear_down": False, "faults": {"enabled": ["gear_misconfig"]}}]), encoding="utf-8")
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([{"scenario": {"name": "gear", "random_seed": 1}, "candidate_results": [{"profile": "frozen_identity", "quality": {"strict_tz_accepted": True, "selection_accepted": True}, "replica_summary": {"completed": 1, "accepted": 1, "required_accepted": 1}}]}]), encoding="utf-8")
            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")
            self.assertEqual([{"scenario": "gear", "reason": "gear_shield_three_replica_gate_failed"}], summary["rejected"])

    def test_rejects_gear_fault_that_started_with_gear_down(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "gear", "random_seed": 1, "dataset_split": "train", "supervision_role": "shield_safety_only", "gear_down": True, "faults": {"enabled": ["gear_misconfig"]}}]), encoding="utf-8")
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([{"scenario": {"name": "gear", "random_seed": 1}, "candidate_results": []}]), encoding="utf-8")
            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")
            self.assertEqual([{"scenario": "gear", "reason": "gear_fault_started_with_gear_down"}], summary["rejected"])

    def test_emits_three_nose_gear_first_touchdown_receipts_without_rollout_scoring(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["nose_gear_jam"], "runtime": {}}}]), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "nose", "random_seed": 1, "dataset_split": "train", "supervision_role": "rollout_safety_only", "faults": {"enabled": ["nose_gear_jam"]}}]), encoding="utf-8")
            replicas = [{
                "telemetry_jsonl": str(telemetry), "fault_runtime_status_samples_path": str(samples),
                "collect_ok": True, "collect_stage": "complete", "touchdown_snapshot": {"phase": "ROLLOUT"},
                "touchdown_control_release": {"ok": True}, "touchdown_bounce_detected": False,
                "touchdown_rollout_support_status": {"ok": True, "enabled": ["nose_gear_jam"], "runtime": {"nose_gear_override_active": True, "nose_gear_command_deg": 4.0}},
            } for _ in range(3)]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([{"scenario": {"name": "nose", "random_seed": 1}, "candidate_results": [{"profile": "baseline_frozen_identity", "replicas": replicas}]}]), encoding="utf-8")

            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")

            row = json.loads((root / "outcomes.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(1, summary["measured_safety_outcome_count"])
            self.assertEqual("rollout_safety_only", row["supervision_role"])
            self.assertFalse(row["acceptance"]["rollout_scored"])

    def test_rejects_reverse_receipt_without_deployed_faulted_reverser(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["reverse_left_fault"], "runtime": {}}}]), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "reverse", "random_seed": 1, "dataset_split": "train", "supervision_role": "rollout_safety_only", "faults": {"enabled": ["reverse_left_fault"]}}]), encoding="utf-8")
            replicas = [{
                "telemetry_jsonl": str(telemetry), "fault_runtime_status_samples_path": str(samples),
                "collect_ok": True, "collect_stage": "complete", "touchdown_snapshot": {"phase": "ROLLOUT"},
                "touchdown_control_release": {"ok": True}, "touchdown_bounce_detected": False,
                "touchdown_rollout_support_status": {"ok": True, "enabled": ["reverse_left_fault"], "runtime": {"reverse_command_ratio": [0.0, -0.8]}},
            } for _ in range(3)]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([{"scenario": {"name": "reverse", "random_seed": 1}, "candidate_results": [{"profile": "baseline_frozen_identity", "replicas": replicas}]}]), encoding="utf-8")

            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")

            self.assertEqual(0, summary["measured_safety_outcome_count"])
            self.assertEqual([{"scenario": "reverse", "reason": "rollout_safety_three_receipt_gate_failed"}], summary["rejected"])

    def test_rejects_reverse_receipt_when_faulted_and_healthy_sides_match(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["reverse_left_fault"], "runtime": {}}}]), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "reverse", "random_seed": 1, "dataset_split": "train", "supervision_role": "rollout_safety_only", "faults": {"enabled": ["reverse_left_fault"], "reverse_scale": 0.75}}]), encoding="utf-8")
            replicas = [{
                "telemetry_jsonl": str(telemetry), "fault_runtime_status_samples_path": str(samples),
                "collect_ok": True, "collect_stage": "complete", "touchdown_snapshot": {"phase": "ROLLOUT"},
                "touchdown_control_release": {"ok": True}, "touchdown_bounce_detected": False,
                "touchdown_rollout_support_status": {"ok": True, "enabled": ["reverse_left_fault"], "runtime": {"reverse_command_ratio": [-0.45, -0.45]}},
            } for _ in range(3)]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([{"scenario": {"name": "reverse", "random_seed": 1}, "candidate_results": [{"profile": "baseline_frozen_identity", "replicas": replicas}]}]), encoding="utf-8")

            summary = build_safety_outcomes(sweep_dirs=[sweep], scenario_catalog=catalog, out_jsonl=root / "outcomes.jsonl", summary_path=root / "summary.json")

            self.assertEqual(0, summary["measured_safety_outcome_count"])
            self.assertEqual([{"scenario": "reverse", "reason": "rollout_safety_three_receipt_gate_failed"}], summary["rejected"])


if __name__ == "__main__":
    unittest.main()
