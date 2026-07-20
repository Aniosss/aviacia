from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from scripts.build_g006_measured_labels import build_labels
from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector


class BuildG006MeasuredLabelsTests(unittest.TestCase):
    def test_requires_strict_measured_candidate_and_emits_complete_label(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "candidate.json"
            config.write_text(json.dumps({"pid": {"speed": {"kp": 0.025}}}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            gains = AdaptiveGainVector.identity().as_dict()
            manifest = root / "candidates.json"
            manifest.write_text(
                json.dumps(
                    {
                        "selection_contract": {"require_strict_tz": True},
                        "candidates": [{"candidate_id": "frozen_identity", "gain_vector": gains, "config_sha256": _sha(config)}],
                    }
                ),
                encoding="utf-8",
            )
            sweep = root / "sweep"
            sweep.mkdir()
            result = _result(config, telemetry, strict=True)
            rejected = _result(config, telemetry, strict=False)
            rejected["scenario"]["name"] = "rejected"
            (sweep / "profile_results.json").write_text(json.dumps([result, rejected]), encoding="utf-8")

            summary = build_labels(
                sweep_dirs=[sweep],
                candidate_manifest=manifest,
                scenario_catalog=None,
                out_jsonl=root / "labels.jsonl",
                summary_path=root / "summary.json",
            )
            rows = [json.loads(item) for item in (root / "labels.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual(summary["measured_label_count"], 1)
            self.assertEqual(summary["rejected_count"], 1)
            self.assertEqual(rows[0]["best_gain_vector"], gains)
            self.assertTrue(rows[0]["acceptance"]["strict_tz_accepted"])
            self.assertFalse(rows[0]["provenance"]["observer_uses_true_fault_labels"])

    def test_catalog_restores_dataset_only_split_and_fault_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "candidate.json"
            config.write_text(json.dumps({"pid": {"speed": {"kp": 0.025}}}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            gains = AdaptiveGainVector.identity().as_dict()
            manifest = root / "candidates.json"
            manifest.write_text(
                json.dumps(
                    {
                        "selection_contract": {"require_strict_tz": True},
                        "candidates": [{"candidate_id": "frozen_identity", "gain_vector": gains, "config_sha256": _sha(config)}],
                    }
                ),
                encoding="utf-8",
            )
            catalog = root / "all.json"
            catalog.write_text(
                json.dumps(
                    [
                        {
                            "name": "accepted",
                            "random_seed": 1,
                            "dataset_split": "validation",
                            "fault_category": "engine_asymmetry",
                            "faults": {"enabled": ["engine"]},
                        }
                    ]
                ),
                encoding="utf-8",
            )
            sweep = root / "sweep"
            sweep.mkdir()
            runtime_samples = root / "fault_runtime_status_samples.json"
            runtime_samples.write_text(
                json.dumps([{"reply": {"ok": True, "enabled": ["engine"], "runtime": {}}}]),
                encoding="utf-8",
            )
            result = _result(config, telemetry, strict=True)
            result["scenario"].pop("dataset_split")
            result["scenario"]["faults"] = {"enabled": []}
            result["candidate_results"][0]["fault_runtime_status_samples_path"] = str(runtime_samples)
            (sweep / "profile_results.json").write_text(json.dumps([result]), encoding="utf-8")

            build_labels(
                sweep_dirs=[sweep],
                candidate_manifest=manifest,
                scenario_catalog=catalog,
                out_jsonl=root / "labels.jsonl",
                summary_path=root / "summary.json",
            )

            row = json.loads((root / "labels.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(row["dataset_split"], "validation")
            self.assertEqual(row["fault_groups"], ["engine"])
            self.assertEqual(row["conditions"]["fault_category"], "engine_asymmetry")
            self.assertEqual(row["provenance"]["scenario_catalog_sha256"], _sha(catalog))

    def test_rejects_rollout_fault_without_actual_actuator_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "candidate.json"
            config.write_text(json.dumps({"pid": {"speed": {"kp": 0.025}}}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            gains = AdaptiveGainVector.identity().as_dict()
            manifest = root / "candidates.json"
            manifest.write_text(json.dumps({"selection_contract": {"require_strict_tz": True}, "candidates": [{"candidate_id": "frozen_identity", "gain_vector": gains, "config_sha256": _sha(config)}]}), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "accepted", "random_seed": 1, "dataset_split": "train", "faults": {"enabled": ["reverse_right_fault"]}}]), encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["reverse_right_fault"], "runtime": {"reverse_command_ratio": [0.0, 0.0]}}}]), encoding="utf-8")
            sweep = root / "sweep"
            sweep.mkdir()
            result = _result(config, telemetry, strict=True)
            result["candidate_results"][0]["fault_runtime_status_samples_path"] = str(samples)
            (sweep / "profile_results.json").write_text(json.dumps([result]), encoding="utf-8")

            summary = build_labels(sweep_dirs=[sweep], candidate_manifest=manifest, scenario_catalog=catalog, out_jsonl=root / "labels.jsonl", summary_path=root / "summary.json")

            self.assertEqual(summary["measured_label_count"], 0)
            self.assertEqual(summary["rejected"], [{"scenario": "accepted", "reason": "right_reverse_not_deployed"}])

    def test_rejects_engine_failure_without_asymmetric_throttle_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "candidate.json"
            config.write_text(json.dumps({"pid": {"speed": {"kp": 0.025}}}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            gains = AdaptiveGainVector.identity().as_dict()
            manifest = root / "candidates.json"
            manifest.write_text(json.dumps({"selection_contract": {"require_strict_tz": True}, "candidates": [{"candidate_id": "frozen_identity", "gain_vector": gains, "config_sha256": _sha(config)}]}), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "accepted", "random_seed": 1, "dataset_split": "train", "faults": {"enabled": ["engine_fail_left"]}}]), encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["engine_fail_left"], "runtime": {"throttle_command_norm": [0.0, 0.0]}}}]), encoding="utf-8")
            sweep = root / "sweep"
            sweep.mkdir()
            result = _result(config, telemetry, strict=True)
            result["candidate_results"][0]["fault_runtime_status_samples_path"] = str(samples)
            (sweep / "profile_results.json").write_text(json.dumps([result]), encoding="utf-8")

            summary = build_labels(sweep_dirs=[sweep], candidate_manifest=manifest, scenario_catalog=catalog, out_jsonl=root / "labels.jsonl", summary_path=root / "summary.json")

            self.assertEqual(summary["measured_label_count"], 0)
            self.assertEqual(summary["rejected"], [{"scenario": "accepted", "reason": "left_engine_failure_not_observed"}])

    def test_excludes_explicit_shield_safety_outcome_from_pid_labels(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "candidate.json"
            config.write_text(json.dumps({"pid": {"speed": {"kp": 0.025}}}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            gains = AdaptiveGainVector.identity().as_dict()
            manifest = root / "candidates.json"
            manifest.write_text(json.dumps({"selection_contract": {"require_strict_tz": True}, "candidates": [{"candidate_id": "frozen_identity", "gain_vector": gains, "config_sha256": _sha(config)}]}), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(json.dumps([{"name": "accepted", "random_seed": 1, "dataset_split": "train", "supervision_role": "shield_safety_only", "faults": {"enabled": []}}]), encoding="utf-8")
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(json.dumps([_result(config, telemetry, strict=True)]), encoding="utf-8")

            summary = build_labels(sweep_dirs=[sweep], candidate_manifest=manifest, scenario_catalog=catalog, out_jsonl=root / "labels.jsonl", summary_path=root / "summary.json", label_namespace="g011")

            self.assertEqual(summary["measured_label_count"], 0)
            self.assertEqual(summary["label_namespace"], "g011")
            self.assertEqual(summary["rejected"], [{"scenario": "accepted", "reason": "safety_outcome_not_pid_label"}])

    def test_promoted_ils_candidate_requires_reference_agreement(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "candidate.json"
            config.write_text(json.dumps({"pid": {"speed": {"kp": 0.025}}}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            gains = AdaptiveGainVector.identity().as_dict()
            manifest = root / "promoted.json"
            manifest.write_text(
                json.dumps(
                    {
                        "selection_contract": {"require_strict_tz": True},
                        "candidates": [
                            {
                                "candidate_id": "frozen_identity",
                                "gain_vector": gains,
                                "config_sha256": _sha(config),
                                "requires_reference_agreement": True,
                            }
                        ],
                    }
                ),
                encoding="utf-8",
            )
            sweep = root / "sweep"
            sweep.mkdir()
            failed = _result(config, telemetry, strict=True)
            (sweep / "profile_results.json").write_text(json.dumps([failed]), encoding="utf-8")

            summary = build_labels(
                sweep_dirs=[sweep],
                candidate_manifest=manifest,
                scenario_catalog=None,
                out_jsonl=root / "labels.jsonl",
                summary_path=root / "summary.json",
            )

            self.assertEqual(summary["measured_label_count"], 0)
            self.assertEqual(summary["rejected"], [{"scenario": "accepted", "reason": "reference_agreement_gate_failed"}])

            accepted = _result(config, telemetry, strict=True)
            accepted["candidate_results"][0]["reference_agreement"] = {"diagnosis": "reference_agreement_ok"}
            (sweep / "profile_results.json").write_text(json.dumps([accepted]), encoding="utf-8")
            summary = build_labels(
                sweep_dirs=[sweep],
                candidate_manifest=manifest,
                scenario_catalog=None,
                out_jsonl=root / "labels.jsonl",
                summary_path=root / "summary.json",
            )
            self.assertEqual(summary["measured_label_count"], 1)

    def test_preserves_actual_config_but_groups_shared_envelope_by_pid_family(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "operational_flare_k04.json"
            config.write_text(json.dumps({"flare_radio_altitude_m": 26.0}), encoding="utf-8")
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            base_pid_family_sha = "a" * 64
            manifest = root / "candidates.json"
            manifest.write_text(
                json.dumps(
                    {
                        "selection_contract": {"require_strict_tz": True},
                        "candidates": [{
                            "candidate_id": "bounded_k_04",
                            "gain_vector": AdaptiveGainVector.identity().as_dict(),
                            "config_sha256": _sha(config),
                            "source_config_sha256": base_pid_family_sha,
                        }],
                    }
                ),
                encoding="utf-8",
            )
            sweep = root / "sweep"
            sweep.mkdir()
            result = _result(config, telemetry, strict=True)
            result["best_profile"] = "bounded_k_04"
            result["candidate_results"][0]["profile"] = "bounded_k_04"
            (sweep / "profile_results.json").write_text(json.dumps([result]), encoding="utf-8")

            build_labels(
                sweep_dirs=[sweep],
                candidate_manifest=manifest,
                scenario_catalog=None,
                out_jsonl=root / "labels.jsonl",
                summary_path=root / "summary.json",
            )

            row = json.loads((root / "labels.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(row["controller_config_sha256"], _sha(config))
            self.assertEqual(row["source_config_sha256"], base_pid_family_sha)
            self.assertEqual(row["provenance"]["pid_family_config_sha256"], base_pid_family_sha)


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _result(config: Path, telemetry: Path, *, strict: bool) -> dict:
    quality = {"strict_tz_accepted": strict, "selection_accepted": strict, "accepted": strict}
    return {
        "scenario": {"name": "accepted", "random_seed": 1, "dataset_split": "train", "faults": {"enabled": []}},
        "best_profile": "frozen_identity",
        "best_quality_accepted": strict,
        "usable_for_supervised_training": strict,
        "candidate_results": [
            {
                "profile": "frozen_identity",
                "config": str(config),
                "telemetry_jsonl": str(telemetry),
                "quality": quality,
                "score": {"score": 1.0},
                "neural_pid_objective": {"total_loss": 1.0},
            }
        ],
    }


def _record(index: int) -> dict:
    return {
        "seq": index,
        "state": {"distance_to_threshold_m": 5000.0, "lateral_deviation_m": 1.0, "ias_mps": 72.0, "vertical_speed_mps": -3.0, "roll_deg": 0.1},
        "errors": {"heading_deg": 0.2, "geometric_error_m": 1.0, "real_geometric_error_m": 1.0},
        "command": {"roll_cmd_deg": 2.1, "throttle_norm": 0.2, "speedbrake_cmd_ratio": 0.0},
    }


if __name__ == "__main__":
    unittest.main()
