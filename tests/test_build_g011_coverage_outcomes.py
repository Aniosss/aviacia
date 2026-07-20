from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.build_g011_coverage_outcomes import build_coverage_outcomes
from tests.test_build_g006_measured_labels import _record


class BuildCoverageOutcomeTests(unittest.TestCase):
    def test_emits_strict_frozen_validation_outcome_without_pid_label(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            telemetry = root / "telemetry.jsonl"
            telemetry.write_text("\n".join(json.dumps(_record(index)) for index in range(25)) + "\n", encoding="utf-8")
            samples = root / "fault_runtime_status_samples.json"
            samples.write_text(json.dumps([{"reply": {"ok": True, "enabled": ["engine_asymmetry"], "runtime": {}}}]), encoding="utf-8")
            catalog = root / "all.json"
            catalog.write_text(
                json.dumps(
                    [{
                        "name": "validation_engine",
                        "random_seed": 1,
                        "dataset_split": "validation",
                        "supervision_role": "pid_correction",
                        "faults": {"enabled": ["engine_asymmetry"]},
                    }]
                ),
                encoding="utf-8",
            )
            profiles = root / "profiles.json"
            profiles.write_text(
                json.dumps(
                    {
                        "selection_contract": {"coverage_only": True},
                        "profiles": [{"name": "frozen_engine", "diagnostic_only": True, "library_status": "frozen"}],
                    }
                ),
                encoding="utf-8",
            )
            replicas = [
                {
                    "telemetry_jsonl": str(telemetry),
                    "fault_runtime_status_samples_path": str(samples),
                    "reference_agreement": {"diagnosis": "reference_agreement_ok"},
                }
                for _ in range(3)
            ]
            sweep = root / "sweep"
            sweep.mkdir()
            (sweep / "profile_results.json").write_text(
                json.dumps(
                    [{
                        "scenario": {"name": "validation_engine", "random_seed": 1},
                        "best_profile": "frozen_engine",
                        "best_quality_accepted": True,
                        "usable_for_supervised_training": False,
                        "candidate_results": [{
                            "profile": "frozen_engine",
                            "quality": {"strict_tz_accepted": True, "selection_accepted": True},
                            "replica_summary": {"completed": 3, "accepted": 3, "required_accepted": 3},
                            "replicas": replicas,
                        }],
                    }]
                ),
                encoding="utf-8",
            )

            summary = build_coverage_outcomes(
                sweep_dirs=[sweep],
                scenario_catalog=catalog,
                coverage_profiles=profiles,
                out_jsonl=root / "outcomes.jsonl",
                summary_path=root / "summary.json",
            )

            row = json.loads((root / "outcomes.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(1, summary["measured_coverage_outcome_count"])
            self.assertTrue(row["provenance"]["excluded_from_pid_k_regression"])
            self.assertEqual("frozen_profile_coverage_only", row["supervision_role"])
