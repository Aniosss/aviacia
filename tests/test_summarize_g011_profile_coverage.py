from __future__ import annotations

import json
import hashlib
import tempfile
import unittest
from pathlib import Path

from scripts.summarize_g011_profile_coverage import scan_attempts, summarize


SUITE = [
    {"name": "calm", "library_profile": "baseline", "fault_category": "nominal", "fault_variant": "nominal", "coverage_condition": "calm_nominal"},
    {"name": "crosswind", "library_profile": "baseline", "fault_category": "nominal", "fault_variant": "nominal", "coverage_condition": "left_crosswind_gust"},
]


def write_run(
    root: Path,
    name: str,
    scenario: str,
    *,
    accepted: bool,
    replicas: int,
    restored: bool = True,
    reference_diagnosis: str | None = None,
) -> None:
    run = root / name
    sweep = run / "sweep"
    sweep.mkdir(parents=True)
    payload = {
        "scenario": {"name": scenario},
        "best_profile": "baseline",
        "best_quality_accepted": accepted,
        "label_quality": "diagnostic_only" if accepted else "replica_policy_unsatisfied",
        "best_score": 12.0,
        "candidate_results": [{
            "profile": "baseline",
            "unsafe_reason": None if accepted else "controller_abort:unstable_lateral_deviation",
            "quality": {"replica_summary": {"accepted": replicas, "required_accepted": replicas}},
            "reference_agreement": (
                {"diagnosis": reference_diagnosis} if reference_diagnosis is not None else None
            ),
        }],
    }
    (sweep / "profile_results.json").write_text(json.dumps(payload), encoding="utf-8")
    (run / "strict_sweep_contract.json").write_text(json.dumps({"runtime_restore": {"ok": restored}}), encoding="utf-8")


class SummarizeG011ProfileCoverageTests(unittest.TestCase):
    def test_marks_verified_three_replica_gear_abort_as_shield_coverage(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            run = root / "g011_coverage_gear_confirmed"
            sweep = run / "sweep"
            sweep.mkdir(parents=True)
            replica = {
                "unsafe_reason": "controller_abort:gear_misconfig",
                "fault_activation_mode": "pre_spawn_required_gear_misconfig",
                "fault_runtime_status": {
                    "runtime": {
                        "gear_down_command_blocked": True,
                        "gear_handle_down": False,
                        "gear_deploy_ratio_max": 0.0,
                    }
                },
            }
            (sweep / "profile_results.json").write_text(
                json.dumps({
                    "scenario": {"name": "gear"},
                    "best_profile": "baseline",
                    "best_quality_accepted": False,
                    "candidate_results": [{"profile": "baseline", "replicas": [replica, replica, replica]}],
                }),
                encoding="utf-8",
            )
            (run / "strict_sweep_contract.json").write_text(
                json.dumps({"runtime_restore": {"ok": True}}), encoding="utf-8"
            )
            suite = [{
                "name": "gear",
                "library_profile": None,
                "fault_category": "gear_misconfig",
                "fault_variant": "block_down",
                "coverage_condition": "calm_nominal",
            }]
            summary = summarize(suite, scan_attempts(root))

        self.assertEqual(summary["counts"]["shield_confirmed_3x"], 1)
        self.assertTrue(summary["coverage_is_complete"])

    def test_one_verified_gear_abort_is_only_a_screen_pass(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            run = root / "g011_coverage_gear_screen"
            sweep = run / "sweep"
            sweep.mkdir(parents=True)
            candidate = {
                "profile": "baseline",
                "unsafe_reason": "controller_abort:gear_misconfig",
                "fault_activation_mode": "pre_spawn_required_gear_misconfig",
                "fault_runtime_status": {
                    "runtime": {
                        "gear_down_command_blocked": True,
                        "gear_handle_down": False,
                        "gear_deploy_ratio_max": 0.0,
                    }
                },
            }
            (sweep / "profile_results.json").write_text(
                json.dumps({"scenario": {"name": "gear"}, "candidate_results": [candidate]}),
                encoding="utf-8",
            )
            (run / "strict_sweep_contract.json").write_text(
                json.dumps({"runtime_restore": {"ok": True}}), encoding="utf-8"
            )
            suite = [{
                "name": "gear",
                "library_profile": None,
                "fault_category": "gear_misconfig",
                "fault_variant": "block_down",
                "coverage_condition": "calm_nominal",
            }]
            summary = summarize(suite, scan_attempts(root))

        self.assertEqual(summary["counts"]["shield_screen_passed"], 1)
        self.assertFalse(summary["coverage_is_complete"])

    def test_distinguishes_missing_screen_and_three_replica_confirmation(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_screen", "calm", accepted=True, replicas=1)
            summary = summarize(SUITE, scan_attempts(root))

        self.assertEqual(summary["counts"]["screen_passed"], 1)
        self.assertEqual(summary["counts"]["missing"], 1)
        self.assertFalse(summary["coverage_is_complete"])

    def test_rejects_runtime_restore_failure_even_when_flight_metrics_pass(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_bad_restore", "calm", accepted=True, replicas=3, restored=False)
            write_run(root, "g011_coverage_crosswind_confirmed", "crosswind", accepted=True, replicas=3)
            summary = summarize(SUITE, scan_attempts(root))

        self.assertEqual(summary["counts"]["invalid_runtime_restore"], 1)
        self.assertEqual(summary["counts"]["confirmed_3x"], 1)
        self.assertFalse(summary["coverage_is_complete"])

    def test_records_rejected_reason_without_treating_it_as_coverage(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_rejected", "calm", accepted=False, replicas=0)
            summary = summarize(SUITE, scan_attempts(root))

        row = next(row for row in summary["rows"] if row["name"] == "calm")
        self.assertEqual(row["status"], "rejected")
        self.assertEqual(row["latest_attempt"]["reason"], "controller_abort:unstable_lateral_deviation")
        profile = summary["profile_summaries"][0]
        self.assertEqual(profile["next_action"], "training_repair_required_no_validation_retest")
        self.assertTrue(profile["validation_outcomes_cannot_modify_pid"])

    def test_preserves_failure_reason_when_no_best_profile_is_selected(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_unselected", "calm", accepted=False, replicas=0)
            result_path = root / "g011_coverage_calm_unselected" / "sweep" / "profile_results.json"
            payload = json.loads(result_path.read_text(encoding="utf-8"))
            payload["best_profile"] = None
            payload["candidate_results"][0]["unsafe_reason"] = "vertical_oscillation"
            result_path.write_text(json.dumps(payload), encoding="utf-8")
            summary = summarize(SUITE, scan_attempts(root))

        row = next(row for row in summary["rows"] if row["name"] == "calm")
        self.assertEqual(row["latest_attempt"]["reason"], "vertical_oscillation")

    def test_preserves_strict_tz_signal_when_generic_quality_rejects_the_screen(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_generic_reject", "calm", accepted=False, replicas=1)
            result_path = root / "g011_coverage_calm_generic_reject" / "sweep" / "profile_results.json"
            payload = json.loads(result_path.read_text(encoding="utf-8"))
            payload["candidate_results"][0]["quality"]["strict_tz_accepted"] = True
            result_path.write_text(json.dumps(payload), encoding="utf-8")
            summary = summarize(SUITE, scan_attempts(root))

        row = next(row for row in summary["rows"] if row["name"] == "calm")
        self.assertEqual(row["status"], "rejected")
        self.assertTrue(row["latest_attempt"]["strict_tz_accepted"])

    def test_exposes_reference_disagreement_instead_of_generic_objective_reason(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(
                root,
                "g011_coverage_calm_reference_reject",
                "calm",
                accepted=False,
                replicas=1,
                reference_diagnosis="geometric_profile_ok_but_cockpit_ils_off",
            )
            result_path = root / "g011_coverage_calm_reference_reject" / "sweep" / "profile_results.json"
            payload = json.loads(result_path.read_text(encoding="utf-8"))
            payload["candidate_results"][0]["unsafe_reason"] = None
            result_path.write_text(json.dumps(payload), encoding="utf-8")
            summary = summarize(SUITE, scan_attempts(root))

        row = next(row for row in summary["rows"] if row["name"] == "calm")
        self.assertEqual(
            row["latest_attempt"]["reason"],
            "reference_agreement_not_ok:geometric_profile_ok_but_cockpit_ils_off",
        )
        self.assertEqual(row["latest_attempt"]["reference_diagnosis"], "geometric_profile_ok_but_cockpit_ils_off")

    def test_prefers_hash_matched_refreshed_reanalysis_for_coverage_status(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_refresh", "calm", accepted=False, replicas=0)
            source_path = root / "g011_coverage_calm_refresh" / "sweep" / "profile_results.json"
            source_hash = hashlib.sha256(source_path.read_bytes()).hexdigest()
            refreshed = json.loads(source_path.read_text(encoding="utf-8"))
            refreshed["best_quality_accepted"] = True
            refreshed["candidate_results"][0]["quality"] = {
                "strict_tz_accepted": True,
                "replica_summary": {"accepted": 1, "required_accepted": 1},
            }
            refreshed["reference_reanalysis"] = {
                "execution_evaluation_refreshed": True,
                "source_profile_results_sha256": source_hash,
            }
            (source_path.parent / "profile_results.reference_v5_refresh.json").write_text(
                json.dumps(refreshed), encoding="utf-8"
            )
            summary = summarize(SUITE, scan_attempts(root))

        row = next(row for row in summary["rows"] if row["name"] == "calm")
        self.assertEqual(row["status"], "screen_passed")

    def test_ignores_refreshed_reanalysis_when_source_hash_does_not_match(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            write_run(root, "g011_coverage_calm_stale_refresh", "calm", accepted=False, replicas=0)
            source_path = root / "g011_coverage_calm_stale_refresh" / "sweep" / "profile_results.json"
            refreshed = json.loads(source_path.read_text(encoding="utf-8"))
            refreshed["best_quality_accepted"] = True
            refreshed["reference_reanalysis"] = {
                "execution_evaluation_refreshed": True,
                "source_profile_results_sha256": "not-the-source",
            }
            (source_path.parent / "profile_results.reference_v5_refresh.json").write_text(
                json.dumps(refreshed), encoding="utf-8"
            )
            summary = summarize(SUITE, scan_attempts(root))

        row = next(row for row in summary["rows"] if row["name"] == "calm")
        self.assertEqual(row["status"], "rejected")


if __name__ == "__main__":
    unittest.main()
