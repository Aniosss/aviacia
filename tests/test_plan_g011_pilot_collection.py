from __future__ import annotations

import unittest

from scripts.plan_g011_pilot_collection import plan_collection


def scenario(name: str, split: str, group: str, severity: str = "low") -> dict[str, object]:
    return {
        "name": name,
        "random_seed": 1,
        "dataset_split": split,
        "fault_category": group,
        "fault_severity_level": severity,
        "supervision_role": "pid_correction",
    }


class PilotCollectionPlanTests(unittest.TestCase):
    def setUp(self) -> None:
        self.manifest = {
            "name": "tz_three_group_pilot40_v1",
            "target_measured_labels": 40,
            "scope": {"fault_groups": ["gear", "stabilizer", "engine"]},
        }

    def test_keeps_test_out_of_optimization_and_counts_only_measured_rows(self) -> None:
        catalog = [
            scenario("gear", "train", "gear"),
            scenario("stabilizer", "train", "stabilizer"),
            scenario("engine", "train", "engine"),
            scenario("validation", "validation", "engine"),
            scenario("test", "test", "gear"),
        ]
        report = plan_collection(self.manifest, catalog, [scenario("gear", "train", "gear")])
        self.assertEqual(1, report["measured_label_count"])
        self.assertEqual(["engine", "stabilizer"], [row["scenario_name"] for row in report["next_train_queue"]])
        self.assertEqual("frozen_library_validation_only", report["validation_queue"][0]["operation"])
        self.assertEqual("holdout_only_no_optimization_or_training", report["held_out_test_queue"][0]["operation"])

    def test_safety_rows_cannot_enter_pid_candidate_selection(self) -> None:
        row = scenario("gear", "train", "gear")
        row["supervision_role"] = "shield_safety_only"
        report = plan_collection(self.manifest, [row], [])
        self.assertEqual("strict_three_replica_shield_safety_outcome", report["next_train_queue"][0]["operation"])

    def test_counts_shield_outcomes_toward_pilot_total_but_not_pid_labels(self) -> None:
        gear = scenario("gear", "train", "gear")
        gear["supervision_role"] = "shield_safety_only"
        pid = scenario("pid", "train", "engine")
        outcome = {"scenario_name": "gear"}
        report = plan_collection(self.manifest, [gear, pid], [pid], [outcome])
        self.assertEqual(1, report["measured_pid_label_count"])
        self.assertEqual(1, report["measured_safety_outcome_count"])
        self.assertEqual(2, report["measured_outcome_count"])
        self.assertEqual(38, report["remaining_to_target"])
        self.assertEqual([], report["next_train_queue"])

    def test_counts_frozen_validation_coverage_without_creating_a_pid_label(self) -> None:
        validation = scenario("validation", "validation", "engine")
        report = plan_collection(
            self.manifest,
            [validation],
            [],
            coverage_outcomes=[{"scenario_name": "validation"}],
        )
        self.assertEqual(0, report["measured_pid_label_count"])
        self.assertEqual(1, report["measured_coverage_outcome_count"])
        self.assertEqual(1, report["measured_outcome_count"])
        self.assertEqual([], report["validation_queue"])

    def test_rejects_coverage_outcome_on_train_or_shield_row(self) -> None:
        train = scenario("train", "train", "engine")
        with self.assertRaisesRegex(ValueError, "validation or test"):
            plan_collection(self.manifest, [train], [], coverage_outcomes=[{"scenario_name": "train"}])
        shield = scenario("shield", "validation", "gear")
        shield["supervision_role"] = "shield_safety_only"
        with self.assertRaisesRegex(ValueError, "pid_correction"):
            plan_collection(self.manifest, [shield], [], coverage_outcomes=[{"scenario_name": "shield"}])

    def test_rejects_pid_and_safety_duplicate_or_invalid_safety_role(self) -> None:
        gear = scenario("gear", "train", "gear")
        with self.assertRaisesRegex(ValueError, "shield_safety_only"):
            plan_collection(self.manifest, [gear], [], [{"scenario_name": "gear"}])
        gear["supervision_role"] = "shield_safety_only"
        with self.assertRaisesRegex(ValueError, "both"):
            plan_collection(self.manifest, [gear], [{"scenario_name": "gear"}], [{"scenario_name": "gear"}])

    def test_non_admissions_are_exhausted_not_requeued(self) -> None:
        catalog = [
            scenario("accepted", "train", "engine"),
            scenario("exhausted", "validation", "engine"),
            scenario("pending", "test", "stabilizer"),
        ]
        report = plan_collection(
            self.manifest,
            catalog,
            [catalog[0]],
            non_admissions=[{"scenario_name": "exhausted", "reason": "three_replica_safe_degrade"}],
        )
        self.assertEqual(1, report["non_admitted_count"])
        self.assertEqual(38, report["replacement_required_count"])
        self.assertEqual([], report["validation_queue"])
        self.assertEqual(["pending"], [row["scenario_name"] for row in report["held_out_test_queue"]])
        self.assertEqual("three_replica_safe_degrade", report["exhausted_non_admissions"][0]["reason"])

    def test_rejects_non_admission_that_is_already_measured(self) -> None:
        row = scenario("duplicate", "train", "engine")
        with self.assertRaisesRegex(ValueError, "non-admission scenario"):
            plan_collection(
                self.manifest,
                [row],
                [row],
                non_admissions=[{"scenario_name": "duplicate", "reason": "rejected"}],
            )

    def test_archived_non_admission_requeues_its_versioned_replacement(self) -> None:
        catalog = [scenario("replacement", "test", "engine")]
        manifest = dict(self.manifest)
        manifest["lineage"] = {"non_admission_replacement_map": {"old": "replacement"}}
        report = plan_collection(
            manifest,
            catalog,
            [],
            non_admissions=[{"scenario_name": "old", "reason": "negative_holdout"}],
        )
        self.assertEqual(1, report["archived_non_admission_count"])
        self.assertEqual([], report["exhausted_non_admissions"])
        self.assertEqual("replacement", report["held_out_test_queue"][0]["scenario_name"])

    def test_rejects_legacy_group_or_wrong_scope(self) -> None:
        with self.assertRaisesRegex(ValueError, "exactly"):
            plan_collection({"target_measured_labels": 40, "scope": {"fault_groups": ["gear"]}}, [], [])
        with self.assertRaisesRegex(ValueError, "out-of-scope"):
            plan_collection(self.manifest, [scenario("legacy", "train", "reverse")], [])

    def test_orders_unmeasured_training_cases_from_low_to_high_severity(self) -> None:
        catalog = [
            scenario("high", "train", "engine", "high"),
            scenario("low", "train", "engine", "low"),
            scenario("medium", "train", "engine", "medium"),
        ]
        report = plan_collection(self.manifest, catalog, [])
        self.assertEqual(["low", "medium", "high"], [row["scenario_name"] for row in report["next_train_queue"]])

    def test_rejects_unbounded_row_when_manifest_claims_flight_capture(self) -> None:
        manifest = dict(self.manifest)
        manifest["scenario_envelope"] = "flight_validated_capture_bounded_holdout"
        row = scenario("bad-weather", "test", "gear")
        row["weather"] = {"wind_dir_deg": 75.079, "wind_speed_kt": 16.0, "gust_kt": 6.0}
        with self.assertRaisesRegex(ValueError, "steady wind"):
            plan_collection(manifest, [row], [])


if __name__ == "__main__":
    unittest.main()
