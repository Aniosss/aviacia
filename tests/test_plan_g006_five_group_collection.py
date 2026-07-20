from __future__ import annotations

import unittest

from scripts.plan_g006_five_group_collection import plan_collection


GROUPS = ["gear", "stabilizer", "engine", "nose_gear", "reverse"]


def scenario(name: str, split: str, groups: list[str], severity: float = 0.5) -> dict[str, object]:
    return {
        "scenario_name": name,
        "random_seed": 1,
        "split": split,
        "fault_groups": groups,
        "fault_severity": severity,
    }


class G006CollectionPlanTests(unittest.TestCase):
    def test_prioritizes_unrepresented_fault_groups_and_keeps_test_holdout(self) -> None:
        manifest = {"name": "tz_five_group_v1", "target_measured_labels": 120, "scope": {"fault_groups": GROUPS}}
        catalog = [
            scenario("nominal", "train", []),
            scenario("gear", "train", ["gear"], 0.2),
            scenario("stabilizer", "train", ["stabilizer"], 0.2),
            scenario("engine", "train", ["engine"], 0.2),
            scenario("nose", "validation", ["nose_gear"], 0.2),
            scenario("reverse", "test", ["reverse"], 0.2),
        ]
        report = plan_collection(manifest, catalog, [scenario("nominal", "train", [])], batch_size=3)
        self.assertEqual(1, report["measured_label_count"])
        self.assertEqual(["stabilizer", "engine"], [row["scenario_name"] for row in report["next_train_pid_batch"]])
        self.assertEqual("shield_safety_measurement", report["next_train_batch"][0]["operation"])
        self.assertEqual("rollout_safety_validation", report["next_validation_batch"][0]["operation"])
        self.assertEqual("holdout_only_no_optimization", report["held_out_test_queue"][0]["operation"])

    def test_rollout_and_gear_rows_cannot_enter_pid_candidate_queue(self) -> None:
        manifest = {"scope": {"fault_groups": GROUPS}}
        catalog = [
            scenario("nominal", "train", []),
            scenario("gear", "train", ["gear"]),
            scenario("engine", "train", ["engine"]),
            scenario("nose", "train", ["nose_gear"]),
            scenario("reverse", "train", ["reverse"]),
        ]
        report = plan_collection(manifest, catalog, [], batch_size=8)
        self.assertEqual(["engine", "nominal"], [row["scenario_name"] for row in report["next_train_pid_batch"]])
        self.assertEqual(
            {"shield_safety_measurement", "rollout_safety_measurement"},
            {row["operation"] for row in report["next_train_safety_batch"]},
        )

    def test_rejects_out_of_scope_catalog_or_label(self) -> None:
        manifest = {"scope": {"fault_groups": GROUPS}}
        catalog = [scenario("bad", "train", ["loc_invalid"])]
        with self.assertRaisesRegex(ValueError, "Out-of-scope"):
            plan_collection(manifest, catalog, [])

        catalog = [scenario("good", "train", ["gear"])]
        with self.assertRaisesRegex(ValueError, "outside immutable"):
            plan_collection(manifest, catalog, [scenario("foreign", "train", [])])

    def test_uses_pilot_outcome_target_when_labels_target_is_absent(self) -> None:
        manifest = {"name": "pilot40", "target_measured_outcomes": 40, "scope": {"fault_groups": GROUPS}}
        catalog = [
            scenario("nominal", "train", []),
            scenario("engine", "train", ["engine"]),
            scenario("stabilizer", "validation", ["stabilizer"]),
            scenario("gear", "test", ["gear"]),
            scenario("nose", "test", ["nose_gear"]),
            scenario("reverse", "test", ["reverse"]),
        ]

        report = plan_collection(manifest, catalog, [])

        self.assertEqual(40, report["target_measured_outcomes"])
        self.assertEqual(40, report["target_labels"])
        self.assertEqual(40, report["remaining_to_target"])


if __name__ == "__main__":
    unittest.main()
