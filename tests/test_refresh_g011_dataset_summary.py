from __future__ import annotations

import unittest

from scripts.refresh_g011_dataset_summary import build_summary


def scenario(name: str, group: str, role: str) -> dict[str, object]:
    return {
        "name": name,
        "scenario_name": name,
        "random_seed": 1,
        "dataset_split": "train",
        "fault_category": group,
        "fault_severity_level": "low",
        "supervision_role": role,
    }


class RefreshG011DatasetSummaryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.manifest = {
            "name": "g011",
            "target_measured_labels": 40,
            "scope": {"fault_groups": ["gear", "stabilizer", "engine"], "excluded": ["rollout"]},
        }

    def test_uses_measured_rows_and_keeps_shield_outcomes_separate(self) -> None:
        gear = scenario("gear", "gear", "shield_safety_only")
        stabilizer = scenario("stabilizer", "stabilizer", "pid_correction")
        engine = scenario("engine", "engine", "pid_correction")

        summary = build_summary(
            self.manifest,
            [gear, stabilizer, engine],
            [engine, stabilizer],
            [{"scenario_name": "gear"}],
            generated_at="2026-07-15T00:00:00+03:00",
        )

        self.assertEqual(2, summary["measured_label_count"])
        self.assertEqual(1, summary["measured_safety_outcome_count"])
        self.assertEqual(3, summary["measured_outcome_count"])
        self.assertEqual(37, summary["remaining_to_target"])
        self.assertEqual(["engine", "stabilizer"], summary["label_scenarios"])
        self.assertEqual(["gear"], summary["safety_scenarios"])

    def test_rejects_duplicate_scenario_rows(self) -> None:
        engine = scenario("engine", "engine", "pid_correction")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            build_summary(self.manifest, [engine], [engine, engine], [], generated_at="now")

    def test_keeps_frozen_coverage_separate_from_labels_and_safety(self) -> None:
        validation = scenario("validation", "engine", "pid_correction")
        validation["dataset_split"] = "validation"
        summary = build_summary(
            self.manifest,
            [validation],
            [],
            [],
            [{"scenario_name": "validation"}],
            generated_at="2026-07-16T00:00:00+03:00",
        )
        self.assertEqual(0, summary["measured_label_count"])
        self.assertEqual(1, summary["measured_coverage_outcome_count"])
        self.assertEqual(1, summary["measured_outcome_count"])
        self.assertEqual(["validation"], summary["coverage_scenarios"])


if __name__ == "__main__":
    unittest.main()
