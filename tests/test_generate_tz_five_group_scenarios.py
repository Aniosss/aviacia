from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.generate_tz_five_group_scenarios import (
    EXCLUDED_FAULT_TOKENS,
    PILOT40_SPLIT_COUNTS,
    SCOPED_FAULTS,
    SPLIT_COUNTS,
    generate,
    generate_bounded_holdout_revision,
    generate_non_admission_replacement_revision,
)
from scripts.flight_envelope import violations as flight_envelope_violations


class GenerateTZFiveGroupScenariosTests(unittest.TestCase):
    def test_generation_is_deterministic_and_scoped(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            first = root / "first"
            second = root / "second"
            first_manifest = generate(first, 2026071201)
            second_manifest = generate(second, 2026071201)

            self.assertEqual(first_manifest["target_measured_labels"], 120)
            self.assertTrue(first_manifest["runtime_contract"]["required_for_live_collection"])
            self.assertTrue(first_manifest["runtime_contract"]["normal_bridge_profile_is_not_compatible_with_frozen_controller"])
            self.assertEqual(first_manifest["splits"], second_manifest["splits"])
            self.assertEqual((first / "all.json").read_bytes(), (second / "all.json").read_bytes())
            self.assertEqual((first / "provenance.json").read_bytes(), (second / "provenance.json").read_bytes())

            all_rows = json.loads((first / "all.json").read_text(encoding="utf-8"))
            provenance = json.loads((first / "provenance.json").read_text(encoding="utf-8"))
            self.assertEqual(len(all_rows), sum(SPLIT_COUNTS.values()))
            self.assertEqual(len(provenance), len(all_rows))
            self.assertEqual(len({row["name"] for row in all_rows}), len(all_rows))
            self.assertEqual(len({row["random_seed"] for row in all_rows}), len(all_rows))
            for row in all_rows:
                enabled = set(row["faults"]["enabled"])
                self.assertTrue(enabled.issubset(SCOPED_FAULTS))
                encoded = json.dumps(row, sort_keys=True).lower()
                self.assertFalse(any(token in encoded for token in EXCLUDED_FAULT_TOKENS))
            nominal_rows = [row for row in all_rows if row["fault_category"] == "nominal"]
            self.assertTrue(nominal_rows)
            for row in nominal_rows:
                self.assertEqual(row["spawn_distance_nm"], 11.0)
                self.assertEqual(row["lateral_offset_nm"], 0.65)
                self.assertEqual(row["intercept_angle_deg"], -9.0)
                self.assertEqual(row["initial_speed_kt"], 160.0)
                self.assertEqual(row["weather"]["wind_speed_kt"], 0.0)

    def test_splits_have_disjoint_seeds_and_every_scoped_group(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            generate(root, 2026071201)
            split_seeds: dict[str, set[int]] = {}
            seen_groups: dict[str, set[str]] = {}
            provenance = json.loads((root / "provenance.json").read_text(encoding="utf-8"))
            for split, expected in SPLIT_COUNTS.items():
                rows = json.loads((root / f"{split}.json").read_text(encoding="utf-8"))
                self.assertEqual(len(rows), expected)
                split_seeds[split] = {row["random_seed"] for row in rows}
                seen_groups[split] = {
                    group
                    for record in provenance
                    if record["split"] == split
                    for group in record["fault_groups"]
                }
            self.assertFalse(split_seeds["train"] & split_seeds["validation"])
            self.assertFalse(split_seeds["train"] & split_seeds["test"])
            self.assertFalse(split_seeds["validation"] & split_seeds["test"])
            for groups in seen_groups.values():
                self.assertTrue({"gear", "stabilizer", "engine"}.issubset(groups))

    def test_pilot_40_has_exact_fault_grid_and_held_out_test(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            manifest = generate(root, 2026071301, pilot_40=True)

            self.assertEqual(manifest["dataset_tier"], "pilot")
            self.assertEqual(manifest["target_measured_labels"], 40)
            self.assertEqual(manifest["scope"]["fault_groups"], ["gear", "stabilizer", "engine"])
            self.assertIn("nose-gear steering", manifest["scope"]["excluded"])
            self.assertIn("rollout thrust/reverse", manifest["scope"]["excluded"])
            self.assertEqual(manifest["splits"], {
                "train": {"file": "train.json", "count": 27},
                "validation": {"file": "validation.json", "count": 6},
                "test": {"file": "test.json", "count": 7},
            })
            self.assertTrue(manifest["pilot_protocol"]["calibration_runs_are_excluded"])
            self.assertTrue(manifest["pilot_protocol"]["safe_degrade_rows_train_the_shield_not_pid_k"])
            scenarios = json.loads((root / "all.json").read_text(encoding="utf-8"))
            self.assertTrue(any(row["supervision_role"] == "pid_correction" for row in scenarios))
            self.assertTrue(any(row["supervision_role"] == "shield_safety_only" for row in scenarios))
            gear_rows = [row for row in scenarios if row["fault_category"] == "gear"]
            self.assertTrue(gear_rows)
            self.assertTrue(all(row["gear_down"] is False for row in gear_rows))

            train = json.loads((root / "train.json").read_text(encoding="utf-8"))
            validation = json.loads((root / "validation.json").read_text(encoding="utf-8"))
            test = json.loads((root / "test.json").read_text(encoding="utf-8"))
            self.assertEqual({name: len(rows) for name, rows in {"train": train, "validation": validation, "test": test}.items()}, PILOT40_SPLIT_COUNTS)
            self.assertEqual({row["fault_category"] for row in train}, {"gear", "stabilizer", "engine"})
            for category in ("gear", "stabilizer", "engine"):
                rows = [row for row in train if row["fault_category"] == category]
                self.assertEqual(len(rows), 9)
                self.assertEqual({row["fault_severity_level"] for row in rows}, {"low", "medium", "high"})
                for level in ("low", "medium", "high"):
                    self.assertEqual(len([row for row in rows if row["fault_severity_level"] == level]), 3)
            self.assertEqual(len(validation), 6)
            self.assertEqual(len(test), 7)
            self.assertTrue(all(row["dataset_role"] == "frozen_test" for row in test))
            self.assertTrue(all(row["fault_severity_level"].startswith("unseen_") for row in test))

    def test_pilot_flight_validated_envelope_preserves_trackable_train_rows(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            manifest = generate(root, 2026071301, pilot_40=True, flight_validated_envelope=True)

            self.assertEqual(manifest["scenario_envelope"], "flight_validated_capture")
            train = json.loads((root / "train.json").read_text(encoding="utf-8"))
            self.assertTrue(all(row["name"].startswith("tz_three_group_pilot40_v2_capture_") for row in train))
            for row in train:
                self.assertEqual(row["spawn_distance_nm"], 11.0)
                self.assertEqual(row["lateral_offset_nm"], 0.65)
                self.assertEqual(row["intercept_angle_deg"], -9.0)
                self.assertEqual(row["weather"]["wind_speed_kt"], 0.0)
            stabilizer = [row for row in train if row["fault_category"] == "stabilizer"]
            engine = [row for row in train if row["fault_category"] == "engine"]
            self.assertTrue(all(row["supervision_role"] == "pid_correction" for row in stabilizer + engine))
            self.assertTrue(all(row["faults"]["enabled"] == ["stabilizer_bias"] for row in stabilizer))
            self.assertTrue(all(row["faults"]["enabled"] == ["engine_asymmetry"] for row in engine))
            for split in ("train", "validation", "test"):
                for row in json.loads((root / f"{split}.json").read_text(encoding="utf-8")):
                    self.assertEqual([], flight_envelope_violations(row))

    def test_bounded_holdout_revision_preserves_admissible_history(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            source = root / "v3"
            revised = root / "v4"
            generate(source, 2026071301, pilot_40=True, flight_validated_envelope=True, calibrated_engine_loss=True)
            source_train = (source / "train.json").read_bytes()
            source_validation = (source / "validation.json").read_bytes()

            manifest = generate_bounded_holdout_revision(source, revised, 2026071501)

            self.assertEqual("flight_validated_capture_bounded_holdout", manifest["scenario_envelope"])
            self.assertEqual(source_train, (revised / "train.json").read_bytes())
            self.assertEqual(source_validation, (revised / "validation.json").read_bytes())
            test = json.loads((revised / "test.json").read_text(encoding="utf-8"))
            self.assertTrue(all(row["name"].startswith("tz_three_group_pilot40_v4_bounded_holdout_") for row in test))
            self.assertTrue(all(not flight_envelope_violations(row) for row in test))

    def test_non_admission_replacement_preserves_split_fault_and_holdout_contract(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            source = root / "v3"
            bounded = root / "v4"
            revised = root / "v5"
            generate(source, 2026071301, pilot_40=True, flight_validated_envelope=True, calibrated_engine_loss=True)
            generate_bounded_holdout_revision(source, bounded, 2026071501)
            original = json.loads((bounded / "all.json").read_text(encoding="utf-8"))
            target = next(row for row in original if row["name"].endswith("test_0002"))

            manifest = generate_non_admission_replacement_revision(
                bounded, revised, 2026071601, [target["name"]]
            )

            rows = json.loads((revised / "all.json").read_text(encoding="utf-8"))
            replacement = next(row for row in rows if row["name"].startswith("v5_test_replacement"))
            self.assertEqual(40, len(rows))
            self.assertEqual("test", replacement["dataset_split"])
            self.assertEqual("frozen_test", replacement["dataset_role"])
            self.assertEqual(target["fault_category"], replacement["fault_category"])
            self.assertEqual(target["fault_severity_level"], replacement["fault_severity_level"])
            self.assertEqual(["stabilizer_bias"], replacement["faults"]["enabled"])
            self.assertFalse(flight_envelope_violations(replacement))
            self.assertEqual(1, manifest["lineage"]["replacement_count"])
            self.assertEqual(replacement["name"], manifest["lineage"]["non_admission_replacement_map"][target["name"]])

    def test_non_admission_replacement_composes_prior_lineage_to_current_row(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            source = root / "v3"
            first = root / "v4"
            second = root / "v5"
            generate(source, 2026071301, pilot_40=True, flight_validated_envelope=True, calibrated_engine_loss=True)
            original = json.loads((source / "all.json").read_text(encoding="utf-8"))
            target = next(row for row in original if row["dataset_split"] == "test")

            first_manifest = generate_non_admission_replacement_revision(
                source, first, 2026071601, [target["name"]]
            )
            first_replacement = first_manifest["lineage"]["non_admission_replacement_map"][target["name"]]
            second_manifest = generate_non_admission_replacement_revision(
                first, second, 2026071602, [first_replacement]
            )

            final_replacement = second_manifest["lineage"]["non_admission_replacement_map"][first_replacement]
            self.assertEqual(final_replacement, second_manifest["lineage"]["non_admission_replacement_map"][target["name"]])


if __name__ == "__main__":
    unittest.main()
