from __future__ import annotations

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "generate_xppython_ils_strict_v2_scenarios.py"
SPEC = importlib.util.spec_from_file_location("strict_v2_scenarios", MODULE_PATH)
assert SPEC and SPEC.loader
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)

VALIDATOR_PATH = ROOT / "scripts" / "validate_ils_strict_v2_tuning_manifest.py"
VALIDATOR_SPEC = importlib.util.spec_from_file_location("strict_v2_tuning_manifest", VALIDATOR_PATH)
assert VALIDATOR_SPEC and VALIDATOR_SPEC.loader
VALIDATOR = importlib.util.module_from_spec(VALIDATOR_SPEC)
VALIDATOR_SPEC.loader.exec_module(VALIDATOR)


class StrictV2ScenarioTests(unittest.TestCase):
    def test_generated_contract_is_complete_and_reproducible(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            first = Path(temp) / "first"
            second = Path(temp) / "second"
            first_manifest = MODULE.generate(first, 2026071002)
            second_manifest = MODULE.generate(second, 2026071002)

            self.assertEqual(first_manifest["target_accepted_runs"], 150)
            self.assertEqual(first_manifest["splits"]["train"]["count"], 100)
            self.assertEqual(first_manifest["splits"]["validation"]["count"], 25)
            self.assertEqual(first_manifest["splits"]["holdout"]["count"], 25)
            self.assertTrue(first_manifest["training_contract"]["holdout_is_excluded_from_optimizer_and_training"])

            for split in ("train", "validation", "holdout", "all"):
                self.assertEqual(
                    json.loads((first / f"{split}.json").read_text(encoding="utf-8")),
                    json.loads((second / f"{split}.json").read_text(encoding="utf-8")),
                )

    def test_holdout_only_faults_do_not_leak_into_train_or_validation(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            out_dir = Path(temp) / "set"
            MODULE.generate(out_dir, 2026071002)
            forbidden = {"engine_fail_left", "engine_fail_right", "loc_invalid", "gs_invalid", "stabilizer_jam"}
            for split in ("train", "validation"):
                for scenario in json.loads((out_dir / f"{split}.json").read_text(encoding="utf-8")):
                    self.assertFalse(forbidden & set(scenario["faults"]["enabled"]))

            holdout = json.loads((out_dir / "holdout.json").read_text(encoding="utf-8"))
            self.assertTrue(any(forbidden & set(scenario["faults"]["enabled"]) for scenario in holdout))

    def test_tuning_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "ils_strict_v2_tuning_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 11)
        self.assertGreater(report["checked_overrides"], 0)

    def test_v9_wind_aware_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v9_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertGreater(report["checked_overrides"], 0)

    def test_v10_wind_aware_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v10_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertGreater(report["checked_overrides"], 0)

    def test_v11_physical_crab_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v11_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertGreater(report["checked_overrides"], 0)

    def test_v12_physical_crab_cross_track_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v12_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertGreater(report["checked_overrides"], 0)

    def test_v14_final_capture_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v14_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertGreater(report["checked_overrides"], 0)

    def test_v15_vertical_damping_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_vertical_v15_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 3)

    def test_v16_geometry_primary_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_vertical_v16_geometry_primary_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 1)

    def test_v17_soft_geometry_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_vertical_v17_soft_geometry_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 5)

    def test_v18_latched_convergence_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v18_latched_convergence_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 20)

    def test_v19_baseline_vertical_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v19_baseline_vertical_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 20)

    def test_v20_guarded_vertical_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v20_guarded_vertical_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 23)

    def test_v21_geometry_guard_fix_manifest_is_bounded_and_uses_frozen_baseline(self) -> None:
        report = VALIDATOR.validate_manifest(
            ROOT / "config" / "pid_profiles" / "spawn_capture_lateral_v21_geometry_guard_fix_manifest.json"
        )
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["profile_count"], 1)
        self.assertEqual(report["checked_overrides"], 26)

if __name__ == "__main__":
    unittest.main()
