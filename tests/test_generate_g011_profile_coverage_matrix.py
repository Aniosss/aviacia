from __future__ import annotations

import unittest

from scripts.generate_g011_profile_coverage_matrix import CONDITIONS, _check_envelope, _wind_components, build_matrix


LIBRARY = {
    "kind": "g011_compact_pid_profile_library",
    "profiles": [
        {"profile_id": "baseline_frozen_identity", "fault_group": "nominal", "severity_band": "all", "config": "config/baseline.json", "status": "frozen"},
        {"profile_id": "stabilizer_bias_all_k04", "fault_group": "stabilizer_bias", "severity_band": "all", "config": "config/k04.json", "status": "frozen_pending_coverage_validation"},
        {"profile_id": "engine_asymmetry_mild_k01", "fault_group": "engine_asymmetry", "severity_band": "mild", "config": "config/k01.json", "status": "frozen_pending_coverage_validation"},
    ],
    "coverage_backlog": [{"fault_group": "engine_asymmetry", "severity_band": "severe", "reason": "insufficient_independent_labels"}],
}


class G011ProfileCoverageMatrixTests(unittest.TestCase):
    def test_matrix_validates_one_profile_across_contexts_not_per_scenario_pid(self) -> None:
        rows, manifest = build_matrix(LIBRARY)

        self.assertEqual(len(rows), 22)
        self.assertEqual(manifest["acceptance_policy"]["promotion_or_library_change"], "forbidden")
        self.assertEqual(manifest["scope"]["shield_only"], ["gear_misconfig"])
        self.assertEqual(manifest["coverage_backlog_from_library"], LIBRARY["coverage_backlog"])
        self.assertEqual({row["library_profile"] for row in rows if row["fault_category"] == "stabilizer_bias"}, {"stabilizer_bias_all_k04"})
        self.assertTrue(all(row.get("runtime_contract_config") for row in rows))

    def test_all_rows_respect_the_declared_first_stage_wind_envelope(self) -> None:
        rows, _ = build_matrix(LIBRARY)
        for row in rows:
            _check_envelope(row)
            headwind, crosswind = _wind_components(row["weather"])
            self.assertGreaterEqual(headwind, -5.0)
            self.assertLessEqual(abs(crosswind), 12.0)
            self.assertLessEqual(row["weather"]["gust_kt"], 5.0)

    def test_stabilizer_and_engine_profiles_cover_both_control_polarities(self) -> None:
        rows, _ = build_matrix(LIBRARY)
        stabilizer = [row for row in rows if row["fault_category"] == "stabilizer_bias"]
        engine = [row for row in rows if row["fault_category"] == "engine_asymmetry"]

        self.assertEqual({row["fault_variant"] for row in stabilizer}, {"nose_up", "nose_down"})
        self.assertEqual({row["fault_variant"] for row in engine}, {"left_mild", "right_mild"})
        self.assertEqual({row["coverage_condition"] for row in stabilizer}, {item["id"] for item in CONDITIONS})

    def test_gear_rows_exercise_only_the_fail_closed_shield(self) -> None:
        rows, _ = build_matrix(LIBRARY)
        gear_rows = [row for row in rows if row["fault_category"] == "gear_misconfig"]

        self.assertEqual(len(gear_rows), 2)
        self.assertTrue(all(row["dataset_role"] == "shield_validation" for row in gear_rows))
        self.assertTrue(all(row["expected_controller_response"] == "abort_or_safe_degrade" for row in gear_rows))

    def test_severe_engine_profile_generates_only_severe_loss_variants(self) -> None:
        library = {
            **LIBRARY,
            "profiles": [
                *LIBRARY["profiles"],
                {"profile_id": "engine_asymmetry_severe_k04", "fault_group": "engine_asymmetry", "severity_band": "severe", "config": "config/k04.json", "status": "frozen_pending_coverage_validation"},
            ],
        }
        rows, _ = build_matrix(library)
        severe = [row for row in rows if row["library_profile"] == "engine_asymmetry_severe_k04"]

        self.assertEqual({row["fault_variant"] for row in severe}, {"left_severe", "right_severe"})
        self.assertTrue(all(row["faults"]["engine_asymmetry_ratio"] == 0.144 for row in severe))


if __name__ == "__main__":
    unittest.main()
