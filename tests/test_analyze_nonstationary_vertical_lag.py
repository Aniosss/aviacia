from __future__ import annotations

import unittest

from scripts.analyze_nonstationary_vertical_lag import (
    analyze_detrended_local_residual_lag,
    analyze_records,
    filter_records,
)


class NonstationaryVerticalLagTests(unittest.TestCase):
    def test_recovers_a_descriptive_known_delay_without_authorizing_retune(self) -> None:
        records = []
        for index in range(100):
            target = -3.0 - 0.01 * index
            actual = -3.0 - 0.01 * max(0, index - 4)
            records.append({"sim_time_s": index * 0.1, "state": {"vertical_speed_mps": actual}, "guidance": {"glideslope_target_vs_mps": target}})
        report = analyze_records(records, max_lag_s=1.0)
        self.assertTrue(report["available"])
        self.assertAlmostEqual(report["best_target_to_actual_lag_s"], 0.4, places=6)
        self.assertFalse(report["best_at_search_boundary"])
        self.assertEqual(report["lag_estimate_status"], "descriptive_in_window_match")
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_marks_a_search_boundary_optimum_as_censored(self) -> None:
        records = []
        for index in range(100):
            target = -3.0 - 0.01 * index
            actual = -3.0 - 0.01 * max(0, index - 50)
            records.append({"sim_time_s": index * 0.1, "state": {"vertical_speed_mps": actual}, "guidance": {"glideslope_target_vs_mps": target}})
        report = analyze_records(records, max_lag_s=1.0)
        self.assertTrue(report["available"])
        self.assertTrue(report["best_at_search_boundary"])
        self.assertEqual(report["lag_estimate_status"], "censored_at_search_limit")

    def test_detrended_residual_recovers_excited_known_delay_without_authorizing_retune(self) -> None:
        records = []
        for index in range(240):
            target = -3.5 - 0.004 * index + 0.18 * __import__("math").sin(index * 0.18)
            delayed = max(0, index - 4)
            actual = -3.5 - 0.004 * delayed + 0.18 * __import__("math").sin(delayed * 0.18)
            records.append({"sim_time_s": index * 0.1, "state": {"vertical_speed_mps": actual}, "guidance": {"glideslope_target_vs_mps": target}})
        report = analyze_detrended_local_residual_lag(records, max_lag_s=1.0)
        self.assertTrue(report["available"])
        self.assertAlmostEqual(report["best_target_to_actual_lag_s"], 0.4, places=6)
        self.assertFalse(report["best_at_search_boundary"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_detrended_residual_rejects_unexcited_linear_target(self) -> None:
        records = []
        for index in range(100):
            target = -3.0 - 0.01 * index
            records.append({"sim_time_s": index * 0.1, "state": {"vertical_speed_mps": target}, "guidance": {"glideslope_target_vs_mps": target}})
        report = analyze_detrended_local_residual_lag(records, max_lag_s=1.0)
        self.assertFalse(report["available"])
        self.assertEqual(report["reason"], "insufficient_target_excitation_after_detrending")

    def test_filters_to_declared_phase_and_distance_window(self) -> None:
        records = [
            {"phase": "INTERCEPT", "state": {"distance_to_threshold_m": 4000.0}},
            {"phase": "APPROACH", "state": {"distance_to_threshold_m": 7000.0}},
            {"phase": "APPROACH", "state": {"distance_to_threshold_m": 4000.0}},
            {"phase": "APPROACH", "state": {"distance_to_threshold_m": 900.0}},
        ]
        selected = filter_records(
            records,
            phases={"APPROACH"},
            min_distance_m=1000.0,
            max_distance_m=6500.0,
        )
        self.assertEqual(selected, [records[2]])


if __name__ == "__main__":
    unittest.main()
