from __future__ import annotations

import unittest
from pathlib import Path

from scripts.review_inner_pitch_probe_stationarity import review_traces


def record(stage: str, command: float, pitch: float, q: float, yoke: float) -> dict[str, object]:
    return {
        "guidance": {"system_id_pitch_pulse_experiment_stage": stage},
        "command": {"elevator_cmd_g": command},
        "state": {"pitch_deg": pitch, "q_deg_s": q, "yoke_pitch_ratio": yoke},
    }


class InnerPitchProbeStationarityReviewTests(unittest.TestCase):
    def test_accepts_still_inner_loop_but_never_authorizes_retune(self) -> None:
        rows = [
            record("prehold", -1.0, 2.00, 0.00, -0.42),
            record("pulse", -0.8, 2.03, 0.01, -0.39),
            record("posthold", -1.0, 2.02, 0.00, -0.42),
        ]

        report = review_traces([(Path("still.jsonl"), rows)])

        self.assertTrue(report["inner_loop_stationary_for_direct_vs_model"])
        comparison = report["traces"][0]["pulse_vs_prehold"]
        self.assertAlmostEqual(comparison["physical_pitch_drift_fraction_of_command"], 0.15)
        self.assertAlmostEqual(comparison["bridge_expected_yoke_delta_before_slew"], 0.0238)
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_rejects_moving_inner_loop_and_reports_bridge_cancellation_evidence(self) -> None:
        rows = [
            record("prehold", -1.0, 2.00, 0.00, -0.42),
            record("pulse", -0.8, 2.12, 0.04, -0.41),
            record("posthold", -1.0, 2.16, 0.02, -0.43),
        ]

        report = review_traces([(Path("moving.jsonl"), rows)])

        self.assertFalse(report["inner_loop_stationary_for_direct_vs_model"])
        reasons = report["traces"][0]["rejection_reasons"]
        self.assertIn("physical_pitch_drift_exceeds_bound_during_pulse", reasons)
        self.assertIn("physical_pitch_drift_exceeds_bound_during_posthold", reasons)
        comparison = report["traces"][0]["pulse_vs_prehold"]
        self.assertAlmostEqual(comparison["physical_pitch_drift_fraction_of_command"], 0.6)
        self.assertAlmostEqual(comparison["bridge_expected_yoke_delta_before_slew"], 0.0112)

    def test_rejects_missing_stage_measurements(self) -> None:
        rows = [
            record("prehold", -1.0, 2.00, 0.00, -0.42),
            {"guidance": {"system_id_pitch_pulse_experiment_stage": "pulse"}},
            record("posthold", -1.0, 2.00, 0.00, -0.42),
        ]

        report = review_traces([(Path("missing.jsonl"), rows)])

        self.assertFalse(report["inner_loop_stationary_for_direct_vs_model"])
        self.assertIn("inner_loop_stage_data_missing", report["traces"][0]["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
