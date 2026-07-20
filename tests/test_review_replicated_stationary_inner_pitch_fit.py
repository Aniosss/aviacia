from __future__ import annotations

import unittest

from scripts.review_replicated_stationary_inner_pitch_fit import review_replicated_stationary_inner_pitch_fit


class ReplicatedStationaryInnerPitchFitTests(unittest.TestCase):
    def test_approves_only_complete_unit_correct_inner_pitch_evidence(self) -> None:
        report = review_replicated_stationary_inner_pitch_fit(
            {
                "offline_model_fit_review_passed": True,
                "replicas_provided": 9,
                "input_unit": "sidestick_ratio",
                "aggregate_model": {
                    "input_unit": "sidestick_ratio",
                    "pulse_delta_coefficient_deg_s_per_sidestick_ratio": 0.09,
                },
            },
            {"dynamic_model_design_ready": True},
            {"stationary_inner_pitch_model_review_ready": True},
        )

        self.assertTrue(report["replicated_stationary_model_fit_approved"])
        self.assertFalse(report["pid_retune_allowed"])
        self.assertFalse(report["k_label_allowed"])

    def test_rejects_degree_labeled_direct_yoke_fit(self) -> None:
        report = review_replicated_stationary_inner_pitch_fit(
            {
                "offline_model_fit_review_passed": True,
                "replicas_provided": 9,
                "input_unit": "sidestick_ratio",
                "aggregate_model": {"input_unit": "sidestick_ratio"},
            },
            {"dynamic_model_design_ready": True},
            {"stationary_inner_pitch_model_review_ready": True},
        )

        self.assertFalse(report["replicated_stationary_model_fit_approved"])
        self.assertIn("sidestick_units_preserved", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
