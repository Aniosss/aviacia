from __future__ import annotations

import unittest

from scripts.review_vs_response_symmetry import review_observability


def row(pulse: float, response: float) -> dict[str, object]:
    return {
        "eligible_for_later_vs_model_review": True,
        "pulse_delta_deg": pulse,
        "vertical_speed_response_minus_prehold_mps": response,
    }


class SignedVsResponseSymmetryReviewTests(unittest.TestCase):
    def test_accepts_overlapping_signed_gain_intervals_for_later_review_only(self) -> None:
        report = review_observability(
            {"vertical_speed_observable_for_model_review": True, "replicas": [row(-0.2, -0.08), row(-0.2, -0.09), row(0.2, 0.08), row(0.2, 0.09)]}
        )

        self.assertTrue(report["single_symmetric_linear_model_supported"])
        self.assertTrue(report["signed_gain_intervals_overlap"])
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_rejects_nonoverlapping_signed_gain_intervals(self) -> None:
        report = review_observability(
            {"vertical_speed_observable_for_model_review": True, "replicas": [row(-0.2, -0.10), row(-0.2, -0.11), row(0.2, 0.03), row(0.2, 0.04)]}
        )

        self.assertFalse(report["single_symmetric_linear_model_supported"])
        self.assertIn("signed_gain_intervals_do_not_overlap", report["rejection_reasons"])

    def test_requires_both_signed_replica_sets(self) -> None:
        report = review_observability(
            {"vertical_speed_observable_for_model_review": True, "replicas": [row(-0.2, -0.08), row(-0.2, -0.09)]}
        )

        self.assertFalse(report["single_symmetric_linear_model_supported"])
        self.assertIn("insufficient_positive_signed_replicas", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
