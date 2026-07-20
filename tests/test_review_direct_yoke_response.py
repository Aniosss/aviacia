from __future__ import annotations

import unittest

from scripts.review_direct_yoke_response import review_direct_yoke_summary


def trace(pulse: float, pitch_delta: float, vs_delta: float) -> dict[str, object]:
    return {
        "input_unit": "sidestick_ratio",
        "input_delta": pulse,
        "response": {
            "pitch_delta_post_deg": pitch_delta,
            "vertical_speed_delta_post_mps": vs_delta,
        },
        "direct_yoke_delivery": {
            "applied_sample_count": 36,
            "mode5_sample_count": 36,
            "max_abs_trim_ratio": 0.0,
        },
    }


class ReviewDirectYokeResponseTests(unittest.TestCase):
    def test_accepts_replicated_opposed_signed_trace_as_review_ready_only(self) -> None:
        report = review_direct_yoke_summary(
            {
                "runs": [
                    trace(-0.02, -0.08, -0.10),
                    trace(-0.02, -0.07, -0.08),
                    trace(0.0, 0.0, 0.0),
                    trace(0.02, 0.08, 0.10),
                    trace(0.02, 0.07, 0.09),
                ]
            }
        )

        self.assertTrue(report["direct_yoke_delivery_verified"])
        self.assertTrue(report["signed_pitch_response_consistent"])
        self.assertTrue(report["signed_vertical_speed_response_opposed"])
        self.assertTrue(report["stationary_inner_pitch_model_review_ready"])
        self.assertFalse(report["causal_vertical_speed_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_rejects_common_descent_trend_and_missing_replication(self) -> None:
        report = review_direct_yoke_summary(
            {"runs": [trace(-0.02, -0.08, -0.10), trace(0.02, 0.08, -0.12)]}
        )

        self.assertFalse(report["stationary_inner_pitch_model_review_ready"])
        self.assertIn("insufficient_negative_direct_yoke_replicas", report["rejection_reasons"])
        self.assertIn("insufficient_positive_direct_yoke_replicas", report["rejection_reasons"])
        self.assertIn("insufficient_zero_input_control_replicas", report["rejection_reasons"])
        self.assertIn("vertical_speed_response_missing", report["rejection_reasons"])

    def test_removes_common_zero_input_descent_trend_before_sign_check(self) -> None:
        report = review_direct_yoke_summary(
            {
                "runs": [
                    trace(-0.04, -0.12, -0.18),
                    trace(-0.04, -0.11, -0.16),
                    trace(0.0, 0.0, -0.10),
                    trace(0.04, 0.11, -0.02),
                    trace(0.04, 0.12, -0.01),
                ]
            }
        )

        self.assertTrue(report["signed_vertical_speed_response_opposed"])
        corrected = report["control_corrected_vertical_speed_delta_post_mps"]
        self.assertLess(corrected["negative_median"], 0.0)
        self.assertGreater(corrected["positive_median"], 0.0)


if __name__ == "__main__":
    unittest.main()
