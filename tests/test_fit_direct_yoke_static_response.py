from __future__ import annotations

import unittest

from scripts.fit_direct_yoke_static_response import fit_static_response


def trace(input_ratio: float, pitch_delta: float, vs_delta: float) -> dict[str, object]:
    return {
        "input_unit": "sidestick_ratio",
        "input_delta": input_ratio,
        "response": {
            "pitch_delta_post_deg": pitch_delta,
            "vertical_speed_delta_post_mps": vs_delta,
        },
        "direct_yoke_delivery": {"applied_sample_count": 30, "max_abs_trim_ratio": 0.0},
    }


class FitDirectYokeStaticResponseTests(unittest.TestCase):
    def test_fits_control_corrected_signed_static_response_without_authorizing_control(self) -> None:
        report = fit_static_response(
            {
                "runs": [
                    trace(-0.04, -0.11, -0.01),
                    trace(-0.04, -0.13, -0.02),
                    trace(0.0, 0.02, 0.06),
                    trace(0.0, 0.02, 0.07),
                    trace(0.04, 0.15, 0.13),
                    trace(0.04, 0.16, 0.14),
                ]
            }
        )

        self.assertTrue(report["offline_static_response_review_passed"])
        self.assertGreater(report["local_signed_gain"]["pitch_deg_per_yoke_ratio"], 0.0)
        self.assertGreater(report["local_signed_gain"]["vertical_speed_mps_per_yoke_ratio"], 0.0)
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["adaptive_vertical_gain_model_approved"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_rejects_missing_zero_input_control(self) -> None:
        report = fit_static_response(
            {"runs": [trace(-0.04, -0.11, -0.01), trace(-0.04, -0.13, -0.02), trace(0.04, 0.15, 0.13), trace(0.04, 0.16, 0.14)]}
        )

        self.assertFalse(report["offline_static_response_review_passed"])
        self.assertIn("insufficient_zero_arm_replicas", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
