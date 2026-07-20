from __future__ import annotations

import unittest

from scripts.screen_vs_feedback_filter_admission import screen_reports


def replay(*, step: float, active: int = 10, bypass: int = 2) -> dict:
    return {
        "results": {
            "frozen": {
                "command_peak_to_peak_deg": 3.0,
                "command_abs_p95_deg": 2.0,
                "command_step_abs_p95_deg": 0.05,
                "command_sign_reversals": 1,
            },
            "candidate": {
                "command_peak_to_peak_deg": 2.0,
                "command_abs_p95_deg": 1.5,
                "command_step_abs_p95_deg": step,
                "command_sign_reversals": 1,
                "approach_vs_feedback_filter_active_ticks": active,
                "approach_vs_feedback_filter_oversink_bypass_ticks": bypass,
            },
        }
    }


class VsFeedbackFilterAdmissionTests(unittest.TestCase):
    def test_rejects_a_step_regression_even_when_amplitude_improves(self) -> None:
        report = screen_reports({"gust": replay(step=0.051)}, baseline_name="frozen", candidate_name="candidate")

        self.assertFalse(report["offline_surface_admitted"])
        self.assertIn("gust:command_step_abs_p95_deg_regressed_or_missing", report["rejection_reasons"])
        self.assertFalse(report["live_candidate_allowed"])

    def test_requires_the_filter_and_oversink_bypass_to_execute(self) -> None:
        report = screen_reports(
            {"headwind": replay(step=0.04, active=0, bypass=0)},
            baseline_name="frozen",
            candidate_name="candidate",
        )

        self.assertFalse(report["offline_surface_admitted"])
        self.assertIn("headwind:filter_not_exercised", report["rejection_reasons"])
        self.assertIn("headwind:oversink_bypass_not_exercised", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
