from __future__ import annotations

import unittest
from pathlib import Path

from scripts.assess_stationary_system_id_replicas import assess_reports


def eligible_report() -> dict[str, object]:
    return {
        "kind": "stationary_reduced_order_pitch_trace_analysis",
        "record_count": 42,
        "stage_summaries": {"prehold": {"sample_count": 9}},
        "stationary_reduced_order_trace_eligible": True,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
    }


class AssessStationarySystemIdReplicasTests(unittest.TestCase):
    def test_three_distinct_eligible_reports_only_open_model_fit_review(self) -> None:
        result = assess_reports(
            [(Path("a.json"), eligible_report()), (Path("b.json"), eligible_report()), (Path("c.json"), eligible_report())]
        )

        self.assertTrue(result["offline_model_fit_review_ready"])
        self.assertFalse(result["causal_fit_allowed"])
        self.assertFalse(result["pid_retune_allowed"])
        self.assertFalse(result["k_label_allowed"])

    def test_single_ineligible_trace_blocks_review(self) -> None:
        rejected = eligible_report()
        rejected["stationary_reduced_order_trace_eligible"] = False
        result = assess_reports(
            [(Path("a.json"), eligible_report()), (Path("b.json"), eligible_report()), (Path("c.json"), rejected)]
        )

        self.assertFalse(result["offline_model_fit_review_ready"])
        self.assertIn("replica_rejected:c.json", result["rejection_reasons"])

    def test_duplicate_report_path_does_not_count_as_independent_replica(self) -> None:
        result = assess_reports(
            [(Path("a.json"), eligible_report()), (Path("a.json"), eligible_report()), (Path("c.json"), eligible_report())]
        )

        self.assertFalse(result["offline_model_fit_review_ready"])
        self.assertIn("replica_report_path_not_unique", result["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
