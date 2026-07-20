from __future__ import annotations

import unittest

from scripts.summarize_low_path_reference_pair import summarize_pair


def record(
    elapsed_s: float,
    geometric_error_m: float,
    blend: float,
    guard_active: bool,
) -> dict:
    return {
        "phase": "APPROACH",
        "elapsed_after_spawn_s": elapsed_s,
        "geometric_error_m": geometric_error_m,
        "vertical_speed_mps": -3.0,
        "lateral_deviation_m": 4.0,
        "heading_error_deg": 0.2,
        "glideslope_ils_blend_configured": 1.0,
        "glideslope_ils_blend_effective": blend,
        "low_path_geometry_blend_guard_active": guard_active,
    }


class LowPathReferencePairSummaryTests(unittest.TestCase):
    def test_pair_reports_exercised_guard_without_allowing_promotion(self) -> None:
        report = summarize_pair(
            [record(10.0, 20.0, 0.55, True), record(11.0, 4.0, 1.0, False)],
            [record(10.0, 20.0, 1.0, False), record(11.0, 4.0, 1.0, False)],
        )

        self.assertTrue(report["diagnostic_only"])
        self.assertFalse(report["causal_inference_allowed"])
        self.assertFalse(report["promotion_allowed"])
        self.assertEqual(report["guard_profile"]["guard"]["active_ticks"], 1)
        self.assertTrue(report["guard_profile"]["guard"]["mechanism_exercised"])
        self.assertFalse(report["frozen_profile"]["guard"]["mechanism_exercised"])
        self.assertEqual(report["guard_profile"]["approach_duration_s"], 1.0)

    def test_non_approach_rows_do_not_count_as_guard_evidence(self) -> None:
        report = summarize_pair(
            [{"phase": "INTERCEPT", "low_path_geometry_blend_guard_active": True}],
            [],
        )

        self.assertEqual(report["guard_profile"]["approach_samples"], 0)
        self.assertFalse(report["guard_profile"]["guard"]["mechanism_exercised"])


if __name__ == "__main__":
    unittest.main()
