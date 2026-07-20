from __future__ import annotations

import unittest

from scripts.analyze_vertical_limit_cycle import analyze_limit_cycle


class VerticalLimitCycleAnalysisTests(unittest.TestCase):
    def test_identifies_vs_feedback_cycle_against_nearly_constant_reference(self) -> None:
        snapshots = [
            {
                "elapsed_after_spawn_s": 10.0 + index,
                "phase": "APPROACH",
                "glideslope_target_vs_mps": -3.0 + (0.02 if index % 2 else 0.0),
                "vertical_speed_mps": value,
                "pitch_deg": 0.0,
                "q_deg_s": 0.0,
                "pitch_cmd_deg": (-3.0 + (0.02 if index % 2 else 0.0)) - value,
            }
            for index, value in enumerate((-5.0, -1.5, -5.0, -1.5))
        ]
        report = analyze_limit_cycle(
            snapshots,
            {
                "approach_pitch_base_deg": 0.0,
                "glideslope_vs_gain": 1.0,
                "pitch_attitude_damping_gain": 0.0,
                "pitch_rate_damping_gain": 0.0,
            },
            {"from_elapsed_after_spawn_s": 10.0, "to_elapsed_after_spawn_s": 13.0},
        )

        self.assertTrue(report["ok"])
        self.assertEqual(report["diagnosis"]["dominant_component"], "vs_feedback")
        self.assertTrue(report["diagnosis"]["stable_reference_dynamic_cycle"])
        self.assertAlmostEqual(report["command_components"]["reconstruction_residual_deg"]["peak_to_peak"], 0.0)

    def test_reports_unmodelled_guard_or_slew_residual(self) -> None:
        report = analyze_limit_cycle(
            [
                {
                    "elapsed_after_spawn_s": 1.0,
                    "phase": "APPROACH",
                    "glideslope_target_vs_mps": -3.0,
                    "vertical_speed_mps": -3.0,
                    "pitch_deg": 0.0,
                    "q_deg_s": 0.0,
                    "pitch_raw_cmd_deg": 1.25,
                }
            ],
            {},
        )

        self.assertAlmostEqual(report["command_components"]["reconstruction_residual_deg"]["min"], 1.25)

    def test_reports_ils_dominated_dynamic_reference_separately_from_geometry(self) -> None:
        report = analyze_limit_cycle(
            [
                {
                    "elapsed_after_spawn_s": 1.0,
                    "phase": "APPROACH",
                    "glideslope_target_vs_mps": -3.0,
                    "glideslope_ils_target_vs_mps": -3.0,
                    "glideslope_geometric_target_vs_mps": -4.0,
                    "glideslope_ils_blend_effective": 1.0,
                    "glideslope_dots": 0.1,
                    "vertical_speed_mps": -3.0,
                    "pitch_deg": 0.0,
                    "q_deg_s": 0.0,
                    "pitch_cmd_deg": 0.0,
                },
                {
                    "elapsed_after_spawn_s": 2.0,
                    "phase": "APPROACH",
                    "glideslope_target_vs_mps": -4.0,
                    "glideslope_ils_target_vs_mps": -4.0,
                    "glideslope_geometric_target_vs_mps": -4.0,
                    "glideslope_ils_blend_effective": 1.0,
                    "glideslope_dots": 0.8,
                    "vertical_speed_mps": -4.0,
                    "pitch_deg": 0.0,
                    "q_deg_s": 0.0,
                    "pitch_cmd_deg": 0.0,
                },
            ],
            {},
        )

        self.assertEqual(report["diagnosis"]["target_vs_source"], "ils_dominated")
        self.assertAlmostEqual(report["ranges"]["ils_target_vs_mps"]["peak_to_peak"], 1.0)
        self.assertAlmostEqual(report["ranges"]["geometric_target_vs_mps"]["peak_to_peak"], 0.0)
        self.assertAlmostEqual(report["target_vs_rate_mps2"]["peak_to_peak"], 0.0)


if __name__ == "__main__":
    unittest.main()
