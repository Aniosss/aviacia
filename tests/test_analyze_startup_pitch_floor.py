from __future__ import annotations

import unittest

from scripts.analyze_startup_pitch_floor import analyze_startup_pitch_floor


class AnalyzeStartupPitchFloorTests(unittest.TestCase):
    def test_reports_target_below_attitude_during_fast_sink(self) -> None:
        report = analyze_startup_pitch_floor(
            [
                {
                    "seq": 10.0,
                    "distance_to_threshold_m": 23000.0,
                    "pitch_deg": 3.4,
                    "vertical_speed_mps": -7.5,
                    "pitch_cmd_deg": 2.4,
                },
                {
                    "seq": 20.0,
                    "distance_to_threshold_m": 22900.0,
                    "pitch_deg": 3.7,
                    "vertical_speed_mps": -2.2,
                    "pitch_cmd_deg": 1.0,
                },
            ]
        )

        self.assertEqual(report["sink_floor_active_count"], 1)
        self.assertEqual(report["unsafe_nose_down_target_count"], 1)
        self.assertAlmostEqual(report["largest_nose_down_target_gap_deg"], 1.0)
        example = report["unsafe_examples"][0]
        self.assertAlmostEqual(example["counterfactual_pitch_floor_deg"], 4.225)
        self.assertAlmostEqual(example["counterfactual_increase_deg"], 1.825)

    def test_ignores_safe_target_above_attitude(self) -> None:
        report = analyze_startup_pitch_floor(
            [
                {
                    "seq": 10.0,
                    "distance_to_threshold_m": 23000.0,
                    "pitch_deg": 3.4,
                    "vertical_speed_mps": -7.5,
                    "pitch_cmd_deg": 4.3,
                }
            ]
        )

        self.assertEqual(report["sink_floor_active_count"], 1)
        self.assertEqual(report["unsafe_nose_down_target_count"], 0)


if __name__ == "__main__":
    unittest.main()
