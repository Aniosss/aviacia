from __future__ import annotations

import unittest

from scripts.analyze_lateral_capture_timeline import analyze


def record(seq: int, distance_m: float, xte_m: float, source: str = "geometry") -> dict:
    return {
        "seq": seq,
        "phase": "APPROACH",
        "state": {"distance_to_threshold_m": distance_m, "lateral_deviation_m": xte_m},
        "errors": {"heading_deg": 0.0},
        "guidance": {"lateral_guidance_source": source, "lateral_intercept_angle_deg": 1.0},
        "command": {"roll_cmd_deg": 1.0, "rudder_cmd_deg": 0.1},
    }


class LateralCaptureTimelineTests(unittest.TestCase):
    def test_detects_early_cross_axis_overshoot(self) -> None:
        report = analyze(
            [
                record(1, 15000.0, 500.0),
                record(2, 12000.0, 150.0),
                record(3, 10500.0, 10.0),
                record(4, 10400.0, -10.0),
                record(5, 9000.0, -45.0),
            ]
        )
        self.assertEqual(report["diagnosis"], "early_geometric_cross_axis_overshoot")
        self.assertEqual(report["axis_crossing"]["after"]["seq"], 4.0)

    def test_does_not_classify_without_crossing(self) -> None:
        report = analyze([record(1, 15000.0, 500.0), record(2, 12000.0, 180.0), record(3, 9000.0, 40.0)])
        self.assertEqual(report["diagnosis"], "no_early_cross_axis_overshoot")


if __name__ == "__main__":
    unittest.main()
