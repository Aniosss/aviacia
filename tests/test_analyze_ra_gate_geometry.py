from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_ra_gate_geometry import analyze_ra_gate_geometry, expected_distance_at_radio_altitude_m


class AnalyzeRaGateGeometryTests(unittest.TestCase):
    def test_calculates_expected_distance_for_ra30(self) -> None:
        distance_m = expected_distance_at_radio_altitude_m(
            threshold_crossing_height_m=16.75,
            glide_slope_deg=3.0,
            radio_altitude_m=30.0,
        )
        self.assertAlmostEqual(distance_m, 252.8, places=1)

    def test_compares_nearest_airborne_ra_sample_with_geometric_path(self) -> None:
        row = {
            "state": {
                "weight_on_wheels": False,
                "radio_altitude_m": 29.2,
                "distance_to_threshold_m": 132.3,
            },
            "errors": {"glideslope_dots": 1.39, "real_geometric_error_m": -9.0},
        }
        with tempfile.TemporaryDirectory() as temp_dir:
            telemetry = Path(temp_dir) / "telemetry.jsonl"
            telemetry.write_text(json.dumps(row) + "\n", encoding="utf-8")
            report = analyze_ra_gate_geometry(
                telemetry,
                threshold_crossing_height_m=16.75,
                glide_slope_deg=3.0,
            )

        sample = report["sample"]
        self.assertTrue(report["available"])
        self.assertAlmostEqual(report["expected_distance_to_threshold_m"], 252.8, places=1)
        self.assertAlmostEqual(sample["glidepath_radio_altitude_at_actual_distance_m"], 23.7, places=1)
        self.assertAlmostEqual(sample["radio_altitude_above_geometric_path_m"], 5.5, places=1)
        self.assertGreater(sample["distance_shortfall_vs_geometric_gate_m"], 100.0)

    def test_rejects_invalid_geometry(self) -> None:
        with self.assertRaises(ValueError):
            expected_distance_at_radio_altitude_m(
                threshold_crossing_height_m=16.75,
                glide_slope_deg=0.0,
                radio_altitude_m=30.0,
            )


if __name__ == "__main__":
    unittest.main()
