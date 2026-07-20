from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.calibrate_ils_geometry import calibrate


class IlsGeometryCalibrationTests(unittest.TestCase):
    def test_estimates_reference_only_overrides_from_ils_centred_path(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            config_path = root / "controller.json"
            config_path.write_text(
                json.dumps(
                    {
                        "runway_elevation_m": 182.88,
                        "threshold_crossing_height_m": 12.0,
                        "glideslope_nominal_deg": 3.0,
                        "geometric_profile_altitude_bias_m": 0.0,
                    }
                ),
                encoding="utf-8",
            )
            ticks_path = root / "controller_ticks.jsonl"
            rows = []
            for index in range(120):
                distance_m = 6500.0 + index * 20.0
                altitude_m = 198.1 + 0.05405 * distance_m
                rows.append(
                    {
                        "phase": "APPROACH",
                        "state": {
                            "distance_to_threshold_m": distance_m,
                            "baro_altitude_m": altitude_m,
                            "glideslope_deviation_dots": 0.03 if index % 2 else -0.03,
                        },
                    }
                )
            ticks_path.write_text(
                "\n".join(json.dumps(row) for row in rows) + "\n",
                encoding="utf-8",
            )

            report = calibrate(ticks_path, config_path, min_samples=100)

        self.assertEqual(report["selection"]["sample_count"], 120)
        self.assertAlmostEqual(report["fit"]["ils_inferred_glideslope_deg"], 3.094, places=3)
        self.assertAlmostEqual(report["fit"]["threshold_intercept_m"], 198.1, places=3)
        self.assertEqual(report["reference_only_overrides"]["geometric_profile_glideslope_deg"], 3.094)
        self.assertEqual(report["reference_only_overrides"]["geometric_profile_altitude_bias_m"], 3.22)
        self.assertFalse(report["pid_change_authorized"])
        self.assertFalse(report["training_label_authorized"])

    def test_rejects_insufficient_ils_centred_samples(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            config_path = root / "controller.json"
            config_path.write_text("{}", encoding="utf-8")
            ticks_path = root / "controller_ticks.jsonl"
            ticks_path.write_text("", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "ILS-centred samples"):
                calibrate(ticks_path, config_path, min_samples=1)
