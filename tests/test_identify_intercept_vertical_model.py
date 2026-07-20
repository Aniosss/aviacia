from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.identify_intercept_vertical_model import _arrest_delay_seconds, _arrest_delays, _fit, _load_rows


class InterceptVerticalModelTests(unittest.TestCase):
    def test_identifies_positive_pitch_to_vertical_speed_response(self) -> None:
        rows = []
        vertical_speed = -5.0
        for index in range(24):
            pitch = 0.4 + 0.05 * index
            vertical_speed = 0.55 * vertical_speed + 0.8 * pitch - 1.0
            rows.append({"vs_mps": vertical_speed, "pitch_cmd_deg": pitch, "target_vs_mps": -4.0, "capture_error_m": 0.0, "q_deg_s": 0.0})
        model = _fit(rows, 0.01)
        self.assertTrue(model["identifiable"])
        self.assertTrue(model["pitch_response_sign_ok"])
        self.assertGreater(model["r2"], 0.9)

    def test_arrest_delay_is_measured_in_samples(self) -> None:
        rows = [
            {"vs_mps": -5.0, "pitch_cmd_deg": 0.6, "target_vs_mps": -4.0, "capture_error_m": 0.0, "q_deg_s": 0.0},
            {"vs_mps": -5.1, "pitch_cmd_deg": 0.6, "target_vs_mps": -4.0, "capture_error_m": 0.0, "q_deg_s": 0.0},
            {"vs_mps": -3.8, "pitch_cmd_deg": 0.5, "target_vs_mps": -4.0, "capture_error_m": 0.0, "q_deg_s": 0.0},
        ]
        self.assertEqual(_arrest_delays(rows, 10), [2, 1])

    def test_arrest_delay_seconds_uses_simulator_time(self) -> None:
        rows = [
            {"sample_index": 10.0, "sim_time_s": 100.0, "vs_mps": -5.0, "pitch_cmd_deg": 0.6},
            {"sample_index": 11.0, "sim_time_s": 100.2, "vs_mps": -5.1, "pitch_cmd_deg": 0.6},
            {"sample_index": 12.0, "sim_time_s": 100.7, "vs_mps": -3.8, "pitch_cmd_deg": 0.5},
        ]
        self.assertEqual(len(_arrest_delay_seconds(rows, 10)), 2)
        self.assertAlmostEqual(_arrest_delay_seconds(rows, 10)[0], 0.7)
        self.assertAlmostEqual(_arrest_delay_seconds(rows, 10)[1], 0.5)

    def test_geometric_mode_requires_explicit_opt_in(self) -> None:
        record = {
            "phase": "INTERCEPT",
            "guidance": {
                "vertical_mode": "intercept_geometric_glideslope",
                "geometric_target_vs_mps": -5.0,
                "intercept_capture_error_m": -4.0,
            },
            "state": {"vertical_speed_mps": -5.5, "q_deg_s": 0.1},
            "command": {"pitch_cmd_deg": 0.5},
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "telemetry.jsonl"
            path.write_text(json.dumps(record) + "\n", encoding="utf-8")
            self.assertEqual([], _load_rows(path))
            rows = _load_rows(path, ("intercept_geometric_glideslope",))
        self.assertEqual(1, len(rows))
        self.assertEqual(-5.0, rows[0]["target_vs_mps"])
        self.assertEqual(-4.0, rows[0]["capture_error_m"])

    def test_approach_mode_reads_live_elevator_command_only_when_requested(self) -> None:
        record = {
            "phase": "APPROACH",
            "guidance": {
                "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
                "glideslope_target_vs_mps": -3.2,
                "geometric_altitude_error_m": 12.0,
            },
            "state": {"vertical_speed_mps": -3.6, "q_deg_s": 0.2},
            "command": {"elevator_cmd_g": 0.4},
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "telemetry.jsonl"
            path.write_text(json.dumps(record) + "\n", encoding="utf-8")
            self.assertEqual([], _load_rows(path))
            rows = _load_rows(
                path,
                ("glideslope_vs_hold_blended_geometry",),
                ("APPROACH",),
            )
        self.assertEqual(1, len(rows))
        self.assertEqual(0.4, rows[0]["pitch_cmd_deg"])
        self.assertEqual(-3.2, rows[0]["target_vs_mps"])
        self.assertEqual(12.0, rows[0]["capture_error_m"])


if __name__ == "__main__":
    unittest.main()
