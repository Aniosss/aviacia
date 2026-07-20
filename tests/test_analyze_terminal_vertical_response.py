from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_terminal_vertical_response import analyze_trace, build_report


def _record(ra: float, gs: float, gerr: float) -> dict:
    return {
        "phase": "APPROACH",
        "state": {
            "weight_on_wheels": 0,
            "radio_altitude_m": ra,
            "distance_to_threshold_m": ra * 10.0,
            "glideslope_deviation_dots": gs,
            "vertical_speed_mps": -4.0,
            "pitch_deg": -1.0,
            "indicated_airspeed_mps": 72.0,
        },
        "guidance": {
            "geometric_altitude_error_m": gerr,
            "glideslope_target_vs_mps": -4.0,
            "final_above_profile_guard_active": 0.0,
            "glideslope_ils_blend_effective": 0.08,
            "speed_target_mps": 75.0,
            "speed_error_mps": -1.5,
            "final_speed_schedule_active": 1.0,
            "final_speed_schedule_progress": 0.5,
        },
        "command": {"elevator_cmd_g": -0.5, "throttle_left_norm": 0.2, "throttle_right_norm": 0.4},
    }


class AnalyzeTerminalVerticalResponseTests(unittest.TestCase):
    def test_detects_terminal_high_path_residual(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            telemetry = Path(directory) / "ticks.jsonl"
            telemetry.write_text(
                "\n".join(
                    json.dumps(record)
                    for record in (
                        _record(100.0, 0.1, -10.0),
                        _record(30.0, -0.8, -8.0),
                        _record(25.0, -0.6, -9.0),
                    )
                )
                + "\n",
                encoding="utf-8",
            )
            trace = analyze_trace(telemetry)
            self.assertEqual(trace["diagnosis"], "terminal_high_path_residual")
            self.assertEqual(trace["samples"]["30"]["raw_ils_glideslope_dots"], -0.8)
            self.assertEqual(build_report([telemetry])["diagnosis_counts"], {"terminal_high_path_residual": 1})

    def test_detects_reference_divergence_when_geometry_is_centered(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            telemetry = Path(directory) / "ticks.jsonl"
            telemetry.write_text(
                "\n".join(json.dumps(record) for record in (_record(100.0, 0.0, 0.0), _record(30.0, 0.7, 1.0))) + "\n",
                encoding="utf-8",
            )
            self.assertEqual(analyze_trace(telemetry)["diagnosis"], "terminal_reference_divergence")

    def test_reports_geometric_residual_before_ils_deflection_grows(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            telemetry = Path(directory) / "ticks.jsonl"
            telemetry.write_text(
                "\n".join(
                    json.dumps(record)
                    for record in (_record(100.0, 0.1, -10.0), _record(30.0, 0.2, -8.0))
                )
                + "\n",
                encoding="utf-8",
            )

            self.assertEqual(analyze_trace(telemetry)["diagnosis"], "terminal_high_geometric_residual")

    def test_reads_xppython_exported_errors_schema_and_raw_target_vs(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            telemetry = Path(directory) / "ticks.jsonl"
            record = _record(30.0, 0.0, 0.0)
            record["state"].pop("glideslope_deviation_dots")
            record["guidance"].pop("geometric_altitude_error_m")
            record["guidance"].pop("glideslope_target_vs_mps")
            record["errors"] = {"glideslope_dots": -0.8, "geometric_error_m": -8.0}
            record["command"] = {"pitch_cmd_deg": -0.6}
            record["raw"] = "seq=1 gsvt=-4.20 gsvils=-3.80 gsvgeo=-4.05 gsbe=0.08"
            telemetry.write_text(json.dumps(record) + "\n", encoding="utf-8")

            sample = analyze_trace(telemetry)["samples"]["30"]

        self.assertEqual(sample["raw_ils_glideslope_dots"], -0.8)
        self.assertEqual(sample["geometric_altitude_error_m"], -8.0)
        self.assertEqual(sample["target_vs_mps"], -4.2)
        self.assertEqual(sample["ils_target_vs_mps"], -3.8)
        self.assertEqual(sample["geometric_target_vs_mps"], -4.05)
        self.assertEqual(sample["elevator_command"], -0.6)

    def test_infers_final_above_profile_guard_from_guidance_mode(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            telemetry = Path(directory) / "ticks.jsonl"
            record = _record(30.0, 0.0, -8.0)
            record["guidance"].pop("final_above_profile_guard_active")
            record["guidance"]["vertical_guidance_mode"] = "glideslope_vs_hold_final_above_guard"
            telemetry.write_text(json.dumps(record) + "\n", encoding="utf-8")

            sample = analyze_trace(telemetry)["samples"]["30"]

        self.assertEqual(sample["vertical_guidance_mode"], "glideslope_vs_hold_final_above_guard")
        self.assertTrue(sample["final_above_profile_guard_active"])

    def test_reports_preflare_energy_snapshot_and_preserves_zero_ils_value(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            telemetry = Path(directory) / "ticks.jsonl"
            telemetry.write_text(
                "\n".join(
                    json.dumps(record)
                    for record in (
                        _record(250.0, 0.0, -4.0),
                        _record(150.0, 0.6, -7.0),
                        _record(30.0, 0.9, -8.0),
                    )
                )
                + "\n",
                encoding="utf-8",
            )

            trace = analyze_trace(telemetry)

        at_250 = trace["samples"]["250"]
        self.assertEqual(at_250["raw_ils_glideslope_dots"], 0.0)
        self.assertAlmostEqual(at_250["commanded_throttle_norm"], 0.3)
        self.assertAlmostEqual(at_250["vertical_speed_tracking_error_mps"], 0.0)
        self.assertAlmostEqual(at_250["indicated_airspeed_kt"], 139.9568, places=3)
        self.assertEqual(at_250["speed_target_mps"], 75.0)
        self.assertEqual(at_250["speed_error_mps"], -1.5)
        self.assertTrue(at_250["final_speed_schedule_active"])
        self.assertEqual(at_250["final_speed_schedule_progress"], 0.5)
        self.assertEqual(
            trace["preflare_summary"]["first_raw_ils_deviation_at_or_above_0_5_dots"],
            {"radio_altitude_marker_m": 150.0, "raw_ils_glideslope_dots": 0.6},
        )
        self.assertEqual(trace["speed_schedule_summary"]["active_sample_count"], 3)
        self.assertEqual(trace["speed_schedule_summary"]["target_min_mps"], 75.0)
        self.assertEqual(trace["speed_schedule_summary"]["target_max_mps"], 75.0)
        self.assertEqual(trace["speed_schedule_summary"]["speed_error_mean_mps"], -1.5)
        self.assertEqual(trace["speed_schedule_summary"]["speed_error_rms_mps"], 1.5)


if __name__ == "__main__":
    unittest.main()
