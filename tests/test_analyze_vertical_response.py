from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_vertical_response import (
    analyze_vertical_response,
    filter_records_by_phase,
    load_records,
)


class AnalyzeVerticalResponseTests(unittest.TestCase):
    def test_reports_arrest_lag_for_nose_up_during_sink(self) -> None:
        records = [
            {"seq": 10.0, "distance_to_threshold_m": 1000.0, "pitch_cmd_deg": 0.7, "vertical_speed_mps": -5.0, "pitch_deg": 0.0, "sink_guard_active": True, "high_path_recovery_active": False},
            {"seq": 20.0, "distance_to_threshold_m": 900.0, "pitch_cmd_deg": 0.8, "vertical_speed_mps": -5.3, "pitch_deg": 0.2, "sink_guard_active": True, "high_path_recovery_active": False},
            {"seq": 30.0, "distance_to_threshold_m": 800.0, "pitch_cmd_deg": 0.6, "vertical_speed_mps": -3.8, "pitch_deg": 0.5, "sink_guard_active": True, "high_path_recovery_active": False},
        ]

        report = analyze_vertical_response(records, max_lag_samples=3)

        self.assertEqual(report["nose_up_while_sinking_count"], 2)
        self.assertEqual(report["arrest_response_count"], 2)
        self.assertEqual(report["unresolved_within_horizon_count"], 0)
        self.assertEqual(report["response_lag_samples_median"], 1.5)

    def test_marks_missing_arrest_response_unresolved(self) -> None:
        records = [
            {"seq": 10.0, "distance_to_threshold_m": 1000.0, "pitch_cmd_deg": 0.8, "vertical_speed_mps": -5.0, "pitch_deg": 0.0, "sink_guard_active": True, "high_path_recovery_active": True},
            {"seq": 20.0, "distance_to_threshold_m": 900.0, "pitch_cmd_deg": 0.9, "vertical_speed_mps": -5.6, "pitch_deg": 0.2, "sink_guard_active": True, "high_path_recovery_active": True},
        ]

        report = analyze_vertical_response(records, max_lag_samples=1)

        self.assertEqual(report["arrest_response_count"], 0)
        self.assertEqual(report["unresolved_within_horizon_count"], 2)

    def test_phase_filter_excludes_spawn_transient_from_approach_diagnosis(self) -> None:
        records = [
            {"phase": "STARTUP_STABILIZE", "seq": 10.0},
            {"phase": "APPROACH", "seq": 20.0},
            {"phase": "INTERCEPT", "seq": 30.0},
            {"phase": "APPROACH", "seq": 40.0},
        ]

        filtered = filter_records_by_phase(records, {"APPROACH"})

        self.assertEqual([record["seq"] for record in filtered], [20.0, 40.0])

    def test_load_records_reads_current_live_tick_elevator_and_sequence_fields(self) -> None:
        payload = {
            "packet_sequence": 42,
            "phase": "APPROACH",
            "state": {"vertical_speed_mps": -4.5, "distance_to_threshold_m": 1200.0},
            "command": {"elevator_cmd_g": 0.75},
            "guidance": {"intercept_capture_sink_guard_active": False},
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "controller_ticks.jsonl"
            path.write_text(json.dumps(payload) + "\n", encoding="utf-8")
            records = load_records(path)

        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]["seq"], 42.0)
        self.assertEqual(records[0]["pitch_cmd_deg"], 0.75)


if __name__ == "__main__":
    unittest.main()
