from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_high_path_recovery_timeline import analyze_timeline


def _record(*, ra: float, distance: float, active: bool, gerr: float) -> dict:
    return {
        "phase": "APPROACH",
        "sim_time_s": 1000.0 - distance / 100.0,
        "state": {
            "weight_on_wheels": 0,
            "radio_altitude_m": ra,
            "distance_to_threshold_m": distance,
            "glideslope_deviation_dots": 0.0,
            "vertical_speed_mps": -4.0,
        },
        "guidance": {
            "geometric_altitude_error_m": gerr,
            "glideslope_target_vs_mps": -4.0,
            "intercept_high_path_recovery_active": float(active),
            "intercept_high_path_recovery_extra_descent_mps": 0.2 if active else 0.0,
        },
    }


class HighPathRecoveryTimelineTests(unittest.TestCase):
    def test_identifies_late_reentry_with_terminal_high_path_residual(self) -> None:
        records = [
            _record(ra=150.0, distance=2000.0, active=True, gerr=-10.0),
            _record(ra=100.0, distance=1200.0, active=True, gerr=-4.0),
            _record(ra=80.0, distance=900.0, active=False, gerr=-2.0),
            _record(ra=50.0, distance=500.0, active=False, gerr=-6.5),
            _record(ra=40.0, distance=300.0, active=True, gerr=-9.0),
            _record(ra=30.0, distance=100.0, active=True, gerr=-11.0),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ticks.jsonl"
            path.write_text("\n".join(json.dumps(record) for record in records) + "\n", encoding="utf-8")
            report = analyze_timeline(path)

        self.assertEqual(report["diagnosis"], "terminal_reentry_after_release")
        self.assertEqual([event["kind"] for event in report["transitions"]], ["entry", "release", "entry"])
        self.assertEqual(report["transitions"][-1]["distance_to_threshold_m"], 300.0)

    def test_keeps_single_continuous_recovery_distinct_from_reentry(self) -> None:
        records = [
            _record(ra=150.0, distance=2000.0, active=True, gerr=-10.0),
            _record(ra=100.0, distance=1200.0, active=True, gerr=-5.0),
            _record(ra=30.0, distance=100.0, active=True, gerr=-3.0),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ticks.jsonl"
            path.write_text("\n".join(json.dumps(record) for record in records) + "\n", encoding="utf-8")
            report = analyze_timeline(path)

        self.assertEqual(report["diagnosis"], "continuous_or_single_entry_recovery")

    def test_reports_preterminal_abort_instead_of_fabricating_an_ra30_sample(self) -> None:
        records = [
            _record(ra=300.0, distance=6000.0, active=True, gerr=-12.0),
            _record(ra=190.0, distance=3150.0, active=True, gerr=-16.0),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ticks.jsonl"
            path.write_text("\n".join(json.dumps(record) for record in records) + "\n", encoding="utf-8")
            report = analyze_timeline(path)

        self.assertEqual(report["diagnosis"], "aborted_before_terminal_window")
        self.assertFalse(report["samples"]["terminal_sample_available"])


if __name__ == "__main__":
    unittest.main()
