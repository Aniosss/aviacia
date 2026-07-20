from __future__ import annotations

from pathlib import Path
import tempfile
import unittest
from unittest import mock

from scripts.analyze_run import analyze_run_directory


class AnalyzeRunDirectoryTests(unittest.TestCase):
    def test_xppython_collection_uses_quality_and_pid_diagnosis(self) -> None:
        quality = {
            "accepted": False,
            "tz_acceptance": {"accepted": False},
            "flags": [],
            "warnings": [],
            "threshold_violations": ["threshold_lateral_deviation_out_of_window"],
            "threshold": {"lateral_deviation_m": 20.0},
        }
        with tempfile.TemporaryDirectory() as temp_dir:
            run_dir = Path(temp_dir)
            with mock.patch("scripts.analyze_run.check_collection", return_value=[quality]):
                report = analyze_run_directory(run_dir)

            self.assertEqual(report["transport"], "xppython_udp_collection")
            self.assertEqual(report["quality"], quality)
            self.assertTrue((run_dir / "report.md").exists())

    def test_xppython_episode_with_telemetry_jsonl_uses_collection_schema(self) -> None:
        quality = {
            "accepted": False,
            "tz_acceptance": {"accepted": False},
            "flags": [],
            "warnings": [],
            "threshold_violations": [],
            "threshold": {},
        }
        with tempfile.TemporaryDirectory() as temp_dir:
            run_dir = Path(temp_dir)
            (run_dir / "telemetry.jsonl").write_text(
                '{"scenario": {"name": "unit"}, "phase": "APPROACH", "state": {}}\n',
                encoding="utf-8",
            )
            with mock.patch("scripts.analyze_run.check_scenario", return_value=quality) as check:
                report = analyze_run_directory(run_dir)

            check.assert_called_once()
            self.assertEqual(report["transport"], "xppython_udp_collection")
            self.assertEqual(report["quality"], quality)


if __name__ == "__main__":
    unittest.main()
