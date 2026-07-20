from __future__ import annotations

import unittest
from unittest import mock
from pathlib import Path
from unittest import mock

from scripts import run_g011_coverage_case as coverage
from scripts.run_g011_coverage_case import build_command
from scripts import run_g011_coverage_case as coverage


class RunG011CoverageCaseTests(unittest.TestCase):
    def test_uses_pythonw_for_windows_strict_child_when_available(self) -> None:
        with (
            mock.patch.object(coverage.os, "name", "nt"),
            mock.patch.object(coverage.Path, "is_file", return_value=True),
        ):
            self.assertTrue(coverage._background_python_executable().lower().endswith("pythonw.exe"))

    def test_hidden_console_flag_is_enabled_on_windows(self) -> None:
        with mock.patch.object(coverage.os, "name", "nt"), mock.patch.object(
            coverage.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True
        ):
            self.assertEqual(coverage._hidden_console_creationflags(), 0x08000000)

    def test_command_uses_exact_static_profile_and_diagnostic_suite_row(self) -> None:
        command = build_command(
            {"controller_config": "config/k04.json", "library_profile": "stabilizer_k04"},
            suite=Path("suite.json"), profiles=Path("profiles.json"), index=7, out_dir=Path("runs/out"),
            replicates=3, screening_replicates=1,
        )

        self.assertIn("config/k04.json", command)
        self.assertEqual(command[command.index("--only-profile") + 1], "stabilizer_k04")
        self.assertEqual(command[command.index("--replicates") + 1], "3")
        self.assertIn("--require-strict-tz", command)
        self.assertIn("--disable-large-offset-profile-routing", command)

    def test_gear_uses_baseline_transport_profile_for_shield_only_execution(self) -> None:
        command = build_command(
            {"controller_config": "config/baseline.json", "library_profile": None},
            suite=Path("suite.json"), profiles=Path("profiles.json"), index=20, out_dir=Path("runs/out"),
            replicates=1, screening_replicates=1,
        )

        self.assertEqual(command[command.index("--only-profile") + 1], "baseline_frozen_identity")


if __name__ == "__main__":
    unittest.main()
