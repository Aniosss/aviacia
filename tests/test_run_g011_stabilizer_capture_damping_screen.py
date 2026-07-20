from __future__ import annotations

import unittest
from pathlib import Path
from unittest import mock

from scripts import run_g011_stabilizer_capture_damping_screen as screen
from scripts.run_g011_stabilizer_capture_damping_screen import build_command


class RunG011StabilizerCaptureDampingScreenTests(unittest.TestCase):
    def test_uses_pythonw_for_windows_strict_child_when_available(self) -> None:
        with (
            mock.patch.object(screen.os, "name", "nt"),
            mock.patch.object(screen.Path, "is_file", return_value=True),
        ):
            self.assertTrue(screen._background_python_executable().lower().endswith("pythonw.exe"))

    def test_command_selects_every_training_case_and_uses_one_shared_screen(self) -> None:
        command = build_command(
            suite=Path("suite.json"),
            profiles=Path("profiles.json"),
            controller_config=Path("k04.json"),
            out_dir=Path("runs/out"),
            replicates=3,
            screening_replicates=1,
            max_seconds=300,
            dry_run=True,
        )

        self.assertIn("--dry-run", command)
        self.assertEqual(command[command.index("--limit") + 1], "0")
        self.assertNotIn("--only-profile", command)
        self.assertEqual(command[command.index("--replicates") + 1], "3")
        self.assertIn("--require-strict-tz", command)
        self.assertIn("--disable-large-offset-profile-routing", command)

    def test_validation_command_can_lock_to_the_shared_screening_winner(self) -> None:
        command = build_command(
            suite=Path("suite.json"),
            profiles=Path("profiles.json"),
            controller_config=Path("k04.json"),
            out_dir=Path("runs/out"),
            replicates=3,
            screening_replicates=3,
            max_seconds=300,
            dry_run=False,
            only_profile="k04_current_reference",
        )

        self.assertEqual(command[command.index("--only-profile") + 1], "k04_current_reference")
        self.assertEqual(command[command.index("--replicates") + 1], "3")
        self.assertEqual(command[command.index("--screening-replicates") + 1], "3")


if __name__ == "__main__":
    unittest.main()
