from __future__ import annotations

import unittest
from unittest import mock

from scripts import run_neural_pid_v1_collection_batch as collection_batch
from scripts import run_tz_acceptance as acceptance


class WindowsHiddenChildTests(unittest.TestCase):
    def test_collection_batch_uses_no_window_flag_on_windows(self) -> None:
        with (
            mock.patch.object(collection_batch.os, "name", "nt"),
            mock.patch.object(collection_batch.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True),
        ):
            self.assertEqual(collection_batch._hidden_console_creationflags(), 0x08000000)

    def test_collection_batch_prefers_pythonw_for_inner_jobs_on_windows(self) -> None:
        with mock.patch.object(collection_batch.os, "name", "nt"), mock.patch.object(
            collection_batch.Path, "is_file", return_value=True
        ):
            self.assertTrue(collection_batch._background_python_executable().lower().endswith("pythonw.exe"))

    def test_acceptance_runner_uses_no_window_flag_on_windows(self) -> None:
        with (
            mock.patch.object(acceptance.os, "name", "nt"),
            mock.patch.object(acceptance.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True),
        ):
            self.assertEqual(acceptance._hidden_console_creationflags(), 0x08000000)

    def test_acceptance_runner_prefers_pythonw_for_inner_jobs_on_windows(self) -> None:
        with mock.patch.object(acceptance.os, "name", "nt"), mock.patch.object(
            acceptance.Path, "is_file", return_value=True
        ):
            self.assertTrue(acceptance._background_python_executable().lower().endswith("pythonw.exe"))


if __name__ == "__main__":
    unittest.main()
