from __future__ import annotations

import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from scripts import run_strict_pid_candidate_sweep as strict_sweep


class StrictPidRuntimeRecoveryTests(unittest.TestCase):
    def test_transaction_adds_a_child_sweep_directory_when_none_is_requested(self) -> None:
        out_dir = strict_sweep.RUNS_ROOT / "test_transaction_out_dir"

        args = strict_sweep._with_transaction_sweep_out_dir(out_dir, ["--limit", "1"])

        self.assertEqual(args[:2], ["--limit", "1"])
        self.assertEqual(args[-2], "--out-dir")
        self.assertEqual(Path(args[-1]), (out_dir / "sweep").resolve())

    def test_transaction_preserves_an_explicit_child_sweep_directory(self) -> None:
        explicit = strict_sweep.RUNS_ROOT / "explicit_sweep"

        args = strict_sweep._with_transaction_sweep_out_dir(
            strict_sweep.RUNS_ROOT / "test_transaction_out_dir",
            ["--out-dir", str(explicit), "--limit", "1"],
        )

        self.assertEqual(args, ["--out-dir", str(explicit), "--limit", "1"])

    def test_result_artifact_uses_the_explicit_child_sweep_directory(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            live_sweep = root / "live_sweep"
            live_sweep.mkdir()
            (live_sweep / "profile_results.json").write_text("[]", encoding="utf-8")

            result = strict_sweep._sweep_result_artifact(
                root,
                ["--out-dir", str(live_sweep)],
            )

        self.assertTrue(result["available"])
        self.assertEqual(Path(result["path"]), live_sweep / "profile_results.json")

    def test_recovery_restores_interrupted_profile_and_reloads_scripts(self) -> None:
        with tempfile.TemporaryDirectory(dir=str(strict_sweep.RUNS_ROOT)) as tmp:
            root = Path(tmp)
            backup_dir = root / "runtime_profile_backup"
            backup_dir.mkdir()
            (backup_dir / "manifest.json").write_text("{}", encoding="utf-8")
            journal = root / ".active_strict_runtime_profile.json"
            journal.write_text(json.dumps({"backup_dir": str(backup_dir)}), encoding="utf-8")

            with mock.patch.object(strict_sweep, "ACTIVE_RUNTIME_JOURNAL", journal), mock.patch.object(
                strict_sweep, "restore_runtime_profile", return_value={"ok": True}
            ) as restore, mock.patch.object(
                strict_sweep,
                "_run",
                return_value=subprocess.CompletedProcess([], 0),
            ) as runner:
                result = strict_sweep._recover_interrupted_runtime(journal)

        self.assertTrue(result["recovered"])
        restore.assert_called_once_with(backup_dir.resolve())
        self.assertEqual(runner.call_count, 1)
        self.assertFalse(journal.exists())

    def test_pre_apply_journal_is_removed_without_restoring(self) -> None:
        with tempfile.TemporaryDirectory(dir=str(strict_sweep.RUNS_ROOT)) as tmp:
            root = Path(tmp)
            journal = root / ".active_strict_runtime_profile.json"
            journal.write_text(json.dumps({"backup_dir": str(root / "missing_backup")}), encoding="utf-8")

            with mock.patch.object(strict_sweep, "restore_runtime_profile") as restore:
                result = strict_sweep._recover_interrupted_runtime(journal)

        self.assertFalse(result["recovered"])
        self.assertEqual(result["reason"], "pre_apply_journal_cleared")
        restore.assert_not_called()
        self.assertFalse(journal.exists())

    def test_recovery_tolerates_parent_cleanup_racing_journal_removal(self) -> None:
        with tempfile.TemporaryDirectory(dir=str(strict_sweep.RUNS_ROOT)) as tmp:
            root = Path(tmp)
            backup_dir = root / "runtime_profile_backup"
            backup_dir.mkdir()
            (backup_dir / "manifest.json").write_text("{}", encoding="utf-8")
            journal = root / ".active_strict_runtime_profile.json"
            journal.write_text(json.dumps({"backup_dir": str(backup_dir)}), encoding="utf-8")

            with mock.patch.object(strict_sweep, "ACTIVE_RUNTIME_JOURNAL", journal), mock.patch.object(
                strict_sweep, "restore_runtime_profile", return_value={"ok": True}
            ), mock.patch.object(
                strict_sweep,
                "_run",
                return_value=subprocess.CompletedProcess([], 0),
            ), mock.patch.object(Path, "unlink", autospec=True) as unlink:
                result = strict_sweep._recover_interrupted_runtime(journal)

        self.assertTrue(result["recovered"])
        unlink.assert_called_once_with(journal, missing_ok=True)
