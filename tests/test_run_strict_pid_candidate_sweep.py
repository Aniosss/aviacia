from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from scripts import run_strict_pid_candidate_sweep as strict


class StrictSweepRecoveryTests(unittest.TestCase):
    def test_strict_sweep_defaults_to_real_time_simulation(self) -> None:
        self.assertEqual(
            strict._with_strict_sim_speed(["--scenarios", "scenario.json"]),
            ["--scenarios", "scenario.json", "--development-sim-speed", "1"],
        )

    def test_strict_sweep_rejects_accelerated_simulation(self) -> None:
        with self.assertRaisesRegex(ValueError, "require --development-sim-speed 1"):
            strict._with_strict_sim_speed(["--development-sim-speed", "2"])

    def test_reload_retries_transient_xppython_endpoint_gap(self) -> None:
        with (
            mock.patch.object(
                strict,
                "_reload_scripts",
                side_effect=[
                    subprocess.CompletedProcess([], 2),
                    subprocess.CompletedProcess([], 0),
                ],
            ) as reload_scripts,
            mock.patch.object(strict.time, "sleep") as sleep,
        ):
            result, attempts = strict._reload_scripts_with_retry()

        self.assertEqual(result.returncode, 0)
        self.assertEqual(attempts, 2)
        self.assertEqual(reload_scripts.call_count, 2)
        sleep.assert_called_once_with(strict.RELOAD_RETRY_DELAY_S)

    def test_recovery_terminates_only_journaled_sweep_then_releases_bridge(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            backup = root / "runs" / "backup"
            backup.mkdir(parents=True)
            (backup / "manifest.json").write_text("{}", encoding="utf-8")
            journal = root / "active.json"
            journal.write_text(
                json.dumps({"backup_dir": str(backup), "state": "sweep_running", "sweep_pid": 4242}),
                encoding="utf-8",
            )

            with (
                mock.patch.object(strict, "RUNS_ROOT", root / "runs"),
                mock.patch.object(
                    strict,
                    "_windows_terminate_process_tree",
                    return_value={"method": "winapi_process_tree", "terminated_pids": [4242], "skipped_pids": []},
                ) as terminate,
                mock.patch.object(strict, "restore_runtime_profile", return_value={"ok": True}) as restore,
                mock.patch.object(strict, "_reload_scripts", return_value=subprocess.CompletedProcess([], 0)),
                mock.patch.object(strict, "send_fault_payload", return_value={"ok": True}) as release,
            ):
                result = strict._recover_interrupted_runtime(journal)

        self.assertTrue(result["recovered"])
        self.assertEqual(result["terminated_sweep"]["pid"], 4242)
        self.assertTrue(result["terminated_sweep"]["attempted"])
        self.assertEqual(release.call_count, 2)
        restore.assert_called_once_with(backup)
        self.assertFalse(journal.exists())
        terminate.assert_called_once_with(4242)

    def test_recovery_without_recorded_pid_does_not_terminate_any_process(self) -> None:
        result = strict._terminate_recorded_sweep({"state": "active"})

        self.assertFalse(result["attempted"])
        self.assertEqual(result["reason"], "no_recorded_sweep_pid")

    def test_windows_pid_probe_uses_winapi_without_tasklist(self) -> None:
        with mock.patch.object(strict.os, "name", "nt"), mock.patch.object(
            strict, "_windows_pid_is_running", return_value=True
        ) as probe, mock.patch.object(strict.subprocess, "run") as tasklist:
            self.assertTrue(strict._pid_is_running(4242))

        probe.assert_called_once_with(4242)
        tasklist.assert_not_called()

    def test_windows_tree_recovery_uses_winapi_without_taskkill(self) -> None:
        with (
            mock.patch.object(strict.os, "name", "nt"),
            mock.patch.object(
                strict,
                "_windows_terminate_process_tree",
                return_value={"method": "winapi_process_tree", "terminated_pids": [4242], "skipped_pids": []},
            ) as terminate,
            mock.patch.object(strict, "_run") as shell_command,
        ):
            result = strict._terminate_recorded_sweep({"sweep_pid": 4242})

        self.assertTrue(result["attempted"])
        self.assertEqual(result["method"], "winapi_process_tree")
        terminate.assert_called_once_with(4242)
        shell_command.assert_not_called()

    def test_hidden_console_flag_is_enabled_on_windows(self) -> None:
        with mock.patch.object(strict.os, "name", "nt"), mock.patch.object(
            strict.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True
        ):
            self.assertEqual(strict._hidden_console_creationflags(), 0x08000000)

    def test_uses_pythonw_for_windows_background_children(self) -> None:
        with mock.patch.object(strict.os, "name", "nt"), mock.patch.object(strict.Path, "is_file", return_value=True):
            self.assertTrue(strict._background_python_executable().lower().endswith("pythonw.exe"))

    def test_helper_commands_are_hidden_on_windows(self) -> None:
        with (
            mock.patch.object(strict.os, "name", "nt"),
            mock.patch.object(strict.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True),
            mock.patch.object(strict, "_hidden_console_startupinfo", return_value="hidden-startupinfo"),
            mock.patch.object(strict.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run,
        ):
            strict._run(["helper.exe"])

        self.assertEqual(run.call_args.kwargs["creationflags"], 0x08000000)
        self.assertEqual(run.call_args.kwargs["startupinfo"], "hidden-startupinfo")

    def test_long_running_sweep_is_detached_and_logs_without_a_console(self) -> None:
        with (
            mock.patch.object(strict.os, "name", "nt"),
            mock.patch.object(strict.subprocess, "DETACHED_PROCESS", 0x00000008, create=True),
            mock.patch.object(strict.subprocess, "CREATE_NEW_PROCESS_GROUP", 0x00000200, create=True),
            mock.patch.object(strict.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True),
        ):
            self.assertEqual(strict._detached_background_creationflags(), 0x08000208)

    def test_orphan_watchdog_leaves_normal_owner_cleanup_alone(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            result = strict.run_orphan_watchdog(
                101,
                202,
                root / "backup",
                root / "transaction",
                root / "missing.json",
                max_checks=0,
            )
            started = json.loads(
                (root / "transaction" / "strict_runtime_orphan_watchdog.started.json").read_text(encoding="utf-8")
            )

        self.assertTrue(result["ok"])
        self.assertFalse(result["recovered"])
        self.assertEqual(result["reason"], "owner_cleanup_completed")
        self.assertEqual(started["parent_pid"], 101)
        self.assertEqual(started["sweep_pid"], 202)

    def test_watchdog_breakaway_falls_back_without_losing_diagnostics(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            transaction = root / "transaction"

            class FakeProcess:
                pid = 6161

            requested_flags = (
                subprocess.DETACHED_PROCESS
                | subprocess.CREATE_NEW_PROCESS_GROUP
                | subprocess.CREATE_BREAKAWAY_FROM_JOB
                | 0x08000000
            )
            fallback_flags = subprocess.DETACHED_PROCESS | subprocess.CREATE_NEW_PROCESS_GROUP | 0x08000000
            with mock.patch.object(strict.os, "name", "nt"), mock.patch.object(
                strict.subprocess,
                "Popen",
                side_effect=[OSError("job breakaway denied"), FakeProcess()],
            ) as popen, mock.patch.object(strict, "_hidden_console_startupinfo", return_value="hidden-startupinfo"):
                result = strict._launch_orphan_watchdog(101, 202, root / "backup", transaction)
            log_text = (transaction / "strict_runtime_orphan_watchdog.log").read_text(encoding="utf-8")

        self.assertEqual(result["pid"], 6161)
        self.assertTrue(result["breakaway_requested"])
        self.assertFalse(result["breakaway_applied"])
        self.assertEqual(popen.call_args_list[0].kwargs["creationflags"], requested_flags)
        self.assertEqual(popen.call_args_list[1].kwargs["creationflags"], fallback_flags)
        self.assertEqual(popen.call_args_list[0].kwargs["startupinfo"], "hidden-startupinfo")
        self.assertEqual(popen.call_args_list[1].kwargs["startupinfo"], "hidden-startupinfo")
        self.assertIn("retrying without CREATE_BREAKAWAY_FROM_JOB", log_text)

    def test_orphan_watchdog_cli_runs_without_an_import_path_dependency(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            completed = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(strict.ROOT / "scripts" / "strict_runtime_orphan_watchdog.py"),
                    "--parent-pid",
                    "101",
                    "--sweep-pid",
                    "202",
                    "--backup-dir",
                    str(root / "backup"),
                    "--owner-out-dir",
                    str(root / "transaction"),
                    "--journal-path",
                    str(root / "missing.json"),
                ],
                cwd=str(strict.ROOT),
                text=True,
                capture_output=True,
                check=False,
            )

        self.assertEqual(completed.returncode, 0, completed.stderr)
        result = json.loads(completed.stdout)
        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "owner_cleanup_completed")

    def test_orphan_watchdog_does_not_restore_while_owner_is_alive(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            backup = root / "backup"
            owner_out_dir = root / "transaction"
            journal = root / "active.json"
            journal.write_text(
                json.dumps(
                    {
                        "state": "sweep_running",
                        "owner_pid": 101,
                        "sweep_pid": 202,
                        "backup_dir": str(backup.resolve()),
                        "owner_out_dir": str(owner_out_dir.resolve()),
                    }
                ),
                encoding="utf-8",
            )
            with mock.patch.object(strict, "_pid_is_running", return_value=True), mock.patch.object(
                strict, "restore_runtime_profile"
            ) as restore:
                result = strict.run_orphan_watchdog(
                    101,
                    202,
                    backup,
                    owner_out_dir,
                    journal,
                    max_checks=0,
                )

        self.assertTrue(result["ok"])
        self.assertFalse(result["recovered"])
        self.assertEqual(result["reason"], "owner_still_running")
        restore.assert_not_called()

    def test_orphan_watchdog_terminates_orphan_sweep_before_restore(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            backup = root / "backup"
            owner_out_dir = root / "transaction"
            journal = root / "active.json"
            journal.write_text(
                json.dumps(
                    {
                        "state": "sweep_running",
                        "owner_pid": 101,
                        "sweep_pid": 202,
                        "backup_dir": str(backup.resolve()),
                        "owner_out_dir": str(owner_out_dir.resolve()),
                    }
                ),
                encoding="utf-8",
            )
            with (
                mock.patch.object(strict, "_pid_is_running", side_effect=[False, True, False]),
                mock.patch.object(
                    strict,
                    "_terminate_recorded_sweep",
                    return_value={"attempted": True, "pid": 202, "terminated_pids": [202]},
                ) as terminate,
                mock.patch.object(strict, "_release_bridge_controls", return_value={"ok": True}) as release,
                mock.patch.object(strict, "restore_runtime_profile", return_value={"ok": True}) as restore,
                mock.patch.object(strict, "_reload_scripts", return_value=subprocess.CompletedProcess([], 0)),
            ):
                result = strict.run_orphan_watchdog(101, 202, backup, owner_out_dir, journal)

        self.assertTrue(result["ok"])
        self.assertTrue(result["recovered"])
        self.assertEqual(result["reason"], "orphan_owner_recovered_after_sweep_termination")
        self.assertEqual(result["terminated_sweep"]["pid"], 202)
        terminate.assert_called_once()
        release.assert_called_once_with()
        restore.assert_called_once_with(backup)
        self.assertFalse(journal.exists())


class StrictSweepTransactionTests(unittest.TestCase):
    def test_plugin_override_materializes_matching_runtime_authority(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            source = root / "controller.json"
            manifest = root / "profiles.json"
            source.write_text(json.dumps({"plugin": {"pitch_hold_kp": 0.18, "send_rate_hz": 20.0}}), encoding="utf-8")
            manifest.write_text(
                json.dumps(
                    {
                        "profiles": [
                            {
                                "name": "pitch_soft",
                                "base_config": str(source),
                                "overrides": {"plugin.pitch_hold_kp": 0.15},
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )

            effective_controller, effective_runtime, authority = strict._candidate_runtime_authority(
                root / "out",
                source,
                root / "runtime.json",
                ["--profiles", str(manifest), "--only-profile", "pitch_soft"],
            )

            controller_payload = json.loads(effective_controller.read_text(encoding="utf-8"))
            runtime_payload = json.loads(effective_runtime.read_text(encoding="utf-8"))

        self.assertEqual(authority["mode"], "candidate_plugin_runtime")
        self.assertEqual(controller_payload["plugin"]["pitch_hold_kp"], 0.15)
        self.assertEqual(runtime_payload["pitch_hold_kp"], 0.15)
        self.assertEqual(runtime_payload, controller_payload["plugin"])

    def test_plugin_override_rejects_multi_profile_runtime_transaction(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            source = root / "controller.json"
            manifest = root / "profiles.json"
            source.write_text(json.dumps({"plugin": {"pitch_hold_kp": 0.18}}), encoding="utf-8")
            manifest.write_text(
                json.dumps(
                    {
                        "profiles": [
                            {"name": "a", "base_config": str(source), "overrides": {"plugin.pitch_hold_kp": 0.15}},
                            {"name": "b", "base_config": str(source), "overrides": {"plugin.pitch_hold_kp": 0.12}},
                        ]
                    }
                ),
                encoding="utf-8",
            )

            with self.assertRaisesRegex(ValueError, "require exactly one --only-profile"):
                strict._candidate_runtime_authority(
                    root / "out",
                    source,
                    root / "runtime.json",
                    ["--profiles", str(manifest)],
                )

    def test_dry_run_materializes_inner_sweep_without_runtime_mutation(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "transaction"
            controller = root / "controller.json"
            runtime = root / "runtime.json"
            controller.write_text("{}", encoding="utf-8")
            runtime.write_text("{}", encoding="utf-8")

            with (
                mock.patch.object(strict, "ACTIVE_RUNTIME_JOURNAL", root / "active.json"),
                mock.patch.object(strict, "_recover_interrupted_runtime") as recover,
                mock.patch.object(strict, "apply_runtime_profile") as apply,
                mock.patch.object(strict, "restore_runtime_profile") as restore,
                mock.patch.object(strict, "_reload_scripts") as reload_scripts,
                mock.patch.object(strict.subprocess, "Popen") as popen,
                mock.patch.object(strict, "_run", return_value=subprocess.CompletedProcess([], 0)) as run,
            ):
                result = strict.run_strict_sweep(
                    out_dir,
                    controller,
                    runtime,
                    root / "xplane",
                    ["--scenarios", "scenario.json"],
                    dry_run=True,
                )

        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "dry_run_completed")
        self.assertEqual(result["interrupted_runtime_recovery"]["reason"], "skipped_dry_run")
        self.assertFalse(result["runtime_profile_applied"])
        self.assertFalse(result["runtime_profile_restored"])
        command = run.call_args.args[0]
        self.assertIn("--dry-run", command)
        self.assertIn("--development-sim-speed", command)
        self.assertEqual(command[command.index("--development-sim-speed") + 1], "1")
        recover.assert_not_called()
        apply.assert_not_called()
        restore.assert_not_called()
        reload_scripts.assert_not_called()
        popen.assert_not_called()

    def test_live_sweep_pid_is_journaled_until_restore(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "transaction"
            controller = root / "controller.json"
            runtime = root / "runtime.json"
            controller.write_text("{}", encoding="utf-8")
            runtime.write_text("{}", encoding="utf-8")

            class FakeProcess:
                pid = 5151

                def wait(self) -> int:
                    return 0

            journals: list[dict[str, object]] = []

            def record_journal(_path: Path, payload: dict[str, object]) -> None:
                journals.append(dict(payload))

            with (
                mock.patch.object(strict, "ACTIVE_RUNTIME_JOURNAL", root / "active.json"),
                mock.patch.object(strict, "_recover_interrupted_runtime", return_value={"recovered": False}),
                mock.patch.object(strict, "apply_runtime_profile", return_value={"ok": True}),
                mock.patch.object(strict, "restore_runtime_profile", return_value={"ok": True}),
                mock.patch.object(strict, "_run", return_value=subprocess.CompletedProcess([], 0)),
                mock.patch.object(strict, "_reload_scripts", return_value=subprocess.CompletedProcess([], 0)),
                mock.patch.object(strict, "_telemetry_preflight", return_value={"ok": True, "probe": {"packet_count": 3}}),
                mock.patch.object(strict, "_write_runtime_journal", side_effect=record_journal),
                mock.patch.object(strict.subprocess, "Popen", return_value=FakeProcess()) as popen,
                mock.patch.object(strict, "_launch_orphan_watchdog", return_value={"pid": 6161}) as watchdog,
            ):
                result = strict.run_strict_sweep(
                    out_dir,
                    controller,
                    runtime,
                    root / "xplane",
                    ["--scenarios", "scenario.json"],
                    allow_runtime_reload=True,
                )

        self.assertTrue(result["ok"])
        self.assertFalse(result["sweep_result_artifact"]["available"])
        self.assertEqual(result["sweep_result_artifact"]["reason"], "profile_results_missing")
        self.assertEqual(result["sweep_pid"], 5151)
        self.assertEqual(result["sweep_log_path"], str((out_dir / "strict_child_sweep.log").resolve()))
        self.assertEqual(result["orphan_watchdog"]["pid"], 6161)
        watchdog.assert_called_once()
        launched_command = popen.call_args.args[0]
        self.assertEqual(
            launched_command[launched_command.index("--development-sim-speed") + 1],
            "1",
        )
        self.assertIn(
            {
                "state": "sweep_running",
                "owner_pid": strict.os.getpid(),
                "owner_out_dir": str(out_dir.resolve()),
                "backup_dir": str((out_dir / "runtime_profile_backup").resolve()),
                "sweep_pid": 5151,
            },
            journals,
        )
        self.assertEqual(
            popen.call_args.kwargs["creationflags"],
            strict._detached_background_creationflags(),
        )
        self.assertTrue(popen.call_args.kwargs["close_fds"])

    def test_telemetry_preflight_failure_does_not_start_candidate_sweep(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "transaction"
            controller = root / "controller.json"
            runtime = root / "runtime.json"
            controller.write_text("{}", encoding="utf-8")
            runtime.write_text("{}", encoding="utf-8")

            with (
                mock.patch.object(strict, "ACTIVE_RUNTIME_JOURNAL", root / "active.json"),
                mock.patch.object(strict, "_recover_interrupted_runtime", return_value={"recovered": False}),
                mock.patch.object(strict, "apply_runtime_profile", return_value={"ok": True}),
                mock.patch.object(strict, "restore_runtime_profile", return_value={"ok": True}) as restore,
                mock.patch.object(strict, "_run", return_value=subprocess.CompletedProcess([], 0)),
                mock.patch.object(strict, "_reload_scripts", return_value=subprocess.CompletedProcess([], 0)),
                mock.patch.object(strict, "_telemetry_preflight", return_value={"ok": False, "probe": {"packet_count": 0}}),
                mock.patch.object(strict.subprocess, "Popen") as popen,
            ):
                result = strict.run_strict_sweep(
                    out_dir,
                    controller,
                    runtime,
                    root / "xplane",
                    ["--scenarios", "scenario.json"],
                    allow_runtime_reload=True,
                )

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "telemetry_preflight_failed")
        self.assertEqual(result["telemetry_preflight"]["probe"]["packet_count"], 0)
        popen.assert_not_called()
        restore.assert_called_once_with(out_dir / "runtime_profile_backup")

    def test_runtime_apply_failure_is_recorded_without_starting_sweep(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "transaction"
            controller = root / "controller.json"
            runtime = root / "runtime.json"
            controller.write_text("{}", encoding="utf-8")
            runtime.write_text("{}", encoding="utf-8")
            with (
                mock.patch.object(strict, "ACTIVE_RUNTIME_JOURNAL", root / "active.json"),
                mock.patch.object(strict, "_recover_interrupted_runtime", return_value={"recovered": False}),
                mock.patch.object(strict, "apply_runtime_profile", side_effect=ValueError("authority mismatch")),
                mock.patch.object(strict.subprocess, "Popen") as popen,
            ):
                result = strict.run_strict_sweep(
                    out_dir,
                    controller,
                    runtime,
                    root / "xplane",
                    ["--scenarios", "scenario.json"],
                    allow_runtime_reload=True,
                )

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "runtime_apply_failed")
        self.assertIn("authority mismatch", result["runtime_apply_error"])
        self.assertFalse(result["runtime_profile_applied"])
        popen.assert_not_called()

    def test_live_sweep_does_not_reload_without_explicit_authorization(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "transaction"
            controller = root / "controller.json"
            runtime = root / "runtime.json"
            controller.write_text("{}", encoding="utf-8")
            runtime.write_text("{}", encoding="utf-8")

            with (
                mock.patch.object(strict, "ACTIVE_RUNTIME_JOURNAL", root / "active.json"),
                mock.patch.object(strict, "_recover_interrupted_runtime") as recover,
                mock.patch.object(strict, "apply_runtime_profile") as apply,
                mock.patch.object(
                    strict,
                    "check_runtime",
                    return_value={"ok": False, "active_targets": [{"contract": {"status": "failed"}}]},
                ) as check_runtime,
                mock.patch.object(strict, "_reload_scripts") as reload_scripts,
                mock.patch.object(strict.subprocess, "Popen") as popen,
            ):
                result = strict.run_strict_sweep(
                    out_dir,
                    controller,
                    runtime,
                    root / "xplane",
                    ["--scenarios", "scenario.json"],
                )

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "runtime_reload_not_authorized")
        self.assertFalse(result["runtime_preflight"]["ok"])
        self.assertFalse(result["runtime_profile_applied"])
        recover.assert_not_called()
        apply.assert_not_called()
        check_runtime.assert_called_once_with(controller, runtime, strict.REPO_BRIDGE_CONFIG, root / "xplane")
        reload_scripts.assert_not_called()
        popen.assert_not_called()


if __name__ == "__main__":
    unittest.main()
