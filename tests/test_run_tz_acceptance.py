from __future__ import annotations

import subprocess
import tempfile
import unittest
import json
from pathlib import Path
from unittest import mock

from scripts.run_tz_acceptance import acceptance_preflight, collection_command, run_acceptance
from scripts.tz_acceptance_suite import FROZEN_BASELINE_CONFIG, SUITE_PATH


class RunTzAcceptanceTests(unittest.TestCase):
    def test_preflight_requires_the_current_frozen_contract(self) -> None:
        result = acceptance_preflight()

        self.assertTrue(result["ok"])
        self.assertEqual(result["baseline"]["path"], FROZEN_BASELINE_CONFIG.relative_to(SUITE_PATH.parents[3]).as_posix())

    def test_dry_run_collect_command_is_hash_pinned_and_never_checks_live_plugin(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "acceptance"
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(out_dir, 120.0, execute=False, runner=fake_runner)

        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "dry_run_preflight_passed")
        self.assertEqual(len(commands), 1)
        self.assertIn("--dry-run", commands[0])
        self.assertIn(str(FROZEN_BASELINE_CONFIG), commands[0])

    def test_dry_run_can_validate_a_runtime_profile_without_applying_it(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "acceptance"
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            profile = Path("baselines") / "runtime_profile.json"
            result = run_acceptance(out_dir, 120.0, execute=False, runtime_profile=profile, runner=fake_runner)

        self.assertTrue(result["ok"])
        self.assertFalse(result["runtime_profile"]["applied"])
        self.assertIn("--plugin-config", commands[0])
        self.assertEqual(commands[0][commands[0].index("--plugin-config") + 1], str(profile))

    def test_live_flow_checks_plugin_then_collection_export_and_tz_gate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(Path(tmp) / "acceptance", 120.0, execute=True, runner=fake_runner)

        self.assertTrue(result["ok"])
        self.assertEqual(len(commands), 4)
        self.assertIn("reload_xppython_scripts.py", commands[0][2])
        self.assertIn("--fail-on-tz", commands[-1])

    @mock.patch("scripts.run_tz_acceptance.restore_runtime_profile")
    @mock.patch("scripts.run_tz_acceptance.apply_runtime_profile")
    def test_live_profile_is_reloaded_then_restored_even_after_success(self, apply_profile, restore_profile) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out_dir = root / "acceptance"
            profile = root / "runtime.json"
            profile.write_text("{}", encoding="utf-8")
            apply_profile.return_value = {"ok": True, "backup_dir": str(out_dir / "runtime_profile_backup")}
            restore_profile.return_value = {"ok": True}
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(
                out_dir,
                120.0,
                execute=True,
                runtime_profile=profile,
                runner=fake_runner,
                allow_runtime_reload=True,
            )

        self.assertTrue(result["ok"])
        self.assertTrue(result["runtime_profile"]["applied"])
        self.assertTrue(result["runtime_profile"]["restored"])
        self.assertEqual(len(commands), 5)
        self.assertIn("--execute", commands[0])
        self.assertIn("--fail-on-tz", commands[-2])
        self.assertIn("--execute", commands[-1])
        apply_profile.assert_called_once()
        restore_profile.assert_called_once_with(out_dir / "runtime_profile_backup")

    @mock.patch("scripts.run_tz_acceptance.restore_runtime_profile")
    @mock.patch("scripts.run_tz_acceptance.apply_runtime_profile")
    def test_live_profile_is_restored_when_collection_fails(self, apply_profile, restore_profile) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out_dir = root / "acceptance"
            profile = root / "runtime.json"
            profile.write_text("{}", encoding="utf-8")
            apply_profile.return_value = {"ok": True, "backup_dir": str(out_dir / "runtime_profile_backup")}
            restore_profile.return_value = {"ok": True}
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                returncode = 1 if "collect_xppython_scenarios.py" in command[2] else 0
                return subprocess.CompletedProcess(command, returncode)

            result = run_acceptance(
                out_dir,
                120.0,
                execute=True,
                runtime_profile=profile,
                runner=fake_runner,
                allow_runtime_reload=True,
            )

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "collection_failed")
        self.assertTrue(result["runtime_profile"]["restored"])
        self.assertTrue(any("export_xppython_collection.py" in command[2] for command in commands))
        restore_profile.assert_called_once_with(out_dir / "runtime_profile_backup")

    @mock.patch("scripts.run_tz_acceptance.apply_runtime_profile")
    def test_live_profile_requires_explicit_reload_authorization(self, apply_profile) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            profile = root / "runtime.json"
            profile.write_text("{}", encoding="utf-8")
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(
                root / "acceptance",
                120.0,
                execute=True,
                runtime_profile=profile,
                runner=fake_runner,
            )

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "runtime_reload_not_authorized")
        self.assertFalse(result["runtime_profile"]["reload_allowed"])
        self.assertEqual(commands, [])
        apply_profile.assert_not_called()

    def test_collection_command_uses_full_fixed_suite(self) -> None:
        command = collection_command(Path("runs") / "acceptance", 180.0, dry_run=True)

        self.assertIn(str(SUITE_PATH), command)
        self.assertIn(str(FROZEN_BASELINE_CONFIG), command)
        self.assertEqual(command[command.index("--limit") + 1], "0")
        self.assertEqual(command[command.index("--post-spawn-probe-timeout-s") + 1], "12")
        self.assertEqual(command[command.index("--post-spawn-probe-min-packets") + 1], "6")
        self.assertEqual(command[command.index("--post-spawn-stability-tail-packets") + 1], "6")
        self.assertIn("--defer-fault-profile-until-post-spawn", command)

    def test_collection_command_can_limit_a_diagnostic_screen(self) -> None:
        command = collection_command(Path("runs") / "acceptance", 180.0, dry_run=True, scenario_limit=1)

        self.assertEqual(command[command.index("--limit") + 1], "1")

    def test_limited_live_screen_is_not_reported_as_full_acceptance(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(
                Path(tmp) / "acceptance",
                120.0,
                execute=True,
                runner=fake_runner,
                scenario_limit=1,
            )

        self.assertTrue(result["ok"])
        self.assertEqual(result["scope"], "limited_diagnostic")
        self.assertEqual(result["reason"], "limited_diagnostic_passed")

    def test_collection_command_can_pin_a_runtime_profile_for_contract_validation(self) -> None:
        profile = Path("baselines") / "runtime_profile.json"

        command = collection_command(Path("runs") / "acceptance", 180.0, dry_run=True, plugin_config=profile)

        self.assertEqual(command[command.index("--plugin-config") + 1], str(profile))

    def test_candidate_config_uses_the_fixed_suite_without_mutating_frozen_contract(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            candidate = root / "candidate.json"
            candidate.write_text(json.dumps({"pid": {"localizer": {"kp": 1.0}}}), encoding="utf-8")
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(
                root / "acceptance",
                120.0,
                execute=False,
                controller_config=candidate,
                runner=fake_runner,
            )

        self.assertTrue(result["ok"])
        self.assertEqual(result["baseline"]["kind"], "candidate")
        self.assertTrue(result["preflight"]["manifest"]["skipped_for_candidate"])
        self.assertIn(str(candidate.resolve()), commands[0])

    def test_routing_candidate_requires_the_fixed_suite_and_forwards_manifest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            candidate = root / "candidate.json"
            candidate.write_text("{}", encoding="utf-8")
            routes = root / "routes.json"
            routes.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "routes": [
                            {
                                "id": str(index),
                                "match": {"tz_case": case},
                                "controller_config": str(candidate),
                            }
                            for index, case in enumerate(
                                ("nominal", "gear", "stabilizer", "engine_asymmetry", "unseen")
                            )
                        ],
                    }
                ),
                encoding="utf-8",
            )
            commands: list[list[str]] = []

            def fake_runner(command: list[str]) -> subprocess.CompletedProcess[str]:
                commands.append(command)
                return subprocess.CompletedProcess(command, 0)

            result = run_acceptance(
                root / "acceptance",
                120.0,
                execute=False,
                controller_routing_manifest=routes,
                runner=fake_runner,
            )

        self.assertTrue(result["ok"])
        self.assertEqual(result["baseline"]["kind"], "scenario_routing_candidate")
        self.assertIn("--controller-routing-manifest", commands[0])
        self.assertIn(str(routes.resolve()), commands[0])


if __name__ == "__main__":
    unittest.main()
