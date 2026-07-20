from __future__ import annotations

import unittest
from tempfile import TemporaryDirectory
from pathlib import Path

from scripts.reload_xppython_scripts import (
    RELOAD_SCRIPTS_COMMAND,
    confirm_bridge_ready,
    reload_and_confirm,
    sync_bridge_source,
    sync_spawn_source,
)
from scripts.send_xppython_fault_profile import default_fault_port


class ReloadXPPythonScriptsTests(unittest.TestCase):
    def test_sends_official_command_once_and_confirms_new_version(self) -> None:
        commands: list[str] = []
        replies = iter(
            [
                {"ok": True, "version": "old-version"},
                None,
                {"ok": True, "version": "new-version"},
            ]
        )

        result = reload_and_confirm(
            commands.append,
            lambda: next(replies),
            "new-version",
            max_attempts=4,
            poll_interval_s=0.01,
            sleep=lambda _seconds: None,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "confirmed")
        self.assertEqual(result["attempts"], 3)
        self.assertEqual(commands, [RELOAD_SCRIPTS_COMMAND])

    def test_reports_version_mismatch_without_repeating_command(self) -> None:
        commands: list[str] = []
        result = reload_and_confirm(
            commands.append,
            lambda: {"ok": True, "version": "old-version"},
            "new-version",
            max_attempts=2,
            poll_interval_s=0.01,
            sleep=lambda _seconds: None,
        )

        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "spawn_plugin_version_not_confirmed")
        self.assertEqual(commands, [RELOAD_SCRIPTS_COMMAND])

    def test_dry_run_does_not_send_or_ping(self) -> None:
        result = reload_and_confirm(
            lambda _command: self.fail("command must not be sent during dry run"),
            lambda: self.fail("plugin must not be pinged during dry run"),
            "new-version",
            max_attempts=1,
            poll_interval_s=0.01,
            dry_run=True,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["reason"], "dry_run")

    def test_sync_bridge_source_updates_only_standard_user_plugin_target(self) -> None:
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "repository" / "PI_ISMPU_UDP_Bridge.py"
            source.parent.mkdir(parents=True)
            source.write_text("new bridge source\n", encoding="utf-8")
            targets = [
                root / "Resources" / "plugins" / "PythonPlugins" / source.name,
                root / "Resources" / "plugins" / "XPPython3" / source.name,
            ]
            for target in targets:
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text("old bridge source\n", encoding="utf-8")

            result = sync_bridge_source(source, root)

            self.assertTrue(result["ok"])
            self.assertEqual(len(result["targets"]), 1)
            self.assertEqual(targets[0].read_text(encoding="utf-8"), "new bridge source\n")
            self.assertEqual(targets[1].read_text(encoding="utf-8"), "old bridge source\n")

    def test_sync_spawn_source_updates_only_standard_user_plugin_target(self) -> None:
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "repository" / "PI_UUEE06C_A330_Spawn.py"
            source.parent.mkdir(parents=True)
            source.write_text("new spawn source\n", encoding="utf-8")
            targets = [
                root / "Resources" / "plugins" / "PythonPlugins" / source.name,
                root / "Resources" / "plugins" / "XPPython3" / source.name,
            ]
            for target in targets:
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text("old spawn source\n", encoding="utf-8")

            result = sync_spawn_source(source, root)

            self.assertTrue(result["ok"])
            self.assertEqual(len(result["targets"]), 1)
            self.assertEqual(targets[0].read_text(encoding="utf-8"), "new spawn source\n")
            self.assertEqual(targets[1].read_text(encoding="utf-8"), "old spawn source\n")

    def test_bridge_confirmation_rejects_bound_but_unresponsive_listener(self) -> None:
        replies = iter([None, {"ok": False}, None])

        result = confirm_bridge_ready(
            lambda: next(replies),
            max_attempts=3,
            poll_interval_s=0.01,
            sleep=lambda _seconds: None,
        )

        self.assertFalse(result["ok"])
        self.assertEqual(result["attempts"], 3)
        self.assertEqual(result["reason"], "bridge_fault_listener_not_confirmed")

    def test_fault_port_comes_from_bridge_config(self) -> None:
        with TemporaryDirectory() as temporary:
            config = Path(temporary) / "PI_ISMPU_UDP_Bridge.json"
            config.write_text('{"fault_udp_bind_port": 50112}\n', encoding="utf-8")

            self.assertEqual(default_fault_port(config), 50112)


if __name__ == "__main__":
    unittest.main()
