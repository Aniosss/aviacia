from __future__ import annotations

import unittest

from scripts.reload_xppython_scripts import (
    RELOAD_SCRIPTS_COMMAND,
    reload_and_confirm,
)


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


if __name__ == "__main__":
    unittest.main()
