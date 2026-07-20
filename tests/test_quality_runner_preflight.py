from __future__ import annotations

import unittest
from unittest.mock import patch

from scripts.collect_xppython_scenarios import expected_spawn_plugin_version
from scripts import run_quality_dataset_collection as quality
from scripts.run_quality_dataset_collection import _preflight


class QualityRunnerPreflightTests(unittest.TestCase):
    def test_quality_runner_prefers_pythonw_for_inner_collection_on_windows(self) -> None:
        with patch.object(quality.os, "name", "nt"), patch.object(quality.Path, "is_file", return_value=True):
            self.assertTrue(quality._background_python_executable().lower().endswith("pythonw.exe"))

    def test_rejects_stale_spawn_plugin_before_collection(self) -> None:
        with patch(
            "scripts.send_xppython_spawn.send_payload",
            return_value={"ok": True, "version": "vudp-20260629"},
        ), patch(
            "scripts.send_xppython_fault_profile.send_payload",
            return_value={"ok": True, "version": "fault-v1"},
        ), patch(
            "scripts.probe_xppython_telemetry.probe",
            return_value={"ok": True},
        ):
            result = _preflight(1.0, 1.0, 1, False)

        self.assertFalse(result["ok"])
        self.assertFalse(result["spawn_plugin_contract"]["ok"])
        self.assertEqual(result["spawn_plugin_contract"]["actual_version"], "vudp-20260629")

    def test_accepts_expected_spawn_plugin_version(self) -> None:
        with patch(
            "scripts.send_xppython_spawn.send_payload",
            return_value={"ok": True, "version": expected_spawn_plugin_version()},
        ), patch(
            "scripts.send_xppython_fault_profile.send_payload",
            return_value={"ok": True, "version": "fault-v1"},
        ), patch(
            "scripts.probe_xppython_telemetry.probe",
            return_value={"ok": True},
        ):
            result = _preflight(1.0, 1.0, 1, False)

        self.assertTrue(result["ok"])
        self.assertTrue(result["spawn_plugin_contract"]["ok"])


if __name__ == "__main__":
    unittest.main()
