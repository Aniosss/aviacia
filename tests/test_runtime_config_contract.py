from __future__ import annotations

import hashlib
import inspect
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from scripts.collect_xppython_scenarios import (
    _build_runtime_config_contract,
    _required_subset_mismatches,
    _write_runtime_config_contract,
    run_controller_for_scenario,
)


class RuntimeConfigContractTests(unittest.TestCase):
    def test_required_subset_allows_extra_nested_plugin_keys(self) -> None:
        expected = {
            "send_rate_hz": 20.0,
            "fault_profile": {"enabled": [], "engine_left_scale": 1.0},
        }
        actual = {
            "send_rate_hz": 20,
            "fault_profile": {
                "enabled": [],
                "engine_left_scale": 1,
                "engine_right_scale": 1.0,
            },
            "runtime_only_key": True,
        }

        self.assertEqual(_required_subset_mismatches(expected, actual, "plugin"), [])

    def test_required_subset_reports_clear_dotted_paths(self) -> None:
        expected = {
            "managed_flaps": True,
            "fault_profile": {"engine_left_scale": 0.8},
        }
        actual = {"fault_profile": {"engine_left_scale": 1.0}}

        mismatches = _required_subset_mismatches(expected, actual, "plugin")

        self.assertEqual(
            mismatches,
            [
                {
                    "path": "plugin.managed_flaps",
                    "reason": "missing_key",
                    "expected": True,
                },
                {
                    "path": "plugin.fault_profile.engine_left_scale",
                    "reason": "value_mismatch",
                    "expected": 0.8,
                    "actual": 1.0,
                },
            ],
        )

    def test_contract_contains_paths_hashes_and_passed_validation(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_path = root / "controller.json"
            plugin_path = root / "PI_ISMPU_UDP_Bridge.json"
            controller_path.write_text(
                json.dumps({"plugin": {"send_rate_hz": 20.0}}), encoding="utf-8"
            )
            plugin_path.write_text(
                json.dumps({"send_rate_hz": 20.0, "extra": "allowed"}), encoding="utf-8"
            )

            contract = _build_runtime_config_contract(controller_path, plugin_path)

            self.assertEqual(contract["validation"]["status"], "passed")
            self.assertEqual(contract["validation"]["mismatches"], [])
            self.assertEqual(contract["controller_config"]["path"], str(controller_path.resolve()))
            self.assertEqual(contract["plugin_config"]["path"], str(plugin_path.resolve()))
            self.assertEqual(
                contract["controller_config"]["sha256"],
                hashlib.sha256(controller_path.read_bytes()).hexdigest(),
            )
            self.assertEqual(
                contract["plugin_config"]["sha256"],
                hashlib.sha256(plugin_path.read_bytes()).hexdigest(),
            )

    def test_declared_null_plugin_contract_fails_instead_of_being_treated_as_absent(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_path = root / "controller.json"
            plugin_path = root / "PI_ISMPU_UDP_Bridge.json"
            controller_path.write_text(json.dumps({"plugin": None}), encoding="utf-8")
            plugin_path.write_text(json.dumps({}), encoding="utf-8")

            contract = _build_runtime_config_contract(controller_path, plugin_path)

            self.assertEqual(contract["validation"]["status"], "failed")
            self.assertEqual(contract["validation"]["mismatches"][0]["path"], "plugin")

    def test_failed_contract_is_written_before_caller_can_launch(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_path = root / "controller.json"
            plugin_path = root / "PI_ISMPU_UDP_Bridge.json"
            scenario_dir = root / "scenario"
            controller_path.write_text(
                json.dumps({"plugin": {"command_bind_port": 50000}}), encoding="utf-8"
            )
            plugin_path.write_text(json.dumps({"command_bind_port": 50001}), encoding="utf-8")

            contract = _write_runtime_config_contract(scenario_dir, controller_path, plugin_path)

            self.assertEqual(contract["validation"]["status"], "failed")
            snapshot_path = scenario_dir / "runtime_config_contract.json"
            self.assertTrue(snapshot_path.is_file())
            saved = json.loads(snapshot_path.read_text(encoding="utf-8"))
            self.assertEqual(
                saved["validation"]["mismatches"][0]["path"],
                "plugin.command_bind_port",
            )

    def test_scenario_run_stops_before_fault_or_controller_launch_on_mismatch(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_path = root / "controller.json"
            controller_path.write_text(
                json.dumps({"plugin": {"command_bind_port": -1}}), encoding="utf-8"
            )
            arguments = {
                name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters
            }
            arguments.update(
                {
                    "scenario": {"name": "contract_mismatch"},
                    "scenario_dir": root / "scenario",
                    "controller_config": controller_path,
                    "plugin_config": root / "PI_ISMPU_UDP_Bridge.json",
                    "clear_faults": False,
                    "skip_fault_profile": False,
                    "post_spawn_precheck": False,
                }
            )

            with mock.patch(
                "scripts.collect_xppython_scenarios.send_fault_payload"
            ) as send_fault, mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen"
            ) as popen:
                result = run_controller_for_scenario(**arguments)

            self.assertFalse(result["ok"])
            self.assertEqual(result["stage"], "runtime_config_preflight")
            self.assertEqual(result["controller_returncode"], None)
            send_fault.assert_not_called()
            popen.assert_not_called()

    def test_scenario_run_uses_an_explicit_plugin_contract_config(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_path = root / "controller.json"
            plugin_path = root / "runtime_profile.json"
            controller_path.write_text(json.dumps({"plugin": {"command_bind_port": 50000}}), encoding="utf-8")
            plugin_path.write_text(json.dumps({"command_bind_port": 50001}), encoding="utf-8")
            arguments = {name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters}
            arguments.update(
                {
                    "scenario": {"name": "explicit_contract"},
                    "scenario_dir": root / "scenario",
                    "controller_config": controller_path,
                    "plugin_config": plugin_path,
                    "clear_faults": False,
                    "skip_fault_profile": False,
                    "post_spawn_precheck": False,
                }
            )

            with mock.patch("scripts.collect_xppython_scenarios.send_fault_payload") as send_fault, mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen"
            ) as popen:
                result = run_controller_for_scenario(**arguments)

            self.assertFalse(result["ok"])
            self.assertEqual(result["runtime_config_contract"]["plugin_config"]["path"], str(plugin_path.resolve()))
            send_fault.assert_not_called()
            popen.assert_not_called()


if __name__ == "__main__":
    unittest.main()
