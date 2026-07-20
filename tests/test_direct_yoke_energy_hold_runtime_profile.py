from __future__ import annotations

import json
import unittest
from pathlib import Path

from scripts.collect_xppython_scenarios import _build_runtime_config_contract


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config" / "runtime_profiles" / "PI_ISMPU_UDP_Bridge.direct_yoke_energy_hold_compat.json"
CONTROLLER = (
    ROOT
    / "runs"
    / "g032_energy_hold_negative_3x_repaired_live_20260719"
    / "sweep"
    / "profile_configs"
    / "level_intercept_direct_yoke_energy_hold_negative_v1.json"
)


class DirectYokeEnergyHoldRuntimeProfileTests(unittest.TestCase):
    def test_profile_explicitly_authorizes_only_the_required_direct_yoke_bridge_mode(self) -> None:
        profile = json.loads(PROFILE.read_text(encoding="utf-8"))

        self.assertTrue(profile["manual_test_direct_yoke_enabled"])
        self.assertEqual(profile["command_application"], "joystick")
        self.assertTrue(profile["enable_control"])

    def test_profile_satisfies_materialized_direct_yoke_controller_contract(self) -> None:
        contract = _build_runtime_config_contract(CONTROLLER, PROFILE)

        self.assertEqual(contract["validation"]["status"], "passed")
        self.assertEqual(contract["validation"]["mismatches"], [])


if __name__ == "__main__":
    unittest.main()
