from __future__ import annotations

import json
import unittest
from pathlib import Path

from scripts.apply_xppython_fault_profile import _apply_profile
from xp_pid_bridge.contracts import FaultProfile, ScenarioConfig
from xp_pid_bridge.faults import FAULT_BITS, active_fault_names, fault_flags


class FaultCatalogTests(unittest.TestCase):
    def test_fault_flags_include_tz_failures(self) -> None:
        names = [
            "gear_misconfig",
            "flap_misconfig",
            "stabilizer_bias",
            "engine_asymmetry",
            "nose_gear_jam",
            "reverse_fault",
            "runway_low_friction",
            "hydroplaning_risk",
            "command_link_timeout",
        ]
        flags = fault_flags(names)
        for name in names:
            self.assertTrue(flags & FAULT_BITS[name], name)

    def test_active_fault_names_include_timed_events(self) -> None:
        profile = {
            "enabled": ["sensor_noise"],
            "events": [
                {"type": "engine_fail_left", "start_s": 10.0, "end_s": 20.0},
                {"type": "gs_invalid", "start_s": 30.0},
            ],
        }
        self.assertEqual(active_fault_names(profile, 5.0), ["sensor_noise"])
        self.assertEqual(active_fault_names(profile, 12.0), ["engine_fail_left", "sensor_noise"])
        self.assertEqual(active_fault_names(profile, 35.0), ["gs_invalid", "sensor_noise"])

    def test_fault_profile_accepts_extended_fields_from_scenario_json(self) -> None:
        raw = {
            "name": "fault_case",
            "faults": {
                "enabled": ["engine_asymmetry", "flap_misconfig"],
                "events": [{"type": "reverse_fault", "start_s": 120.0}],
                "engine_asymmetry_side": "right",
                "engine_asymmetry_ratio": 0.4,
                "flap_limit_ratio": 0.5,
                "left_brake_scale": 0.7,
                "right_brake_scale": 1.0,
            },
        }
        scenario = ScenarioConfig.from_dict(raw)
        self.assertIsInstance(scenario.faults, FaultProfile)
        self.assertEqual(scenario.faults.engine_asymmetry_side, "right")
        self.assertTrue(scenario.faults.flags() & FAULT_BITS["engine_asymmetry"])
        self.assertTrue(scenario.faults.flags() & FAULT_BITS["reverse_fault"])


class FaultProfileApplyTests(unittest.TestCase):
    def test_apply_profile_preserves_existing_config_and_enables_fault(self) -> None:
        config = {
            "enable_control": True,
            "faults_enabled": False,
            "fault_profile": {"enabled": [], "engine_left_scale": 1.0},
        }
        profile = {
            "faults_enabled": True,
            "fault_profile": {
                "enabled": ["engine_asymmetry"],
                "engine_asymmetry_ratio": 0.35,
            },
        }
        updated = _apply_profile(config, profile)
        self.assertTrue(updated["faults_enabled"])
        self.assertTrue(updated["enable_control"])
        self.assertEqual(updated["fault_profile"]["enabled"], ["engine_asymmetry"])
        self.assertEqual(updated["fault_profile"]["engine_left_scale"], 1.0)
        self.assertEqual(updated["fault_profile"]["engine_asymmetry_ratio"], 0.35)

    def test_fault_profile_json_examples_are_valid(self) -> None:
        for path in Path("config/fault_profiles").glob("*.json"):
            payload = json.loads(path.read_text(encoding="utf-8"))
            updated = _apply_profile({"fault_profile": {}}, payload)
            self.assertIn("fault_profile", updated, path.name)


if __name__ == "__main__":
    unittest.main()
