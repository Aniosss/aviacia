from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_actuator_allocation_v1" / "manifest.json"
AUTHORITY_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_rudder_authority_search_v1" / "manifest.json"


class G011EngineActuatorAllocationTests(unittest.TestCase):
    def test_engine_profile_only_uses_bounded_existing_actuators(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        profile = next(item for item in payload["profiles"] if item["name"] == "engine_left_thrust_balance_rudder_v1")

        self.assertEqual(
            set(profile["overrides"]),
            {
                "rudder_control_enabled",
                "rudder_heading_gain",
                "rudder_yaw_rate_damping_gain",
                "max_rudder_command_deg",
                "max_rudder_command_rate_deg_s",
                "engine_asymmetry_throttle_compensation_enabled",
                "engine_asymmetry_weak_engine",
                "engine_asymmetry_weak_engine_command_scale",
            },
        )

    def test_engine_profile_materializes_expected_left_compensation(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = next(profile for profile in profiles if profile["name"] == "frozen_identity")
        with tempfile.TemporaryDirectory() as temp_dir:
            materialized = _materialize_profiles(profiles, base, Path(temp_dir))
            candidate = next(profile for profile in materialized if profile["name"] == "engine_left_thrust_balance_rudder_v1")
            payload = json.loads(Path(candidate["config"]).read_text(encoding="utf-8"))

        self.assertTrue(payload["rudder_control_enabled"])
        self.assertEqual(payload["engine_asymmetry_weak_engine"], "left")
        self.assertAlmostEqual(payload["engine_asymmetry_weak_engine_command_scale"], 0.904)
        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])

    def test_authority_search_is_predeclared_and_does_not_change_pid_k(self) -> None:
        payload = json.loads(AUTHORITY_MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        profiles = payload["profiles"]
        self.assertEqual([profile["name"] for profile in profiles], payload["selection_contract"]["candidate_order"])
        self.assertEqual([profile["overrides"]["rudder_heading_gain"] for profile in profiles], [0.18, 0.22, 0.26])
        self.assertTrue(all(profile["overrides"]["engine_asymmetry_throttle_compensation_enabled"] for profile in profiles))
        self.assertTrue(all(profile["overrides"]["engine_asymmetry_weak_engine"] == "left" for profile in profiles))


if __name__ == "__main__":
    unittest.main()
