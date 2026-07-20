from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g088_current_engine_actuator_allocation_screen_v1.json"


class CurrentEngineActuatorAllocationTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_only_exercises_existing_actuator_paths(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)

        candidate = payload["profiles"][1]["overrides"]
        self.assertEqual(
            set(candidate),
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

    def test_materialized_candidate_diff_is_limited_and_restores_left_effective_thrust(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = next(profile for profile in profiles if profile["name"] == "frozen_current_control")
        with tempfile.TemporaryDirectory() as temp_dir:
            materialized = _materialize_profiles(profiles, base, Path(temp_dir))
            frozen = next(profile for profile in materialized if profile["name"] == "frozen_current_control")
            candidate = next(
                profile for profile in materialized if profile["name"] == "engine_left_thrust_balance_rudder_018"
            )
            frozen_payload = json.loads(Path(frozen["config"]).read_text(encoding="utf-8"))
            candidate_payload = json.loads(Path(candidate["config"]).read_text(encoding="utf-8"))

        changed = {
            key
            for key in set(frozen_payload) | set(candidate_payload)
            if frozen_payload.get(key) != candidate_payload.get(key)
        }
        self.assertEqual(changed, set(candidate["overrides"]))
        self.assertTrue(candidate_payload["rudder_control_enabled"])
        self.assertTrue(candidate_payload["engine_asymmetry_throttle_compensation_enabled"])
        self.assertEqual(candidate_payload["engine_asymmetry_weak_engine"], "left")
        self.assertAlmostEqual(candidate_payload["engine_asymmetry_weak_engine_command_scale"], 0.904)


if __name__ == "__main__":
    unittest.main()
