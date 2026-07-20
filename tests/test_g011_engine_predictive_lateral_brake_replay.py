from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_predictive_lateral_brake_replay_v1.json"


class EnginePredictiveLateralBrakeReplayTests(unittest.TestCase):
    def test_profile_contract_is_offline_only_and_pid_k_free(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))

        contract = payload["selection_contract"]
        self.assertTrue(contract["diagnostic_only"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertEqual(contract["tunable_pid_parameter_count"], 0)

    def test_candidates_only_add_bounded_predictive_brake_settings(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile["overrides"] for profile in payload["profiles"]}
        control = profiles["engine_left_brake_axis_control"]
        allowed = {
            "lateral_predictive_brake_enabled",
            "lateral_predictive_brake_min_distance_m",
            "lateral_predictive_brake_max_distance_m",
            "lateral_predictive_brake_min_lateral_m",
            "lateral_predictive_brake_max_lateral_m",
            "lateral_predictive_brake_horizon_s",
            "lateral_predictive_brake_full_strength_time_s",
            "lateral_predictive_brake_max_intercept_deg",
        }

        for name, magnitude in (("engine_left_predictive_brake_mild", 0.5), ("engine_left_predictive_brake_firm", 0.8)):
            candidate = profiles[name]
            self.assertEqual({key: value for key, value in candidate.items() if key in control}, control)
            self.assertEqual(set(candidate) - set(control), allowed)
            self.assertTrue(candidate["lateral_predictive_brake_enabled"])
            self.assertEqual(candidate["lateral_predictive_brake_horizon_s"], 20.0)
            self.assertEqual(candidate["lateral_predictive_brake_full_strength_time_s"], 5.0)
            self.assertEqual(candidate["lateral_predictive_brake_max_intercept_deg"], magnitude)


if __name__ == "__main__":
    unittest.main()
