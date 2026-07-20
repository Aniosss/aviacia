from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g086_current_predictive_lateral_brake_screen_v1.json"


class CurrentPredictiveLateralBrakeTests(unittest.TestCase):
    def test_screen_is_lateral_only_and_not_label_eligible(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertFalse(payload["scope"]["library_promotion_allowed"])

        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        self.assertEqual(profiles["frozen_current_control"]["overrides"], {})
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
        for name, magnitude in (("current_predictive_lateral_brake_080", 0.8), ("current_predictive_lateral_brake_120", 1.2)):
            overrides = profiles[name]["overrides"]
            self.assertEqual(set(overrides), allowed)
            self.assertTrue(overrides["lateral_predictive_brake_enabled"])
            self.assertEqual(overrides["lateral_predictive_brake_horizon_s"], 22.0)
            self.assertEqual(overrides["lateral_predictive_brake_max_intercept_deg"], magnitude)

    def test_materialized_profiles_preserve_pid_and_vertical_configuration(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = next(profile for profile in profiles if profile["name"] == "frozen_current_control")
        with tempfile.TemporaryDirectory() as temporary:
            materialized = _materialize_profiles(profiles, base, Path(temporary))
            configs = {profile["name"]: load_config(str(profile["config"])) for profile in materialized}

        frozen = configs["frozen_current_control"]
        for name in ("current_predictive_lateral_brake_080", "current_predictive_lateral_brake_120"):
            candidate = configs[name]
            self.assertEqual(candidate.glideslope, frozen.glideslope)
            self.assertEqual(candidate.speed, frozen.speed)
            self.assertEqual(candidate.roll_heading_gain, frozen.roll_heading_gain)
            self.assertTrue(candidate.lateral_predictive_brake_enabled)


if __name__ == "__main__":
    unittest.main()
