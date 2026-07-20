from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g085_current_lateral_capture_brake_screen_v1.json"


class CurrentLateralCaptureBrakeTests(unittest.TestCase):
    def test_screen_is_diagnostic_only_and_lateral_only(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertFalse(payload["scope"]["library_promotion_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)

        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        self.assertEqual(profiles["frozen_current_control"]["overrides"], {})
        allowed = {
            "large_offset_lateral_enabled",
            "large_offset_lateral_capture_m",
            "large_offset_lateral_release_m",
            "large_offset_lateral_release_heading_error_deg",
            "large_offset_lateral_release_localizer_dots",
            "large_offset_lateral_final_axis_handoff_enabled",
            "large_offset_lateral_lookahead_ratio",
            "large_offset_lateral_lookahead_min_m",
            "large_offset_lateral_lookahead_max_m",
            "large_offset_lateral_max_correction_deg",
            "large_offset_lateral_roll_scale",
            "large_offset_lateral_overshoot_scale",
        }
        for name in ("current_early_lateral_brake_4000m", "current_early_lateral_brake_5200m"):
            overrides = profiles[name]["overrides"]
            self.assertEqual(set(overrides), allowed)
            self.assertTrue(overrides["large_offset_lateral_enabled"])
            self.assertFalse(overrides["large_offset_lateral_final_axis_handoff_enabled"])
            self.assertLessEqual(overrides["large_offset_lateral_roll_scale"], 1.0)
            self.assertLessEqual(overrides["large_offset_lateral_overshoot_scale"], 1.0)

    def test_materialized_profiles_leave_vertical_and_pid_settings_inherited(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = next(profile for profile in profiles if profile["name"] == "frozen_current_control")
        with tempfile.TemporaryDirectory() as temporary:
            materialized = _materialize_profiles(profiles, base, Path(temporary))
            configs = {profile["name"]: load_config(str(profile["config"])) for profile in materialized}

        frozen = configs["frozen_current_control"]
        for name in ("current_early_lateral_brake_4000m", "current_early_lateral_brake_5200m"):
            candidate = configs[name]
            self.assertEqual(candidate.glideslope, frozen.glideslope)
            self.assertEqual(candidate.speed, frozen.speed)
            self.assertEqual(candidate.roll_heading_gain, frozen.roll_heading_gain)
            self.assertEqual(candidate.geometric_lateral_max_correction_deg, frozen.geometric_lateral_max_correction_deg)
            self.assertTrue(candidate.large_offset_lateral_enabled)


if __name__ == "__main__":
    unittest.main()
