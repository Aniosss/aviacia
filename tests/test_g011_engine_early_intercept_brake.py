from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_early_intercept_brake_v1" / "manifest.json"


class EngineEarlyInterceptBrakeManifestTests(unittest.TestCase):
    def test_profile_is_diagnostic_only_and_keeps_pid_k_frozen(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))

        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertFalse(payload["scope"]["library_promotion_allowed"])
        self.assertTrue(payload["selection_contract"]["requires_strict_tz"])
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertEqual(payload["selection_contract"]["replicates"], 1)

    def test_candidates_only_add_existing_lateral_capture_and_actuator_paths(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile["overrides"] for profile in payload["profiles"]}
        control = profiles["engine_left_rudder_022_control"]
        allowed_new = {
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

        for name in ("engine_left_early_intercept_brake_4000m", "engine_left_early_intercept_brake_5200m"):
            candidate = profiles[name]
            self.assertEqual(
                {key: value for key, value in candidate.items() if key in control},
                control,
            )
            self.assertEqual(set(candidate) - set(control), allowed_new)
            self.assertTrue(candidate["large_offset_lateral_enabled"])
            self.assertFalse(candidate["large_offset_lateral_final_axis_handoff_enabled"])
            self.assertEqual(candidate["large_offset_lateral_capture_m"], 500.0)
            self.assertEqual(candidate["large_offset_lateral_release_m"], 40.0)
            self.assertEqual(candidate["large_offset_lateral_max_correction_deg"], 5.0)
            self.assertLessEqual(candidate["large_offset_lateral_roll_scale"], 1.0)
            self.assertLessEqual(candidate["large_offset_lateral_overshoot_scale"], 1.0)

        self.assertEqual(profiles["engine_left_early_intercept_brake_4000m"]["large_offset_lateral_lookahead_min_m"], 4000.0)
        self.assertEqual(profiles["engine_left_early_intercept_brake_5200m"]["large_offset_lateral_lookahead_min_m"], 5200.0)


if __name__ == "__main__":
    unittest.main()
