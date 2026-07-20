from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class G011StabilizerLatchedRecoveryScreenTests(unittest.TestCase):
    def test_uses_only_the_existing_latched_high_path_recovery_component(self) -> None:
        path = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_latched_recovery_screen_v1.json"
        manifest = json.loads(path.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/g011_stabilizer_high_sink_crosswind_soft_vertical_guard_screen_v1_base.json",
        )
        self.assertEqual(overrides["above_profile_capture_distance_m"], 6000.0)
        self.assertEqual(overrides["above_profile_capture_error_m"], 8.0)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_release_error_m"], 4.0)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_demand_start_error_m"], 6.0)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.9)
        self.assertEqual(overrides["intercept_capture_high_path_recovery_oversink_limit_mps"], 5.5)
        self.assertFalse(any(key.endswith("_kp") or key.endswith("_ki") or key.endswith("_kd") for key in overrides))
        self.assertNotIn("final_above_profile_guard_distance_m", overrides)
        self.assertNotIn("max_pitch_command_deg", overrides)
        self.assertNotIn("max_roll_command_deg", overrides)


if __name__ == "__main__":
    unittest.main()
