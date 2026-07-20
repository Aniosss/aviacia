import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_mid_axis_vertical_guard_screen_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_mid_axis_vertical_guard_screen_v1_base.json"


class G011StabilizerMidAxisVerticalGuardScreenTests(unittest.TestCase):
    def test_midpoint_changes_only_residual_lateral_authority(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        base = json.loads(BASE.read_text(encoding="utf-8"))
        overrides = manifest["profiles"][0]["overrides"]

        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(base["final_above_profile_guard_distance_m"], 3500.0)
        self.assertEqual(base["final_above_profile_guard_error_m"], 10.0)
        self.assertEqual(base["final_above_profile_target_vs_mps"], -4.8)
        self.assertEqual(set(overrides), {
            "final_axis_hold_cross_track_min_intercept_deg",
            "final_axis_hold_cross_track_max_intercept_deg",
            "final_axis_hold_cross_track_blend_weight",
            "final_axis_hold_max_correction_deg",
        })
        self.assertLessEqual(overrides["final_axis_hold_cross_track_min_intercept_deg"], 1.6)
        self.assertLessEqual(overrides["final_axis_hold_cross_track_max_intercept_deg"], 2.0)
        self.assertLessEqual(overrides["final_axis_hold_cross_track_blend_weight"], 0.4)


if __name__ == "__main__":
    unittest.main()
