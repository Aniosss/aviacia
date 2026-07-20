import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_early_vertical_guard_screen_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_soft_vertical_guard_screen_v1_base.json"


class G011StabilizerEarlyVerticalGuardScreenTests(unittest.TestCase):
    def test_changes_only_existing_final_above_profile_guard(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        base = json.loads(BASE.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertTrue(base["final_axis_convergence_enabled"])
        self.assertTrue(base["final_axis_hold_enabled"])
        self.assertEqual(set(overrides), {
            "final_above_profile_guard_distance_m",
            "final_above_profile_guard_error_m",
            "final_above_profile_target_vs_mps",
            "final_above_profile_guard_blend_width_m",
        })
        self.assertEqual(overrides["final_above_profile_guard_distance_m"], 6000.0)
        self.assertEqual(overrides["final_above_profile_guard_error_m"], 8.0)
        self.assertEqual(overrides["final_above_profile_target_vs_mps"], -5.2)
        self.assertEqual(overrides["final_above_profile_guard_blend_width_m"], 14.0)


if __name__ == "__main__":
    unittest.main()
