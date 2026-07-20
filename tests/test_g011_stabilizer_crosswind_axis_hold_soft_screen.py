import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_axis_hold_soft_screen_v1.json"


class G011StabilizerCrosswindAxisHoldSoftScreenTests(unittest.TestCase):
    def test_soft_trim_cannot_replace_wind_crab_with_large_intercept(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertTrue(overrides["drift_compensation_final_axis_feedforward_enabled"])
        self.assertFalse(overrides["final_axis_hold_suppress_drift_enabled"])
        self.assertTrue(overrides["final_axis_hold_preserve_stronger_existing"])
        self.assertLessEqual(overrides["final_axis_hold_cross_track_min_intercept_deg"], 1.0)
        self.assertLessEqual(overrides["final_axis_hold_cross_track_max_intercept_deg"], 1.2)
        self.assertLessEqual(overrides["final_axis_hold_cross_track_blend_weight"], 0.25)
        self.assertLessEqual(overrides["final_axis_hold_max_correction_deg"], 1.5)


if __name__ == "__main__":
    unittest.main()
