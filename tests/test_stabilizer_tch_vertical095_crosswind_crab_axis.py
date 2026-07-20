import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_crosswind_crab_axis_replay_v1.json"
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_crosswind_crab_axis_screen_v1.json"
DIRECTOR_KEYS = {
    "intercept_lateral_arm_m",
    "final_axis_convergence_enabled",
    "final_axis_convergence_distance_m",
    "final_axis_convergence_min_lateral_m",
    "final_axis_convergence_max_lateral_m",
    "final_axis_convergence_heading_error_deg",
    "final_axis_convergence_gain_deg_per_m",
    "final_axis_convergence_max_correction_deg",
    "final_axis_convergence_blend_weight",
    "final_axis_convergence_latch_enabled",
    "final_axis_convergence_latch_capture_lateral_m",
    "final_axis_convergence_latch_capture_heading_error_deg",
    "final_axis_convergence_latch_release_lateral_m",
    "final_axis_convergence_latch_release_heading_error_deg",
    "final_axis_convergence_latched_max_correction_deg",
    "final_axis_convergence_latched_blend_weight",
    "final_axis_convergence_suppress_drift_enabled",
    "drift_compensation_enabled",
    "drift_compensation_intercept_enabled",
    "drift_compensation_distance_m",
    "drift_compensation_min_abs_lateral_m",
    "drift_compensation_max_abs_lateral_m",
    "drift_compensation_max_abs_heading_error_deg",
    "drift_compensation_min_abs_crosswind_mps",
    "drift_compensation_lateral_gain_deg_per_m",
    "drift_compensation_wind_triangle_enabled",
    "drift_compensation_wind_triangle_scale",
    "drift_compensation_max_correction_deg",
    "drift_compensation_blend_weight",
    "drift_compensation_preserve_stronger_intercept",
    "drift_compensation_preserve_geometric_intercept",
    "drift_compensation_preserve_geometric_min_abs_lateral_m",
    "drift_compensation_preserve_geometric_max_intercept_deg",
    "drift_compensation_final_axis_feedforward_enabled",
    "drift_compensation_final_axis_feedforward_weight",
}


class StabilizerTchVertical095CrosswindCrabAxisTests(unittest.TestCase):
    def test_candidate_changes_only_bounded_lateral_capture_policy(self) -> None:
        control, candidate = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"]
        changes = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(set(changes), DIRECTOR_KEYS)
        self.assertEqual(control["overrides"]["glideslope_vs_gain"], 0.95)
        self.assertEqual(candidate["overrides"]["glideslope_vs_gain"], 0.95)
        self.assertLessEqual(candidate["overrides"]["final_axis_convergence_max_correction_deg"], 3.0)
        self.assertLessEqual(candidate["overrides"]["drift_compensation_max_correction_deg"], 4.0)

    def test_live_screen_is_exactly_the_replay_candidate(self) -> None:
        replay_candidate = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"][1]
        screen_candidate = json.loads(SCREEN.read_text(encoding="utf-8"))["profiles"][0]
        self.assertEqual(screen_candidate["name"], replay_candidate["name"])
        self.assertEqual(screen_candidate["overrides"], replay_candidate["overrides"])


if __name__ == "__main__":
    unittest.main()
