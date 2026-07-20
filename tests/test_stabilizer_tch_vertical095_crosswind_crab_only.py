import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_crosswind_crab_only_replay_v1.json"
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_crosswind_crab_only_screen_v1.json"
CRAB_KEYS = {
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
    "drift_compensation_geometric_wind_feedforward_enabled",
    "drift_compensation_preserve_stronger_intercept",
    "drift_compensation_preserve_geometric_intercept",
    "drift_compensation_preserve_geometric_min_abs_lateral_m",
    "drift_compensation_preserve_geometric_max_intercept_deg",
}


class StabilizerTchVertical095CrosswindCrabOnlyTests(unittest.TestCase):
    def test_candidate_changes_only_bounded_crab_policy(self) -> None:
        profiles = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"]
        control, candidate = profiles[0], profiles[2]
        changes = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(set(changes), CRAB_KEYS)
        self.assertEqual(control["overrides"]["glideslope_vs_gain"], 0.95)
        self.assertEqual(candidate["overrides"]["glideslope_vs_gain"], 0.95)
        self.assertLessEqual(candidate["overrides"]["drift_compensation_max_correction_deg"], 3.0)
        self.assertLessEqual(candidate["overrides"]["drift_compensation_blend_weight"], 0.25)

    def test_live_screen_is_exactly_the_replay_candidate(self) -> None:
        replay_candidate = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"][2]
        screen_candidate = json.loads(SCREEN.read_text(encoding="utf-8"))["profiles"][0]
        self.assertEqual(screen_candidate["name"], replay_candidate["name"])
        self.assertEqual(screen_candidate["overrides"], replay_candidate["overrides"])


if __name__ == "__main__":
    unittest.main()
