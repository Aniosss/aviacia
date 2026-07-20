import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_vs_integral010_replay_v1.json"
INTEGRAL_KEYS = {
    "approach_vs_integral_enabled",
    "approach_vs_integral_start_distance_m",
    "approach_vs_integral_stop_distance_m",
    "approach_vs_integral_gain_deg_per_m",
    "approach_vs_integral_limit_m",
    "approach_vs_integral_max_abs_pitch_deg",
    "approach_vs_integral_deadband_mps",
}


class EngineMildTchFinalVsIntegralTests(unittest.TestCase):
    def test_existing_bounded_integral_is_the_only_change_from_closure_control(self) -> None:
        control, candidate = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"]
        changes = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(set(changes), INTEGRAL_KEYS)
        self.assertTrue(changes["approach_vs_integral_enabled"])
        self.assertEqual(changes["approach_vs_integral_max_abs_pitch_deg"], 0.1)
        self.assertEqual(changes["approach_vs_integral_start_distance_m"], 3000.0)
        self.assertEqual(changes["approach_vs_integral_stop_distance_m"], 800.0)


if __name__ == "__main__":
    unittest.main()
