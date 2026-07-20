import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_highpath_guard_replay_v1.json"
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_highpath_guard_screen_v1.json"
GUARD_KEYS = {
    "final_above_profile_guard_distance_m",
    "final_above_profile_guard_error_m",
    "final_above_profile_target_vs_mps",
    "final_above_profile_guard_blend_width_m",
}


class EngineMildTchFinalHighpathGuardTests(unittest.TestCase):
    def test_guard_is_the_only_change_from_the_shared_closure_control(self) -> None:
        control, candidate = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"]
        changes = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(set(changes), GUARD_KEYS)
        self.assertEqual(changes["final_above_profile_guard_distance_m"], 1200.0)
        self.assertEqual(changes["final_above_profile_guard_error_m"], 6.0)
        self.assertEqual(changes["final_above_profile_guard_blend_width_m"], 8.0)

    def test_live_candidate_matches_the_offline_screened_profile(self) -> None:
        replay = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"][1]
        screen = json.loads(SCREEN.read_text(encoding="utf-8"))
        candidate = screen["profiles"][0]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(screen["selection_contract"]["shared_fault_group"], "engine_asymmetry")
        self.assertEqual(candidate["base_config"], replay["base_config"])
        self.assertEqual(candidate["overrides"], replay["overrides"])


if __name__ == "__main__":
    unittest.main()
