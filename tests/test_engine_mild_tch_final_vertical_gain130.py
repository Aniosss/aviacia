import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_vertical_gain130_replay_v1.json"
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_vertical_gain130_screen_v1.json"


class EngineMildTchFinalVerticalGainTests(unittest.TestCase):
    def test_vertical_gain_is_the_only_change_from_shared_closure_control(self) -> None:
        control, candidate = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"]
        changes = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertEqual(changes, {"glideslope_vs_gain": 1.3})

    def test_live_candidate_matches_the_offline_screened_profile(self) -> None:
        replay = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"][1]
        screen = json.loads(SCREEN.read_text(encoding="utf-8"))
        candidate = screen["profiles"][0]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(candidate["base_config"], replay["base_config"])
        self.assertEqual(candidate["overrides"], replay["overrides"])


if __name__ == "__main__":
    unittest.main()
