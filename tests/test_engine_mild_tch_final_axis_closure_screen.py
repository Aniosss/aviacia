import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_axis_closure_replay_v1.json"
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_axis_closure_screen_v1.json"


class EngineMildTchFinalAxisClosureScreenTests(unittest.TestCase):
    def test_live_candidate_matches_the_offline_screened_profile(self) -> None:
        replay = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"][1]
        payload = json.loads(SCREEN.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "engine_asymmetry")
        self.assertEqual(candidate["base_config"], replay["base_config"])
        self.assertEqual(candidate["overrides"], replay["overrides"])


if __name__ == "__main__":
    unittest.main()
