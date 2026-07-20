import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONTROL = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_screen_v1.json"
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_handoff_screen_v1.json"


class StabilizerTchVertical095HandoffScreenTests(unittest.TestCase):
    def test_live_candidate_adds_only_existing_handoff_to_current_profile(self) -> None:
        control = json.loads(CONTROL.read_text(encoding="utf-8"))["profiles"][0]
        payload = json.loads(SCREEN.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "stabilizer_bias")
        self.assertEqual(candidate["base_config"], control["base_config"])
        expected = dict(control["overrides"])
        expected["intercept_approach_vertical_blend_distance_m"] = 3000.0
        self.assertEqual(candidate["overrides"], expected)


if __name__ == "__main__":
    unittest.main()
