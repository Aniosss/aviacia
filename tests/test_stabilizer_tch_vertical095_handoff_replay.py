import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_handoff_replay_v1.json"


class StabilizerTchVertical095HandoffReplayTests(unittest.TestCase):
    def test_candidate_changes_only_existing_vertical_handoff(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        control, candidate = payload["profiles"]

        self.assertTrue(payload["selection_contract"]["offline_replay_only"])
        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(control["diagnostic_only"])
        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(control["base_config"], candidate["base_config"])
        expected = dict(control["overrides"])
        expected["intercept_approach_vertical_blend_distance_m"] = 3000.0
        self.assertEqual(candidate["overrides"], expected)


if __name__ == "__main__":
    unittest.main()
