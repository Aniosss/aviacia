import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_screen_v1.json"


class StabilizerTchVertical095ScreenTests(unittest.TestCase):
    def test_only_adaptive_coordinate_is_lowered_outer_vertical_gain(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(overrides["threshold_crossing_height_m"], 16.75)
        self.assertEqual(overrides["geometric_profile_ils_blend"], 0.5)
        self.assertEqual(overrides["glideslope_vs_gain"], 0.95)
        self.assertNotIn("pid.speed.kp", overrides)
        self.assertNotIn("roll_heading_gain", overrides)


if __name__ == "__main__":
    unittest.main()
