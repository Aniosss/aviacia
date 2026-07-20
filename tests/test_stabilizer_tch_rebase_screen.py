import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_rebase_k04_screen_v1.json"


class StabilizerTchRebaseScreenTests(unittest.TestCase):
    def test_rebase_preserves_tch_contract_and_only_uses_shared_k04_coordinates(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(overrides["threshold_crossing_height_m"], 16.75)
        self.assertEqual(overrides["geometric_profile_ils_blend"], 0.5)
        self.assertEqual(overrides["flare_radio_altitude_m"], 22.0)
        self.assertEqual(overrides["glideslope_vs_gain"], 1.3591418404621967)
        self.assertEqual(overrides["pid.speed.kp"], 0.0234992744363219)
        self.assertEqual(overrides["max_airbrake_cmd_mm"], 40.041615371531634)


if __name__ == "__main__":
    unittest.main()
