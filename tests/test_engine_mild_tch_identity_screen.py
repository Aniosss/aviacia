import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_identity_screen_v1.json"


class EngineMildTchIdentityScreenTests(unittest.TestCase):
    def test_identity_control_has_only_reference_and_flare_calibration(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "engine_asymmetry")
        self.assertEqual(overrides["threshold_crossing_height_m"], 16.75)
        self.assertEqual(overrides["geometric_profile_ils_blend"], 0.5)
        self.assertNotIn("glideslope_vs_gain", overrides)
        self.assertNotIn("roll_heading_gain", overrides)
        self.assertNotIn("pid.speed.kp", overrides)
        self.assertNotIn("max_airbrake_cmd_mm", overrides)


if __name__ == "__main__":
    unittest.main()
