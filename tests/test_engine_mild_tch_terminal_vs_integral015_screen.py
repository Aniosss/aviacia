import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCREEN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_terminal_vs_integral015_screen_v1.json"


class EngineMildTchTerminalVsIntegralScreenTests(unittest.TestCase):
    def test_live_screen_is_strict_and_bounded(self) -> None:
        payload = json.loads(SCREEN.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        overrides = profile["overrides"]

        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertTrue(payload["selection_contract"]["requires_strict_tz"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertEqual("engine_asymmetry", payload["selection_contract"]["shared_fault_group"])
        self.assertEqual(100.0, overrides["approach_vs_integral_stop_distance_m"])
        self.assertEqual(0.12, overrides["approach_vs_integral_max_abs_pitch_deg"])


if __name__ == "__main__":
    unittest.main()
