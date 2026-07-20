from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindAttitudeReliefProfileTests(unittest.TestCase):
    def test_screen_changes_only_attitude_damping_from_real_profile_screen(self) -> None:
        real_profile = json.loads(
            (BASE / "calibrated_headwind_real_profile_damper_screen_v1.json").read_text(encoding="utf-8")
        )["profiles"][0]
        relief = json.loads(
            (BASE / "calibrated_headwind_attitude_relief_screen_v1.json").read_text(encoding="utf-8")
        )["profiles"][0]

        expected = dict(real_profile["overrides"])
        expected["pitch_attitude_damping_gain"] = 0.08

        self.assertTrue(relief["diagnostic_only"])
        self.assertTrue(relief["requires_reference_agreement"])
        self.assertEqual(expected, relief["overrides"])


if __name__ == "__main__":
    unittest.main()
