from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120ProfileTests(unittest.TestCase):
    def test_screen_changes_only_near_ils_correction_from_vertical_damping_screen(self) -> None:
        damped = json.loads(
            (BASE / "calibrated_headwind_vertical_damping_screen_v1.json").read_text(encoding="utf-8")
        )["profiles"][0]
        correction = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_screen_v1.json").read_text(encoding="utf-8")
        )["profiles"][0]

        expected = dict(damped["overrides"])
        expected["glideslope_vs_error_gain_near_mps_per_dot"] = 1.2

        self.assertTrue(correction["diagnostic_only"])
        self.assertTrue(correction["requires_reference_agreement"])
        self.assertEqual(expected, correction["overrides"])


if __name__ == "__main__":
    unittest.main()
