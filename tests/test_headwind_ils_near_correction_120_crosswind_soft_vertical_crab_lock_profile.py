from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindSoftVerticalCrabLockProfileTests(unittest.TestCase):
    def test_crab_lock_screen_changes_only_near_centerline_gate(self) -> None:
        crab_hold = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_crab_hold_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_crab_lock_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if crab_hold["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(changed, {"final_axis_convergence_min_lateral_m": 0.0})


if __name__ == "__main__":
    unittest.main()
