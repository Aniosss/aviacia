from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindSoftVerticalCrabHoldProfileTests(unittest.TestCase):
    def test_crab_hold_screen_changes_only_centerline_latch_drift_suppression(self) -> None:
        soft_vertical = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_crab_hold_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if soft_vertical["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            changed,
            {"final_axis_convergence_latch_suppress_drift": False},
        )


if __name__ == "__main__":
    unittest.main()
