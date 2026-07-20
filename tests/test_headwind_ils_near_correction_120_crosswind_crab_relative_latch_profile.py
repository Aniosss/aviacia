from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindCrabRelativeLatchProfileTests(unittest.TestCase):
    def test_crab_relative_latch_changes_only_final_axis_heading_gate(self) -> None:
        low_vs = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_crab_lock_low_vs_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (
                BASE
                / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_crab_relative_latch_screen_v1.json"
            ).read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if low_vs["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            changed,
            {"final_axis_convergence_heading_crab_compensation_enabled": True},
        )


if __name__ == "__main__":
    unittest.main()
