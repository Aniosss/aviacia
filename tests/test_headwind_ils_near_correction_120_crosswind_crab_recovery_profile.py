from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindCrabRecoveryProfileTests(unittest.TestCase):
    def test_recovery_screen_changes_only_bounded_crab_and_recovery_contract(self) -> None:
        axis = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_axis_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        candidate = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_crab_recovery_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if axis["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            changed,
            {
                "unstable_approach_heading_crab_compensation_enabled": True,
                "drift_compensation_crosswind_filter_tau_s": 3.0,
                "unstable_approach_allow_converging_lateral_recovery": True,
                "unstable_approach_recovery_min_distance_m": 1500.0,
                "unstable_approach_recovery_max_lateral_m": 150.0,
                "unstable_approach_recovery_min_closure_rate_mps": 0.5,
            },
        )


if __name__ == "__main__":
    unittest.main()
