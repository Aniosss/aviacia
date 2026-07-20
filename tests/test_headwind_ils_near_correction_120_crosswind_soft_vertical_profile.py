from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindSoftVerticalProfileTests(unittest.TestCase):
    def test_soft_vertical_screen_changes_only_replayed_vertical_terms(self) -> None:
        geometric_wind = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_geometric_wind_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        candidate = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_soft_vertical_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if geometric_wind["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            changed,
            {
                "glideslope_vs_gain": 0.65,
                "pitch_rate_damping_gain": 0.45,
                "vertical_accel_damping_gain_deg_per_mps2": 0.35,
            },
        )


if __name__ == "__main__":
    unittest.main()
