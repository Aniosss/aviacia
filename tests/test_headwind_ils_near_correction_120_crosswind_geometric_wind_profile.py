from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindGeometricWindProfileTests(unittest.TestCase):
    def test_geometric_wind_screen_changes_only_large_offset_wind_arbitration(self) -> None:
        late_axis = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_late_axis_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        candidate = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_geometric_wind_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if late_axis["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            changed,
            {
                "drift_compensation_max_abs_lateral_m": 1500.0,
                "drift_compensation_geometric_wind_feedforward_enabled": True,
            },
        )


if __name__ == "__main__":
    unittest.main()
