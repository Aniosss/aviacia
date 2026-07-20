from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_convergence_owner_antidrift_screen_v1.json"


class StabilizerConvergenceOwnerAntidriftScreenTests(unittest.TestCase):
    def test_keeps_outer_capture_and_limits_hold_to_near_centerline_divergence(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertTrue(overrides["final_axis_convergence_enabled"])
        self.assertEqual(overrides["final_axis_hold_min_lateral_m"], 45.0)
        self.assertFalse(overrides["final_axis_hold_cross_track_convergence_enabled"])
        self.assertTrue(overrides["final_axis_hold_near_centerline_enabled"])
        self.assertLessEqual(overrides["final_axis_hold_near_centerline_max_lateral_m"], 12.0)
        self.assertGreater(overrides["final_axis_hold_near_centerline_min_divergence_rate_mps"], 0.0)


if __name__ == "__main__":
    unittest.main()
