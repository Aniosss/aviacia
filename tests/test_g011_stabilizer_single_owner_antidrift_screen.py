from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_high_sink_crosswind_single_owner_antidrift_screen_v1.json"


class StabilizerSingleOwnerAntidriftScreenTests(unittest.TestCase):
    def test_is_diagnostic_only_and_has_one_final_axis_owner(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertFalse(overrides["final_axis_convergence_enabled"])
        self.assertFalse(overrides["final_axis_hold_cross_track_convergence_enabled"])
        self.assertTrue(overrides["final_axis_hold_near_centerline_enabled"])
        self.assertGreater(overrides["final_axis_hold_near_centerline_min_divergence_rate_mps"], 0.0)
        self.assertLessEqual(overrides["final_axis_hold_near_centerline_max_correction_deg"], 0.8)


if __name__ == "__main__":
    unittest.main()
