from __future__ import annotations

import json
import unittest
from pathlib import Path


class StabilizerCrosswindAxisHoldScreenTests(unittest.TestCase):
    def test_profile_is_diagnostic_and_preserves_bounded_crosswind_contract(self) -> None:
        path = Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / (
            "g011_stabilizer_high_sink_crosswind_axis_hold_screen_v1.json"
        )
        payload = json.loads(path.read_text(encoding="utf-8"))
        self.assertTrue(payload["selection_contract"]["coverage_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        profile = payload["profiles"][0]
        overrides = profile["overrides"]
        self.assertEqual(0.55, overrides["max_pitch_command_rate_deg_s"])
        self.assertTrue(overrides["drift_compensation_final_axis_feedforward_enabled"])
        self.assertTrue(overrides["final_axis_hold_enabled"])
        self.assertFalse(overrides["final_axis_hold_suppress_drift_enabled"])
        self.assertFalse(overrides["final_axis_hold_preserve_stronger_existing"])
        self.assertTrue(overrides["final_axis_hold_cross_track_convergence_enabled"])
        self.assertLessEqual(overrides["final_axis_hold_cross_track_max_intercept_deg"], 4.0)


if __name__ == "__main__":
    unittest.main()
