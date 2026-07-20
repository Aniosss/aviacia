from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g087_current_early_final_axis_screen_v1.json"


class CurrentEarlyFinalAxisTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_changes_only_bounded_final_axis_timing(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        candidate = payload["profiles"][1]["overrides"]
        self.assertEqual(set(candidate), {"final_axis_convergence_distance_m", "final_axis_convergence_max_lateral_m", "final_axis_convergence_heading_error_deg", "final_axis_convergence_blend_weight"})
        self.assertEqual(candidate["final_axis_convergence_distance_m"], 10500.0)
        self.assertEqual(candidate["final_axis_convergence_blend_weight"], 0.70)


if __name__ == "__main__":
    unittest.main()
