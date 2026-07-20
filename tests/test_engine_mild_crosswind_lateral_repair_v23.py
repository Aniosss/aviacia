from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_mild_crosswind_lateral_repair_screen_v23.json"


class EngineMildCrosswindLateralRepairV23Tests(unittest.TestCase):
    def test_candidate_is_diagnostic_only_and_lateral_only(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["pid_gain_change_allowed"])

        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        candidate = profiles["engine_mild_crosswind_v23_early_axis"]
        self.assertEqual(
            candidate["overrides"],
            {
                "final_axis_convergence_distance_m": 10500.0,
                "final_axis_convergence_max_lateral_m": 260.0,
                "final_axis_convergence_heading_error_deg": 6.0,
                "final_axis_convergence_blend_weight": 0.7,
            },
        )
        self.assertEqual(set(candidate["overrides"]), {
            "final_axis_convergence_distance_m",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg",
            "final_axis_convergence_blend_weight",
        })


if __name__ == "__main__":
    unittest.main()
