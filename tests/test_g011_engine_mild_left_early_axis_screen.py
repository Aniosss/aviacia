"""Contract for the bounded left-engine early final-axis diagnostic."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_mild_left_early_axis_screen_v1.json"
BASE = "config/pid_profiles/g011_library_v1/engine_asymmetry_mild_k01.json"


class G011EngineMildLeftEarlyAxisScreenTests(unittest.TestCase):
    def test_screen_only_changes_early_final_axis_timing_and_blend(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}

        self.assertTrue(payload["selection_contract"]["requires_strict_tz"])
        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertEqual(payload["calibration_scope"]["engine_asymmetry_side"], "left")
        self.assertEqual(payload["calibration_scope"]["engine_asymmetry_ratio"], 0.08)
        self.assertEqual(profiles["engine_mild_left_control"]["config"], BASE)

        allowed = {
            "final_axis_convergence_distance_m",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg",
            "final_axis_convergence_blend_weight",
        }
        for name in ("engine_mild_left_axis_10500", "engine_mild_left_axis_10500_blend70"):
            profile = profiles[name]
            self.assertEqual(profile["base_config"], BASE)
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(set(profile["overrides"]).issubset(allowed))
            self.assertEqual(profile["overrides"]["final_axis_convergence_distance_m"], 10500.0)

        self.assertEqual(
            profiles["engine_mild_left_axis_10500_blend70"]["overrides"],
            {
                "final_axis_convergence_distance_m": 10500.0,
                "final_axis_convergence_blend_weight": 0.70,
            },
        )

        gated = profiles["engine_mild_left_axis_10500_wide_gate_blend70"]
        self.assertEqual(gated["base_config"], BASE)
        self.assertTrue(gated["diagnostic_only"])
        self.assertEqual(
            gated["overrides"],
            {
                "final_axis_convergence_distance_m": 10500.0,
                "final_axis_convergence_max_lateral_m": 260.0,
                "final_axis_convergence_heading_error_deg": 6.0,
                "final_axis_convergence_blend_weight": 0.70,
            },
        )


if __name__ == "__main__":
    unittest.main()
