from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "calibrated_headwind_120_reduced_crosswind_screen_v1.json"
SCENARIOS = ROOT / "config" / "scenario_sets" / "diagnostics" / "g011_reduced_crosswind_revalidation_v1.json"


class CalibratedHeadwindReducedCrosswindScreenTests(unittest.TestCase):
    def test_reduced_crosswind_scenario_is_diagnostic_and_reproducible(self) -> None:
        scenario = json.loads(SCENARIOS.read_text(encoding="utf-8"))[0]

        self.assertTrue(scenario["diagnostic_only"])
        self.assertEqual(scenario["faults"], {"enabled": [], "events": []})
        self.assertEqual(scenario["weather"]["wind_speed_kt"], 8.0)
        self.assertEqual(scenario["weather"]["gust_kt"], 0.0)
        self.assertEqual(scenario["weather"]["turbulence"], 0.0)
        self.assertEqual(scenario["lateral_offset_nm"], 0.25)

    def test_profile_preserves_proven_vertical_envelope_and_adds_lateral_only(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))
        candidate = payload["profiles"][0]
        overrides = candidate["overrides"]

        self.assertEqual(overrides["glideslope_vs_gain"], 0.9)
        self.assertEqual(overrides["glideslope_vs_error_gain_near_mps_per_dot"], 1.2)
        self.assertEqual(overrides["pitch_rate_damping_gain"], 0.32)
        self.assertTrue(overrides["final_axis_convergence_heading_crab_compensation_enabled"])
        self.assertTrue(overrides["drift_compensation_wind_triangle_enabled"])
        self.assertTrue(overrides["unstable_approach_allow_converging_heading_target_recovery"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])


if __name__ == "__main__":
    unittest.main()
