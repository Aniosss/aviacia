from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class HeadwindIlsNearCorrection120CrosswindAxisProfileTests(unittest.TestCase):
    def test_screen_only_adds_bounded_lateral_guidance_to_120_profile(self) -> None:
        baseline = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_screen_v1.json").read_text(encoding="utf-8")
        )["profiles"][0]
        candidate = json.loads(
            (BASE / "calibrated_headwind_ils_near_correction_120_crosswind_axis_screen_v1.json").read_text(encoding="utf-8")
        )["profiles"][0]
        changed = {
            key: value
            for key, value in candidate["overrides"].items()
            if baseline["overrides"].get(key) != value
        }

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(candidate["overrides"]["glideslope_vs_error_gain_near_mps_per_dot"], 1.2)
        self.assertEqual(set(changed), {
            "final_axis_convergence_enabled",
            "final_axis_convergence_distance_m",
            "final_axis_convergence_min_lateral_m",
            "final_axis_convergence_max_lateral_m",
            "final_axis_convergence_heading_error_deg",
            "final_axis_convergence_gain_deg_per_m",
            "final_axis_convergence_max_correction_deg",
            "final_axis_convergence_blend_weight",
            "final_axis_convergence_latch_enabled",
            "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_capture_heading_error_deg",
            "final_axis_convergence_latch_release_lateral_m",
            "final_axis_convergence_latch_release_heading_error_deg",
            "final_axis_convergence_latched_max_correction_deg",
            "final_axis_convergence_latched_blend_weight",
            "final_axis_convergence_suppress_drift_enabled",
            "drift_compensation_enabled",
            "drift_compensation_intercept_enabled",
            "drift_compensation_distance_m",
            "drift_compensation_min_abs_lateral_m",
            "drift_compensation_max_abs_lateral_m",
            "drift_compensation_max_abs_heading_error_deg",
            "drift_compensation_min_abs_crosswind_mps",
            "drift_compensation_lateral_gain_deg_per_m",
            "drift_compensation_wind_triangle_enabled",
            "drift_compensation_wind_triangle_scale",
            "drift_compensation_max_correction_deg",
            "drift_compensation_blend_weight",
            "drift_compensation_preserve_stronger_intercept",
            "drift_compensation_preserve_geometric_intercept",
            "drift_compensation_preserve_geometric_min_abs_lateral_m",
            "drift_compensation_preserve_geometric_max_intercept_deg",
            "drift_compensation_final_axis_feedforward_enabled",
            "drift_compensation_final_axis_feedforward_weight",
        })
        self.assertEqual(candidate["overrides"]["final_axis_convergence_max_correction_deg"], 3.0)
        self.assertEqual(candidate["overrides"]["drift_compensation_max_correction_deg"], 4.0)


if __name__ == "__main__":
    unittest.main()
