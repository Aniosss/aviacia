"""Contract tests for the shared high-engine final-axis repair screen."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_final_lateral_repair_v1" / "manifest.json"
K04_CONFIG = "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_04.json"


class G011EngineFinalLateralRepairManifestTests(unittest.TestCase):
    def test_screen_is_limited_to_shared_final_axis_parameters(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = payload["profiles"]
        self.assertEqual([profile["name"] for profile in profiles], [
            "k04_base",
            "k04_tight_latch",
            "k04_closure_boost",
            "k04_tight_latch_closure_boost",
        ])
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])

        allowed = {
            "final_axis_convergence_latch_capture_lateral_m",
            "final_axis_convergence_latch_release_lateral_m",
            "final_axis_convergence_latched_max_correction_deg",
            "final_axis_convergence_latched_blend_weight",
            "final_axis_convergence_closure_boost_enabled",
            "final_axis_convergence_closure_boost_min_lateral_m",
            "final_axis_convergence_closure_boost_max_heading_error_deg",
            "final_axis_convergence_closure_boost_min_rate_mps",
            "final_axis_convergence_closure_boost_min_allowed_rate_mps",
            "final_axis_convergence_closure_boost_deg",
            "final_axis_convergence_closure_boost_near_deg",
        }
        self.assertEqual(profiles[0]["config"], K04_CONFIG)
        for profile in profiles[1:]:
            self.assertEqual(profile["base_config"], K04_CONFIG)
            self.assertFalse(profile.get("diagnostic_only", False))
            self.assertTrue(set(profile["overrides"]).issubset(allowed))

    def test_combined_variant_is_the_union_of_two_bounded_repairs(self) -> None:
        profiles = {
            profile["name"]: profile
            for profile in json.loads(MANIFEST.read_text(encoding="utf-8"))["profiles"]
        }
        combined = profiles["k04_tight_latch_closure_boost"]["overrides"]
        expected = (
            set(profiles["k04_tight_latch"]["overrides"])
            | set(profiles["k04_closure_boost"]["overrides"])
        )
        self.assertEqual(set(combined), expected)


if __name__ == "__main__":
    unittest.main()
