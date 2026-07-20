"""Contract tests for the shared high-engine vertical-residual screen."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_final_vertical_repair_v1" / "manifest.json"
K04_CONFIG = "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_04.json"
CLOSURE_KEYS = {
    "final_axis_convergence_closure_boost_enabled",
    "final_axis_convergence_closure_boost_min_lateral_m",
    "final_axis_convergence_closure_boost_max_heading_error_deg",
    "final_axis_convergence_closure_boost_min_rate_mps",
    "final_axis_convergence_closure_boost_min_allowed_rate_mps",
    "final_axis_convergence_closure_boost_deg",
    "final_axis_convergence_closure_boost_near_deg",
}
VERTICAL_KEYS = {
    "final_above_profile_guard_distance_m",
    "final_above_profile_guard_error_m",
    "final_above_profile_target_vs_mps",
}


class G011EngineFinalVerticalRepairManifestTests(unittest.TestCase):
    def test_variants_keep_one_shared_lateral_policy(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = payload["profiles"]
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertEqual(
            [profile["name"] for profile in profiles],
            [
                "k04_closure_boost_control",
                "k04_closure_boost_above_guard_gentle",
                "k04_closure_boost_above_guard_moderate",
            ],
        )
        control = profiles[0]["overrides"]
        self.assertTrue(control["final_axis_convergence_closure_boost_enabled"])
        for profile in profiles:
            self.assertEqual(profile["base_config"], K04_CONFIG)
            self.assertFalse(profile.get("diagnostic_only", False))
            self.assertEqual({key: profile["overrides"][key] for key in CLOSURE_KEYS}, control)
            self.assertTrue(set(profile["overrides"]).issubset(CLOSURE_KEYS | VERTICAL_KEYS))

    def test_vertical_guard_strength_is_bounded_and_ordered(self) -> None:
        profiles = {
            profile["name"]: profile["overrides"]
            for profile in json.loads(MANIFEST.read_text(encoding="utf-8"))["profiles"]
        }
        gentle = profiles["k04_closure_boost_above_guard_gentle"]
        moderate = profiles["k04_closure_boost_above_guard_moderate"]
        self.assertGreater(moderate["final_above_profile_guard_distance_m"], gentle["final_above_profile_guard_distance_m"])
        self.assertLess(moderate["final_above_profile_guard_error_m"], gentle["final_above_profile_guard_error_m"])
        self.assertLess(moderate["final_above_profile_target_vs_mps"], gentle["final_above_profile_target_vs_mps"])
        self.assertGreaterEqual(gentle["final_above_profile_target_vs_mps"], -5.0)
        self.assertGreaterEqual(moderate["final_above_profile_target_vs_mps"], -5.0)


if __name__ == "__main__":
    unittest.main()
