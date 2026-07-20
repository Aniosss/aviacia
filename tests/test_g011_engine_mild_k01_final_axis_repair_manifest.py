"""Bound the medium-engine XTE repair screen to final-axis lateral controls."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_mild_k01_final_axis_repair_v1.json"
VALIDATION_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_mild_k01_latch3_validation.json"
CLOSURE_RATE_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_mild_k01_closure_rate_screen_v1.json"
BASE = "config/pid_profiles/g011_library_v1/engine_asymmetry_mild_k01.json"


class G011EngineMildK01FinalAxisRepairManifestTests(unittest.TestCase):
    def test_repair_is_limited_to_existing_final_axis_lateral_fields(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = payload["profiles"]
        allowed = set(payload["selection_contract"]["allowed_override_fields"])

        self.assertTrue(payload["selection_contract"]["requires_strict_tz"])
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertEqual(profiles[0]["config"], BASE)
        for profile in profiles[1:]:
            self.assertEqual(profile["base_config"], BASE)
            self.assertTrue(profile["diagnostic_only"])
            self.assertTrue(set(profile["overrides"]).issubset(allowed))

    def test_repair_does_not_increase_lateral_authority(self) -> None:
        profiles = {profile["name"]: profile for profile in json.loads(MANIFEST.read_text(encoding="utf-8"))["profiles"]}
        self.assertEqual(profiles["engine_mild_k01_latch3"]["overrides"], {
            "final_axis_convergence_latch_capture_lateral_m": 3.0,
            "final_axis_convergence_latch_release_lateral_m": 12.0,
        })
        self.assertEqual(profiles["engine_mild_k01_latch3_early_boost"]["overrides"], {
            "final_axis_convergence_latch_capture_lateral_m": 3.0,
            "final_axis_convergence_latch_release_lateral_m": 12.0,
            "final_axis_convergence_closure_boost_min_lateral_m": 3.0,
        })

    def test_validation_manifest_contains_only_the_selected_profile(self) -> None:
        payload = json.loads(VALIDATION_MANIFEST.read_text(encoding="utf-8"))
        self.assertEqual(payload["base_profile"], "engine_mild_k01_latch3")
        self.assertEqual([profile["name"] for profile in payload["profiles"]], ["engine_mild_k01_latch3"])
        self.assertEqual(payload["profiles"][0]["base_config"], BASE)
        self.assertEqual(payload["profiles"][0]["overrides"], {
            "final_axis_convergence_latch_capture_lateral_m": 3.0,
            "final_axis_convergence_latch_release_lateral_m": 12.0,
        })

    def test_closure_rate_screen_changes_only_the_evidence_backed_gate(self) -> None:
        payload = json.loads(CLOSURE_RATE_MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}

        self.assertTrue(payload["selection_contract"]["requires_strict_tz"])
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertEqual(
            payload["selection_contract"]["allowed_override_fields"],
            ["final_axis_convergence_closure_boost_min_rate_mps"],
        )
        self.assertEqual(profiles["engine_mild_k01_control"]["config"], BASE)
        self.assertEqual(
            profiles["engine_mild_k01_closure_rate_1p2"]["overrides"],
            {"final_axis_convergence_closure_boost_min_rate_mps": 1.2},
        )
        self.assertEqual(
            profiles["engine_mild_k01_closure_rate_1p4"]["overrides"],
            {"final_axis_convergence_closure_boost_min_rate_mps": 1.4},
        )


if __name__ == "__main__":
    unittest.main()
