"""Contract for the bounded medium-engine latch-release diagnostic screen."""

from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_mild_k01_latch_release_screen_v1.json"
VALIDATION_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_mild_k01_latch_release6_validation.json"
K01_CONFIG = "config/pid_profiles/g011_library_v1/engine_asymmetry_mild_k01.json"


class G011EngineMildLatchReleaseScreenTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_limited_to_latch_geometry(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertTrue(contract["diagnostic_only"])
        self.assertEqual(
            set(contract["allowed_override_fields"]),
            {
                "final_axis_convergence_latch_capture_lateral_m",
                "final_axis_convergence_latch_release_lateral_m",
            },
        )

        profiles = payload["profiles"]
        self.assertEqual(
            [profile["name"] for profile in profiles],
            [
                "engine_mild_k01_control",
                "engine_mild_k01_latch3_release8",
                "engine_mild_k01_latch3_release6",
                "engine_mild_k01_latch3_release4",
            ],
        )
        self.assertEqual(profiles[0]["config"], K01_CONFIG)
        for profile, release_m in zip(profiles[1:], (8.0, 6.0, 4.0), strict=True):
            self.assertEqual(profile["base_config"], K01_CONFIG)
            self.assertTrue(profile["diagnostic_only"])
            self.assertEqual(profile["overrides"]["final_axis_convergence_latch_capture_lateral_m"], 3.0)
            self.assertEqual(profile["overrides"]["final_axis_convergence_latch_release_lateral_m"], release_m)
            self.assertEqual(set(profile["overrides"]), set(contract["allowed_override_fields"]))

    def test_validation_manifest_freezes_the_screen_winner_without_scope_expansion(self) -> None:
        payload = json.loads(VALIDATION_MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertTrue(contract["requires_three_replicas"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["live_switching_allowed"])
        self.assertEqual(
            set(contract["allowed_override_fields"]),
            {
                "final_axis_convergence_latch_capture_lateral_m",
                "final_axis_convergence_latch_release_lateral_m",
            },
        )
        self.assertEqual(len(payload["profiles"]), 1)
        profile = payload["profiles"][0]
        self.assertEqual(profile["name"], "engine_mild_k01_latch3_release6")
        self.assertEqual(profile["base_config"], K01_CONFIG)
        self.assertEqual(
            profile["overrides"],
            {
                "final_axis_convergence_latch_capture_lateral_m": 3.0,
                "final_axis_convergence_latch_release_lateral_m": 6.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
