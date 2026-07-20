from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_engine_early_final_axis_handoff_v1" / "manifest.json"


class EngineEarlyFinalAxisHandoffManifestTests(unittest.TestCase):
    def test_profile_is_diagnostic_only_and_preserves_the_fault_contract(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))

        self.assertEqual(payload["scope"]["fault_group"], "engine")
        self.assertEqual(payload["scope"]["side"], "left")
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertFalse(payload["scope"]["library_promotion_allowed"])
        self.assertTrue(payload["selection_contract"]["requires_strict_tz"])
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])

    def test_candidate_changes_only_the_final_axis_start_distance(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile["overrides"] for profile in payload["profiles"]}
        control = profiles["engine_left_brake_5200_control"]
        candidate = profiles["engine_left_brake_5200_axis_10000m"]

        self.assertEqual(
            candidate,
            {
                **control,
                "final_axis_convergence_distance_m": 10000.0,
            },
        )
        self.assertTrue(candidate["large_offset_lateral_enabled"])
        self.assertFalse(candidate["large_offset_lateral_final_axis_handoff_enabled"])
        self.assertEqual(candidate["large_offset_lateral_release_m"], 40.0)


if __name__ == "__main__":
    unittest.main()
