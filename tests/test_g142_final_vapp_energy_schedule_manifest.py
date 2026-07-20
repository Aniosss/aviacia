from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "config" / "pid_profiles" / "g142_k15_final_vapp_energy_schedule_headwind_smoke_manifest_v1.json"


class G142FinalVappEnergyScheduleManifestTests(unittest.TestCase):
    def test_is_a_single_diagnostic_speed_reference_experiment(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        for key in (
            "coverage_only",
            "requires_reference_agreement",
            "per_scenario_pid_forbidden",
        ):
            self.assertTrue(contract[key])
        for key in (
            "training_label_allowed",
            "library_promotion_allowed",
            "pid_gain_change_allowed",
            "runtime_switching_allowed",
        ):
            self.assertFalse(contract[key])

        self.assertEqual(len(payload["profiles"]), 1)
        profile = payload["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(overrides["final_speed_target_mps"], 72.0)
        self.assertEqual(overrides["final_speed_schedule_start_distance_m"], 8500.0)
        self.assertEqual(overrides["final_speed_schedule_full_distance_m"], 2500.0)
        self.assertNotIn("speed_target_mps", overrides)
        self.assertNotIn("pid.glideslope.kp", overrides)
        self.assertNotIn("pid.speed.kp", overrides)


if __name__ == "__main__":
    unittest.main()
