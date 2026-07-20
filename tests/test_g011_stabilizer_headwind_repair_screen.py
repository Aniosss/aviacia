from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "config" / "scenario_sets" / "g011_stabilizer_headwind_repair_train_v1" / "suite.json"
PROFILES = ROOT / "config" / "pid_profiles" / "g011_stabilizer_k04_shared_vertical_repair_screen_v1.json"


class G011StabilizerHeadwindRepairScreenTests(unittest.TestCase):
    def test_screen_uses_one_bounded_train_only_stabilizer_case(self) -> None:
        scenarios = json.loads(SCENARIOS.read_text(encoding="utf-8"))

        self.assertEqual(len(scenarios), 1)
        scenario = scenarios[0]
        self.assertEqual(scenario["dataset_split"], "train")
        self.assertEqual(scenario["dataset_role"], "bounded_profile_repair_screen")
        self.assertEqual(scenario["faults"]["enabled"], ["stabilizer_bias"])
        self.assertEqual(scenario["faults"]["stabilizer_bias_deg"], -0.5825)
        self.assertEqual(scenario["faults"]["pitch_effectiveness"], 0.919)
        self.assertLessEqual(scenario["weather"]["wind_speed_kt"], 15.0)
        self.assertLessEqual(scenario["weather"]["gust_kt"], 5.0)

    def test_screen_is_shared_bounded_vertical_diagnostic(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}

        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "stabilizer_bias")
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        self.assertEqual(set(profiles), {"k04_current_reference", "k04_intercept_vs_governor", "k04_governor_vertical_damped"})
        for profile in profiles.values():
            self.assertTrue(profile["diagnostic_only"])
            overrides = profile.get("overrides", {})
            self.assertNotIn("roll_heading_gain", overrides)
            self.assertNotIn("speed_target_mps", overrides)
            self.assertNotIn("flare_min_pitch_command_deg", overrides)


if __name__ == "__main__":
    unittest.main()
