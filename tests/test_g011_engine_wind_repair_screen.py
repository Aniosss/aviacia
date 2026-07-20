from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "config" / "scenario_sets" / "g011_engine_wind_repair_train_v1" / "suite.json"
PROFILES = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_mild_early_axis_wind_repair_screen_v1.json"


class G011EngineWindRepairScreenTests(unittest.TestCase):
    def test_screen_uses_train_only_bounded_engine_cases(self) -> None:
        scenarios = json.loads(SCENARIOS.read_text(encoding="utf-8"))
        self.assertEqual(len(scenarios), 2)
        self.assertEqual({row["dataset_split"] for row in scenarios}, {"train"})
        self.assertEqual({row["faults"]["engine_asymmetry_side"] for row in scenarios}, {"left", "right"})
        for row in scenarios:
            weather = row["weather"]
            self.assertLessEqual(weather["wind_speed_kt"], 15.0)
            self.assertLessEqual(weather["gust_kt"], 5.0)
            self.assertEqual(row["faults"]["engine_asymmetry_ratio"], 0.096)

    def test_screen_compares_one_fixed_lateral_wind_delta(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        profiles = {row["name"]: row for row in payload["profiles"]}
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        self.assertTrue(profiles["engine_mild_early_axis_control"]["diagnostic_only"])
        candidate = profiles["engine_mild_early_axis_wind_triangle"]
        self.assertTrue(candidate["diagnostic_only"])
        self.assertEqual(candidate["base_config"], profiles["engine_mild_early_axis_control"]["config"])
        self.assertTrue(candidate["overrides"]["drift_compensation_wind_triangle_enabled"])
        self.assertFalse(candidate["overrides"]["final_axis_convergence_suppress_drift_enabled"])


if __name__ == "__main__":
    unittest.main()
