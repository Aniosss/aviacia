from __future__ import annotations

import unittest

from scripts.make_g011_fault_calibration_scenarios import build_calibration_scenarios


class G011FaultCalibrationScenarioTests(unittest.TestCase):
    def test_builds_one_fault_cases_without_mutating_nominal(self) -> None:
        nominal = {
            "name": "tz_three_group_v1_train_0000",
            "random_seed": 2026071201,
            "weather": {"wind_speed_kt": 0.0},
            "faults": {"enabled": [], "events": []},
        }

        scenarios = build_calibration_scenarios([nominal])

        self.assertEqual(len(scenarios), 4)
        self.assertEqual(nominal["faults"], {"enabled": [], "events": []})
        self.assertEqual({item["fault_category"] for item in scenarios}, {"gear", "stabilizer", "engine"})
        self.assertTrue(all(item["dataset_role"] == "calibration_diagnostic" for item in scenarios))
        self.assertTrue(all(item["dataset_layer"] == "diagnostic_only" for item in scenarios))
        self.assertTrue(all(item["diagnostic_only"] is True for item in scenarios))
        self.assertTrue(all(len(item["faults"]["enabled"]) == 1 for item in scenarios))
        self.assertEqual(scenarios[0]["random_seed"], 2026081202)

    def test_requires_accepted_nominal_source(self) -> None:
        with self.assertRaisesRegex(ValueError, "tz_three_group_v1_train_0000"):
            build_calibration_scenarios([{"name": "some_other_scenario"}])


if __name__ == "__main__":
    unittest.main()
