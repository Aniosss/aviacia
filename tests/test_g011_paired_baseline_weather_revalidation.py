from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PAIRED = ROOT / "config" / "scenario_sets" / "diagnostics" / "g011_paired_steady_headwind_12kt_v1.json"
REVALIDATION = ROOT / "config" / "scenario_sets" / "diagnostics" / "g011_paired_baseline_weather_revalidation_v1.json"


class PairedBaselineWeatherRevalidationTests(unittest.TestCase):
    def test_weather_is_the_only_flight_condition_that_changes(self) -> None:
        source = json.loads(PAIRED.read_text(encoding="utf-8"))[0]
        scenarios = json.loads(REVALIDATION.read_text(encoding="utf-8"))
        self.assertEqual([scenario["weather_mode"] for scenario in scenarios], [
            "crosswind_left", "crosswind_right", "headwind_gust",
        ])

        excluded = {"name", "random_seed", "weather", "weather_mode", "dataset_role"}
        source_flight = {key: value for key, value in source.items() if key not in excluded}
        for scenario in scenarios:
            self.assertTrue(scenario["diagnostic_only"])
            self.assertEqual(scenario["dataset_layer"], "diagnostic_only")
            self.assertEqual(scenario["faults"], {"enabled": [], "events": []})
            self.assertEqual(
                {key: value for key, value in scenario.items() if key not in excluded},
                source_flight,
            )

    def test_weather_matches_the_pilot40_envelope_and_is_seeded(self) -> None:
        scenarios = json.loads(REVALIDATION.read_text(encoding="utf-8"))
        by_mode = {scenario["weather_mode"]: scenario["weather"] for scenario in scenarios}
        self.assertEqual(by_mode["crosswind_left"]["wind_dir_deg"], 345.079)
        self.assertEqual(by_mode["crosswind_right"]["wind_dir_deg"], 165.079)
        self.assertEqual(by_mode["headwind_gust"]["wind_dir_deg"], 75.079)
        self.assertEqual(by_mode["headwind_gust"]["wind_speed_kt"], 12.0)
        self.assertEqual(by_mode["headwind_gust"]["gust_kt"], 4.0)
        for weather in by_mode.values():
            self.assertEqual(weather["gust_period_s"], 8.0)
            self.assertEqual(weather["gust_phase_deg"], 30.0)
            self.assertLessEqual(weather["wind_speed_kt"], 12.0)
            self.assertLessEqual(weather["gust_kt"], 4.0)


if __name__ == "__main__":
    unittest.main()
