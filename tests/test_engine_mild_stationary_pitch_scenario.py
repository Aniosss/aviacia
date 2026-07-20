from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCENARIO_PATH = (
    ROOT
    / "config"
    / "scenario_sets"
    / "diagnostics"
    / "tz_five_group_engine_mild_stationary_pitch_v1.json"
)
SCENARIO_V2_PATH = (
    ROOT
    / "config"
    / "scenario_sets"
    / "diagnostics"
    / "tz_five_group_engine_mild_stationary_pitch_v2.json"
)


class EngineMildStationaryPitchScenarioTests(unittest.TestCase):
    def test_operating_point_is_diagnostic_and_preserves_engine_condition(self) -> None:
        scenarios = json.loads(SCENARIO_PATH.read_text(encoding="utf-8"))
        self.assertEqual(len(scenarios), 1)
        scenario = scenarios[0]

        self.assertTrue(scenario["diagnostic_only"])
        self.assertEqual(scenario["dataset_layer"], "diagnostic_only")
        self.assertEqual(scenario["evaluation_scope"], "system_id_diagnostic_only")
        self.assertEqual(scenario["source_scenario"], "tz_five_group_pilot40_v1_train_0006")
        self.assertEqual(scenario["lateral_offset_nm"], 0.0)
        self.assertEqual(scenario["intercept_angle_deg"], 0.0)
        self.assertEqual(scenario["post_spawn_velocity_lock_s"], 15.0)
        self.assertEqual(scenario["startup_recovery_target_vs_mps"], -3.8)
        self.assertEqual(scenario["weather"]["wind_speed_kt"], 12.0)
        self.assertEqual(scenario["weather"]["turbulence"], 0.0)
        self.assertEqual(scenario["faults"]["enabled"], ["engine_asymmetry"])
        self.assertEqual(scenario["faults"]["engine_asymmetry_side"], "left")
        self.assertEqual(scenario["faults"]["engine_asymmetry_ratio"], 0.096)

    def test_v2_changes_only_the_data_directed_vertical_operating_point(self) -> None:
        v1 = json.loads(SCENARIO_PATH.read_text(encoding="utf-8"))[0]
        v2 = json.loads(SCENARIO_V2_PATH.read_text(encoding="utf-8"))[0]
        ignored = {"name", "random_seed", "initial_vertical_speed_mps", "startup_recovery_target_vs_mps", "diagnostic_operating_point", "diagnostic_rationale"}

        self.assertEqual(v2["initial_vertical_speed_mps"], -4.2)
        self.assertEqual(v2["startup_recovery_target_vs_mps"], -4.2)
        self.assertEqual(v2["diagnostic_operating_point"]["trajectory_vertical_speed_mps"], -4.2)
        self.assertEqual(
            {key: value for key, value in v1.items() if key not in ignored},
            {key: value for key, value in v2.items() if key not in ignored},
        )


if __name__ == "__main__":
    unittest.main()
