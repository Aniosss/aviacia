from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.collect_xppython_scenarios import load_scenarios
from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles, _scenario_is_diagnostic_only

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "config" / "development_scenarios" / "wide_offset_lateral_capture_v1.json"
PROFILES = ROOT / "config" / "pid_profiles" / "wide_offset_lateral_capture_diagnostics_v1.json"


class WideOffsetLateralCaptureDiagnosticsTests(unittest.TestCase):
    def test_scenarios_are_excluded_from_pilot40_and_labels(self) -> None:
        payload = json.loads(SCENARIOS.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        scenarios = payload["scenarios"]

        self.assertEqual(contract["dataset_role"], "development_only")
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["frozen_test_replacement_allowed"])
        self.assertEqual(len(scenarios), 4)
        self.assertEqual({row["dataset_role"] for row in scenarios}, {"development_only"})
        self.assertEqual({row["supervision_role"] for row in scenarios}, {"excluded"})
        self.assertTrue(all(abs(float(row["lateral_offset_nm"])) >= 0.75 for row in scenarios))
        self.assertEqual(load_scenarios(SCENARIOS), scenarios)
        self.assertTrue(_scenario_is_diagnostic_only(scenarios[0]))
        self.assertTrue(_scenario_is_diagnostic_only(scenarios[2]))
        self.assertTrue(
            _scenario_is_diagnostic_only({"dataset_role": "frozen_test", "supervision_role": "pid_correction"})
        )
        self.assertTrue(_scenario_is_diagnostic_only({"supervision_role": "shield_safety_only"}))
        self.assertFalse(_scenario_is_diagnostic_only({"dataset_role": "train", "supervision_role": "pid_correction"}))

    def test_profiles_do_not_change_pid_or_vertical_law(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        profiles = {row["name"]: row for row in payload["profiles"]}
        base = profiles["frozen_baseline"]
        capture = profiles["wide_offset_lateral_capture"]["overrides"]
        wind = profiles["wide_offset_lateral_capture_with_wind_feedforward"]["overrides"]
        crab_axis = profiles["wide_offset_lateral_capture_crosswind_crab_axis"]["overrides"]

        self.assertTrue(contract["diagnostic_only"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertEqual(contract["tunable_pid_parameter_count"], 0)
        self.assertEqual(base["overrides"], {})
        self.assertTrue(capture["large_offset_lateral_enabled"])
        self.assertEqual(capture["intercept_lateral_arm_m"], 60.0)
        self.assertEqual(capture["intercept_target_heading_arm_deg"], 3.0)
        self.assertEqual(
            {key for key in capture if key.startswith(("pid.", "glideslope_", "pitch_", "speed_", "flare_"))},
            set(),
        )
        self.assertEqual(
            {key: value for key, value in wind.items() if not key.startswith("drift_compensation_")},
            capture,
        )
        self.assertTrue(wind["drift_compensation_geometric_wind_feedforward_enabled"])
        self.assertTrue(crab_axis["unstable_approach_heading_crab_compensation_enabled"])
        self.assertTrue(crab_axis["final_axis_convergence_heading_crab_compensation_enabled"])
        self.assertFalse(crab_axis["final_axis_convergence_suppress_drift_enabled"])
        self.assertTrue(crab_axis["drift_compensation_final_axis_feedforward_enabled"])
        self.assertEqual(
            {key for key in crab_axis if key.startswith(("pid.", "glideslope_", "pitch_", "speed_", "flare_"))},
            set(),
        )

    def test_base_config_only_control_profile_materializes_without_copying_it(self) -> None:
        profiles = _load_profiles(PROFILES)
        base = next(profile for profile in profiles if profile["name"] == "frozen_baseline")
        with tempfile.TemporaryDirectory() as temp_dir:
            materialized = _materialize_profiles(profiles, base, Path(temp_dir))
        control = next(profile for profile in materialized if profile["name"] == "frozen_baseline")
        self.assertEqual(control["config"], base["base_config"])


if __name__ == "__main__":
    unittest.main()
