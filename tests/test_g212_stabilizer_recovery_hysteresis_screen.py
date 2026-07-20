from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
G211 = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "g211_stabilizer_high_path_recovery_screen_v1.json"
G212 = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "g212_stabilizer_recovery_hysteresis_screen_v1.json"


class G212StabilizerRecoveryHysteresisScreenTests(unittest.TestCase):
    def test_is_shared_diagnostic_only_and_retains_admission_gates(self) -> None:
        manifest = json.loads(G212.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]

        self.assertEqual(contract["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(contract["coverage_only"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["requires_three_replicas_for_promotion"])
        self.assertTrue(contract["requires_reference_agreement"])

    def test_changes_only_recovery_hysteresis_relative_to_g211(self) -> None:
        g211 = json.loads(G211.read_text(encoding="utf-8"))["profiles"][0]["overrides"]
        g212 = json.loads(G212.read_text(encoding="utf-8"))["profiles"][0]["overrides"]
        changed = {key for key in g211 if g211[key] != g212[key]}

        self.assertEqual(
            changed,
            {
                "intercept_capture_high_path_recovery_release_error_m",
                "intercept_capture_high_path_recovery_demand_start_error_m",
            },
        )
        self.assertEqual(g212["intercept_capture_high_path_recovery_release_error_m"], 1.0)
        self.assertEqual(g212["intercept_capture_high_path_recovery_demand_start_error_m"], 4.0)
        self.assertEqual(g212["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.45)
        self.assertEqual(g212["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.35)

    def test_materializes_without_pid_or_reference_changes(self) -> None:
        profiles = _load_profiles(G212)
        with tempfile.TemporaryDirectory() as temporary:
            materialized = _materialize_profiles(profiles, profiles[0], Path(temporary))
            candidate = load_config(str(materialized[0]["config"]))

        self.assertEqual(candidate.glideslope_vs_gain, 0.6)
        self.assertEqual(candidate.geometric_profile_vs_gain, 0.034510192870000865)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_release_error_m, 1.0)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_demand_start_error_m, 4.0)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_max_extra_descent_mps, 0.45)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_oversink_limit_mps, 5.4)


if __name__ == "__main__":
    unittest.main()
