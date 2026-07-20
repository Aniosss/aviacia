from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]


class G214StabilizerSoftHighPathRecoveryScreenTests(unittest.TestCase):
    def test_changes_only_the_bounded_high_path_director_authority_from_g212(self) -> None:
        g212 = json.loads(
            (ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/g212_stabilizer_recovery_hysteresis_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]["overrides"]
        payload = json.loads(
            (ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/g214_stabilizer_soft_high_path_recovery_headwind_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )
        contract = payload["selection_contract"]
        candidate = payload["profiles"][0]
        overrides = candidate["overrides"]

        self.assertTrue(contract["coverage_only"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertTrue(candidate["diagnostic_only"])
        changed = {
            key
            for key in set(g212) | set(overrides)
            if g212.get(key) != overrides.get(key)
        }
        self.assertEqual(
            changed,
            {
                "intercept_capture_high_path_recovery_max_extra_descent_mps",
                "intercept_capture_high_path_recovery_pitch_gain_deg_per_m",
                "intercept_capture_high_path_recovery_max_pitch_assist_deg",
            },
        )

    def test_materializes_the_predeclared_bounds(self) -> None:
        manifest = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/g214_stabilizer_soft_high_path_recovery_headwind_screen_v1.json"
        profiles = _load_profiles(manifest)
        with tempfile.TemporaryDirectory() as temporary:
            materialized = _materialize_profiles(profiles, profiles[0], Path(temporary))
            candidate = load_config(str(materialized[0]["config"]))

        self.assertEqual(candidate.intercept_capture_high_path_recovery_max_extra_descent_mps, 0.25)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_pitch_gain_deg_per_m, 0.01)
        self.assertEqual(candidate.intercept_capture_high_path_recovery_max_pitch_assist_deg, 0.18)
        self.assertEqual(candidate.glideslope_vs_gain, 0.6)


if __name__ == "__main__":
    unittest.main()
