from __future__ import annotations

import json
import unittest
from pathlib import Path


class DevelopmentVerticalErrorGainScheduleProfileTests(unittest.TestCase):
    def test_profiles_are_offline_only_and_bounded(self) -> None:
        root = Path(__file__).resolve().parents[1]
        payload = json.loads(
            (root / "config/pid_profiles/development_vertical_error_gain_schedule_v1.json").read_text(
                encoding="utf-8"
            )
        )

        contract = payload["selection_contract"]
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["live_screen_allowed"])
        for profile in payload["profiles"][1:]:
            overrides = profile["overrides"]
            self.assertGreater(overrides["glideslope_vs_gain_error_start_mps"], 0.0)
            self.assertGreater(
                overrides["glideslope_vs_gain_error_full_mps"],
                overrides["glideslope_vs_gain_error_start_mps"],
            )
            self.assertGreaterEqual(overrides["glideslope_vs_gain_error_min_scale"], 0.0)
            self.assertLessEqual(overrides["glideslope_vs_gain_error_min_scale"], 1.0)

    def test_live_screen_manifest_remains_development_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        payload = json.loads(
            (
                root
                / "config/pid_profiles/development_wide_offset_vertical_error_gain_live_screen_v1.json"
            ).read_text(encoding="utf-8")
        )

        contract = payload["selection_contract"]
        self.assertTrue(contract["live_screen_allowed"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        overrides = payload["profiles"][0]["overrides"]
        self.assertEqual(overrides["glideslope_vs_gain_error_start_mps"], 0.75)
        self.assertEqual(overrides["glideslope_vs_gain_error_full_mps"], 1.75)
        self.assertEqual(overrides["glideslope_vs_gain_error_min_scale"], 0.75)
        self.assertTrue(overrides["unstable_approach_allow_converging_lateral_recovery"])
        self.assertEqual(overrides["unstable_approach_recovery_min_distance_m"], 1500.0)
        self.assertEqual(overrides["unstable_approach_recovery_max_lateral_m"], 150.0)
        self.assertEqual(overrides["unstable_approach_recovery_min_closure_rate_mps"], 0.5)

    def test_final_axis_boost_screen_changes_only_bounded_lateral_boost(self) -> None:
        root = Path(__file__).resolve().parents[1]
        base = json.loads(
            (
                root
                / "config/pid_profiles/development_wide_offset_vertical_error_gain_live_screen_v1.json"
            ).read_text(encoding="utf-8")
        )
        candidate = json.loads(
            (
                root
                / "config/pid_profiles/development_wide_offset_vertical_error_gain_final_axis_boost_v2.json"
            ).read_text(encoding="utf-8")
        )

        self.assertTrue(candidate["selection_contract"]["live_screen_allowed"])
        self.assertFalse(candidate["selection_contract"]["training_label_allowed"])
        self.assertFalse(candidate["selection_contract"]["pilot40_outcome_allowed"])
        self.assertFalse(candidate["selection_contract"]["library_promotion_allowed"])
        base_overrides = base["profiles"][0]["overrides"]
        candidate_overrides = candidate["profiles"][0]["overrides"]
        changed = {
            key: value
            for key, value in candidate_overrides.items()
            if base_overrides.get(key) != value
        }
        self.assertEqual(
            set(candidate_overrides),
            set(base_overrides)
            | {
                "final_axis_convergence_closure_boost_enabled",
                "final_axis_convergence_closure_boost_min_lateral_m",
                "final_axis_convergence_closure_boost_max_heading_error_deg",
                "final_axis_convergence_closure_boost_min_rate_mps",
                "final_axis_convergence_closure_boost_min_allowed_rate_mps",
                "final_axis_convergence_closure_boost_deg",
                "final_axis_convergence_closure_boost_near_deg",
            },
        )
        self.assertEqual(
            changed,
            {
                "final_axis_convergence_closure_boost_enabled": True,
                "final_axis_convergence_closure_boost_min_lateral_m": 18.0,
                "final_axis_convergence_closure_boost_max_heading_error_deg": 6.0,
                "final_axis_convergence_closure_boost_min_rate_mps": 0.0,
                "final_axis_convergence_closure_boost_min_allowed_rate_mps": -5.0,
                "final_axis_convergence_closure_boost_deg": 0.8,
                "final_axis_convergence_closure_boost_near_deg": 0.8,
            },
        )

    def test_early_latch_release_changes_only_the_evidence_backed_gate(self) -> None:
        root = Path(__file__).resolve().parents[1]
        prior = json.loads(
            (
                root
                / "config/pid_profiles/development_wide_offset_vertical_error_gain_final_axis_boost_v2.json"
            ).read_text(encoding="utf-8")
        )
        candidate = json.loads(
            (
                root
                / "config/pid_profiles/development_wide_offset_vertical_error_gain_latch_release_v3.json"
            ).read_text(encoding="utf-8")
        )
        prior_overrides = prior["profiles"][0]["overrides"]
        candidate_overrides = candidate["profiles"][0]["overrides"]
        self.assertEqual(set(candidate_overrides), set(prior_overrides) | {"final_axis_convergence_latch_release_lateral_m"})
        changed = {
            key: value
            for key, value in candidate_overrides.items()
            if prior_overrides.get(key) != value
        }
        self.assertEqual(changed, {"final_axis_convergence_latch_release_lateral_m": 18.0})


if __name__ == "__main__":
    unittest.main()
