from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "crosswind_large_offset_axis_handoff_replay_v1.json"
)


class CrosswindLargeOffsetAxisHandoffReplayTests(unittest.TestCase):
    def test_screen_changes_only_lateral_capture_and_handoff_gates(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["frozen_baseline"]
        candidate = profiles["crosswind_large_offset_axis_handoff"]

        self.assertEqual(control["overrides"], {})
        self.assertEqual(
            candidate["overrides"],
            {
                "large_offset_lateral_enabled": True,
                "geometric_lateral_max_correction_deg": 12.0,
                "large_offset_lateral_release_m": 160.0,
                "large_offset_lateral_release_heading_error_deg": 4.0,
                "large_offset_lateral_release_localizer_dots": 2.5,
                "final_axis_convergence_distance_m": 22000.0,
                "final_axis_convergence_max_lateral_m": 800.0,
                "final_axis_convergence_heading_error_deg": 12.0,
                "final_axis_convergence_max_correction_deg": 3.0,
                "final_axis_convergence_blend_weight": 0.8,
            },
        )
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)

    def test_converged_gate_keeps_the_same_lateral_policy_and_adds_only_phase_guards(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        handoff = profiles["crosswind_large_offset_axis_handoff"]["overrides"]
        gated = profiles["crosswind_large_offset_axis_handoff_converged_gate"]["overrides"]

        self.assertEqual(
            gated,
            {
                **handoff,
                "intercept_lateral_arm_m": 35.0,
                "intercept_target_heading_arm_deg": 1.5,
            },
        )

    def test_late_release_retains_wide_capture_until_the_lateral_phase_gate(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        gated = profiles["crosswind_large_offset_axis_handoff_converged_gate"]["overrides"]
        late_release = profiles["crosswind_large_offset_axis_handoff_late_release"]["overrides"]

        self.assertEqual(
            late_release,
            {
                **gated,
                "large_offset_lateral_release_m": 35.0,
            },
        )

    def test_late_closure_screen_changes_only_the_wide_capture_lookahead_floor(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        late_release = profiles["crosswind_large_offset_axis_handoff_late_release"]["overrides"]

        for name, lookahead_m in (
            ("crosswind_large_offset_late_closure_1200m", 1200.0),
            ("crosswind_large_offset_late_closure_800m", 800.0),
            ("crosswind_large_offset_late_closure_500m", 500.0),
        ):
            self.assertEqual(
                profiles[name]["overrides"],
                {
                    **late_release,
                    "large_offset_lateral_lookahead_min_m": lookahead_m,
                },
            )

    def test_final_axis_handoff_is_opt_in_and_bounded_to_the_late_capture_window(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        candidate = profiles["crosswind_large_offset_final_axis_handoff_1200m"]["overrides"]

        self.assertTrue(candidate["large_offset_lateral_final_axis_handoff_enabled"])
        self.assertTrue(candidate["final_axis_convergence_enabled"])
        self.assertEqual(candidate["large_offset_lateral_lookahead_min_m"], 1200.0)
        self.assertEqual(candidate["final_axis_convergence_distance_m"], 6500.0)
        self.assertEqual(candidate["final_axis_convergence_min_lateral_m"], 35.0)
        self.assertEqual(candidate["final_axis_convergence_max_lateral_m"], 110.0)
        self.assertLessEqual(candidate["final_axis_convergence_max_correction_deg"], 3.2)


if __name__ == "__main__":
    unittest.main()
