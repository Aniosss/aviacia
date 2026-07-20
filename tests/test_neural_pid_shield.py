from __future__ import annotations

import unittest

from scripts.neural_pid_shield import evaluate_runtime_safety, shield_pid_corrections


class NeuralPidShieldTest(unittest.TestCase):
    def test_absolute_sign_rule_preserves_positive_live_gain(self) -> None:
        result = shield_pid_corrections(
            {"gain": -0.5},
            config={
                "absolute_sign_consistency": {
                    "gain": {"frozen_baseline": 0.2, "required_sign": "non_negative"}
                }
            },
        )

        self.assertEqual(result["shielded_pid_corrections"]["gain"], -0.2)
        self.assertIn("sign_consistency", result["activated_kinds"])

    def test_runtime_safety_falls_back_on_low_confidence_and_tracking_error(self) -> None:
        result = evaluate_runtime_safety(
            {
                "observer_confidence": 0.4,
                "abs_tracking_error_m": 30.0,
                "abs_vs_tracking_error_mps": 0.3,
                "command_age_ms": 40.0,
            },
            config={
                "penalty_runtime_safety": 3.0,
                "runtime_safety": {
                    "enabled": True,
                    "require_for_live_application": True,
                    "min_observer_confidence": 0.6,
                    "max_abs_tracking_error_m": 25.0,
                    "max_abs_vs_tracking_error_mps": 2.0,
                    "max_command_age_ms": 250.0,
                },
            },
        )

        self.assertTrue(result["evaluated"])
        self.assertTrue(result["fallback_to_baseline_required"])
        self.assertFalse(result["live_application_allowed"])
        self.assertEqual(result["activation_count"], 2)

    def test_dwell_limit_holds_previous_correction_before_next_change(self) -> None:
        result = shield_pid_corrections(
            {"gain": 0.3},
            previous={"gain": 0.1},
            dwell_steps_since_change=2,
            config={"minimum_dwell_steps": 5},
        )

        self.assertEqual(result["shielded_pid_corrections"]["gain"], 0.1)
        self.assertIn("dwell_limit", result["activated_kinds"])

    def test_missing_runtime_observation_blocks_only_future_live_application(self) -> None:
        result = evaluate_runtime_safety(
            None,
            config={"runtime_safety": {"enabled": True, "require_for_live_application": True}},
        )

        self.assertFalse(result["evaluated"])
        self.assertFalse(result["fallback_to_baseline_required"])
        self.assertFalse(result["live_application_allowed"])


if __name__ == "__main__":
    unittest.main()
