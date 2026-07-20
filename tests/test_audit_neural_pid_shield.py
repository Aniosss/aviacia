from __future__ import annotations

import unittest

from scripts.audit_neural_pid_shield import audit_shield


class AuditNeuralPidShieldTest(unittest.TestCase):
    def test_audit_passes_when_every_target_has_a_guardrail(self) -> None:
        target = {"target_keys": ["gain"]}
        shield = {
            "hard_bounds": {"gain": {"min": -1.0, "max": 1.0}},
            "rate_limits": {"gain": 0.1},
            "minimum_dwell_steps": 2,
            "ood": {"enabled": True, "max_normalized_l2": 0.5},
            "absolute_sign_consistency": {
                "gain": {"frozen_baseline": 0.2, "required_sign": "non_negative"}
            },
            "runtime_safety": {
                "enabled": True,
                "require_for_live_application": True,
                "min_observer_confidence": 0.6,
                "max_abs_tracking_error_m": 25.0,
                "max_abs_vs_tracking_error_mps": 2.0,
                "max_command_age_ms": 250.0,
            },
        }

        result = audit_shield(target, shield)

        self.assertTrue(result["passed"])
        self.assertFalse(result["live_control_authorized"])
        self.assertTrue(result["checks"]["dwell_blocks_early_change"])

    def test_audit_fails_for_missing_rate_limit(self) -> None:
        result = audit_shield(
            {"target_keys": ["gain"]},
            {
                "hard_bounds": {"gain": {"min": -1.0, "max": 1.0}},
                "rate_limits": {},
                "absolute_sign_consistency": {},
            },
        )

        self.assertFalse(result["passed"])
        self.assertEqual(result["missing_rate_limits"], ["gain"])
        self.assertEqual(result["missing_sign_policies"], ["gain"])


if __name__ == "__main__":
    unittest.main()
