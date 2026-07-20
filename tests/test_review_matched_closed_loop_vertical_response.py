from __future__ import annotations

import unittest

from scripts.review_matched_closed_loop_vertical_response import review_matched_closed_loop_vertical_response


def _pulse() -> dict:
    return {"quasi_stationary_admission": {"within_limits_at_first_active_tick": True}}


def _pair() -> dict:
    return {
        "positive": _pulse(),
        "negative": _pulse(),
        "context_match": True,
        "attitude_response_expected_direction": True,
        "response_contrast": {"pitch_deg": 0.08, "q_deg_s": 0.07, "vertical_speed_mps": 0.002},
    }


def _zero() -> dict:
    return {
        "pulse_observed": True,
        "pulse_contiguous": True,
        "pulse_delta_requested_deg": 0.0,
        "quasi_stationary_admission": {"within_limits_at_first_active_tick": True},
    }


class MatchedClosedLoopResponseReviewTests(unittest.TestCase):
    def test_approves_only_narrow_shared_screen_after_all_evidence_passes(self) -> None:
        report = review_matched_closed_loop_vertical_response(
            {"paired_incremental_contrast_valid": True, "pairs": [_pair(), _pair(), _pair()]},
            {"ok": True, "sweep_returncode": 0, "runtime_profile_restored": True, "reload_after_restore_returncode": 0},
            {"vertical_oscillation_resolved": True},
            {"replicated_stationary_model_fit_approved": True},
            [_zero(), _zero(), _zero()],
        )
        self.assertTrue(report["adaptive_vertical_gain_model_approved"])
        self.assertFalse(report["pid_retune_allowed"])
        self.assertFalse(report["k_label_allowed"])
        self.assertFalse(report["neural_control_allowed"])

    def test_rejects_missing_runtime_restore(self) -> None:
        report = review_matched_closed_loop_vertical_response(
            {"paired_incremental_contrast_valid": True, "pairs": [_pair(), _pair(), _pair()]},
            {"ok": True, "sweep_returncode": 0, "runtime_profile_restored": False, "reload_after_restore_returncode": 0},
            {"vertical_oscillation_resolved": True},
            {"replicated_stationary_model_fit_approved": True},
            [_zero(), _zero(), _zero()],
        )
        self.assertFalse(report["adaptive_vertical_gain_model_approved"])
        self.assertIn("runtime_restored", report["rejection_reasons"])

    def test_rejects_missing_zero_input_controls(self) -> None:
        report = review_matched_closed_loop_vertical_response(
            {"paired_incremental_contrast_valid": True, "pairs": [_pair(), _pair(), _pair()]},
            {"ok": True, "sweep_returncode": 0, "runtime_profile_restored": True, "reload_after_restore_returncode": 0},
            {"vertical_oscillation_resolved": True},
            {"replicated_stationary_model_fit_approved": True},
        )

        self.assertFalse(report["adaptive_vertical_gain_model_approved"])
        self.assertIn("three_matched_zero_input_controls", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
