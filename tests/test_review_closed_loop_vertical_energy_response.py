from __future__ import annotations

import unittest

from scripts.review_closed_loop_vertical_energy_response import review_closed_loop_vertical_energy_response


def _run(input_delta: float, *, ias: float = 0.01) -> dict:
    return {
        "input_delta": input_delta,
        "pulse_completed": True,
        "response": {
            "indicated_airspeed_delta_post_mps": ias,
            "true_airspeed_delta_post_mps": ias,
            "throttle_delta_post_norm": 0.0,
            "engine_thrust_delta_post_norm": 0.0,
            "airbrake_position_delta_post_pct": 0.0,
        },
    }


class ClosedLoopVerticalEnergyReviewTests(unittest.TestCase):
    def test_records_energy_but_remains_fail_closed_without_separation(self) -> None:
        summary = {"runs": [_run(value) for value in (-0.04, -0.04, 0.0, 0.0, 0.04, 0.04)]}
        static = {
            "offline_static_response_review_passed": True,
            "local_signed_gain": {"vertical_speed_mps_per_yoke_ratio": 1.0},
        }
        dynamic = {"dynamic_model_design_ready": True}
        heldout = {"observer_seed_validation_passed": True}
        vertical_status = {"ready_for_adaptive_vertical_gain": False}

        report = review_closed_loop_vertical_energy_response(summary, static, dynamic, heldout, vertical_status)

        self.assertTrue(report["closed_loop_response_measurement_ready"])
        self.assertFalse(report["adaptive_vertical_gain_model_approved"])
        self.assertFalse(report["pid_retune_allowed"])
        self.assertIn("throttle_or_energy_path_exogenously_separated", report["rejection_reasons"])
        self.assertIn("vertical_oscillation_resolved", report["rejection_reasons"])

    def test_rejects_incomplete_energy_channels(self) -> None:
        incomplete = _run(-0.04)
        del incomplete["response"]["throttle_delta_post_norm"]
        summary = {"runs": [incomplete, _run(-0.04), _run(0.0), _run(0.0), _run(0.04), _run(0.04)]}
        report = review_closed_loop_vertical_energy_response(
            summary,
            {"offline_static_response_review_passed": True, "local_signed_gain": {"vertical_speed_mps_per_yoke_ratio": 1.0}},
            {"dynamic_model_design_ready": True},
            {"observer_seed_validation_passed": True},
            {},
        )

        self.assertFalse(report["closed_loop_response_measurement_ready"])
        self.assertIn("energy_channels_recorded_for_each_arm", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
