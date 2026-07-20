from __future__ import annotations

import unittest
from pathlib import Path

from scripts.analyze_stationary_vs_observability import analyze_traces


def record(stage: str, *, vs: float, q: float = 0.0, pulse: float = 0.0) -> dict:
    return {
        "phase": "APPROACH",
        "state": {"vertical_speed_mps": vs, "q_deg_s": q},
        "guidance": {
            "system_id_pitch_pulse_experiment_stage": stage,
            "system_id_pitch_pulse_base_demand_held": True,
            "system_id_pitch_pulse_base_command_deg": -0.7,
            "system_id_pitch_pulse_active": stage == "pulse",
            "system_id_pitch_pulse_delta_deg": pulse,
            "system_id_pitch_pulse_reason": "active" if stage == "pulse" else stage,
            "system_id_pitch_pulse_target_vs_error_mps": 0.05,
            "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
            "system_id_pitch_pulse_vertical_accel_mps2": 0.01,
            "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
            "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
        },
    }


def trace(*, pulse_vs: float, posthold_vs: float = -4.01) -> list[dict]:
    rows = [
        record("prehold", vs=-4.00),
        record("prehold", vs=-4.01),
        record("prehold", vs=-3.99),
        record("prehold", vs=-4.00),
        record("prehold", vs=-4.01),
    ]
    rows += [record("pulse", vs=pulse_vs, q=-0.05, pulse=-0.3) for _ in range(5)]
    rows += [
        record("posthold", vs=posthold_vs - 0.01),
        record("posthold", vs=posthold_vs),
        record("posthold", vs=posthold_vs + 0.01),
        record("posthold", vs=posthold_vs),
        record("posthold", vs=posthold_vs - 0.01),
    ]
    return rows


class StationaryVsObservabilityTests(unittest.TestCase):
    def test_accepts_clear_vs_excitation_for_later_model_review_only(self) -> None:
        report = analyze_traces([(Path("one.jsonl"), trace(pulse_vs=-4.10))], min_replicas=1)

        self.assertTrue(report["vertical_speed_observable_for_model_review"])
        self.assertTrue(report["replicas"][0]["expected_sink_direction"])
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_accepts_delayed_response_in_predeclared_posthold_window(self) -> None:
        report = analyze_traces(
            [(Path("delayed.jsonl"), trace(pulse_vs=-4.005, posthold_vs=-4.12))], min_replicas=1
        )

        replica = report["replicas"][0]
        self.assertTrue(report["vertical_speed_observable_for_model_review"])
        self.assertEqual(replica["vertical_speed_response_stage"], "posthold")
        self.assertLess(replica["vertical_speed_response_minus_prehold_mps"], 0.0)

    def test_rejects_vs_excitation_below_prehold_variation(self) -> None:
        report = analyze_traces([(Path("one.jsonl"), trace(pulse_vs=-4.005))], min_replicas=1)

        self.assertFalse(report["vertical_speed_observable_for_model_review"])
        self.assertIn(
            "vertical_speed_pulse_not_separated_from_prehold_variation",
            report["replicas"][0]["rejection_reasons"],
        )


if __name__ == "__main__":
    unittest.main()
