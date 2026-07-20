from __future__ import annotations

import unittest
from pathlib import Path

from scripts.fit_stationary_reduced_order_model import review_traces


def tick(stage: str, time_s: float, q_deg_s: float, delta_deg: float) -> dict[str, object]:
    return {
        "sim_time_s": time_s,
        "phase": "APPROACH",
        "state": {"vertical_speed_mps": -4.2, "pitch_deg": 0.1, "q_deg_s": q_deg_s},
        "guidance": {
            "system_id_pitch_pulse_experiment_stage": stage,
            "system_id_pitch_pulse_base_demand_held": True,
            "system_id_pitch_pulse_base_command_deg": -0.7,
            "system_id_pitch_pulse_active": stage == "pulse",
            "system_id_pitch_pulse_delta_deg": delta_deg,
            "system_id_pitch_pulse_reason": "active" if stage == "pulse" else stage,
            "system_id_pitch_pulse_target_vs_error_mps": 0.05,
            "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
            "system_id_pitch_pulse_vertical_accel_mps2": 0.01,
            "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
            "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
        },
    }


def trace() -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    q = 0.0
    for index, stage in enumerate(["prehold"] * 5 + ["pulse"] * 6 + ["posthold"] * 5):
        delta = 0.3 if stage == "pulse" else 0.0
        rows.append(tick(stage, index * 0.05, q, delta))
        q = 0.8 * q + 0.2 * delta
    return rows


def direct_yoke_trace() -> list[dict[str, object]]:
    rows = trace()
    for row in rows:
        guidance = row["guidance"]
        assert isinstance(guidance, dict)
        guidance["system_id_direct_yoke_pulse_window_requested"] = 1.0
        guidance["system_id_direct_yoke_base_held"] = 1.0
        guidance["system_id_direct_yoke_base_ratio"] = -0.01
        guidance["system_id_direct_yoke_pulse_delta_ratio"] = guidance["system_id_pitch_pulse_delta_deg"]
        if guidance["system_id_pitch_pulse_experiment_stage"] == "pulse":
            guidance["system_id_direct_yoke_pulse_applied"] = 1.0
            guidance["system_id_direct_yoke_pulse_amplitude_ratio"] = guidance["system_id_pitch_pulse_delta_deg"]
    return rows


class FitStationaryReducedOrderModelTests(unittest.TestCase):
    def test_three_eligible_traces_produce_review_without_control_authority(self) -> None:
        result = review_traces([(Path("a.jsonl"), trace()), (Path("b.jsonl"), trace()), (Path("c.jsonl"), trace())])

        self.assertTrue(result["offline_model_fit_review_passed"])
        self.assertFalse(result["causal_fit_allowed"])
        self.assertFalse(result["pid_retune_allowed"])
        self.assertFalse(result["k_label_allowed"])
        self.assertGreater(result["aggregate_model"]["pulse_delta_coefficient_deg_s_per_deg"], 0.0)

    def test_missing_replica_fails_closed(self) -> None:
        result = review_traces([(Path("a.jsonl"), trace()), (Path("b.jsonl"), trace())])

        self.assertFalse(result["offline_model_fit_review_passed"])
        self.assertIn("insufficient_replicas", result["rejection_reasons"])

    def test_direct_yoke_fit_keeps_sidestick_units(self) -> None:
        result = review_traces(
            [(Path("a.jsonl"), direct_yoke_trace()), (Path("b.jsonl"), direct_yoke_trace()), (Path("c.jsonl"), direct_yoke_trace())]
        )

        self.assertTrue(result["offline_model_fit_review_passed"])
        self.assertEqual(result["input_unit"], "sidestick_ratio")
        self.assertIn("pulse_delta_coefficient_deg_s_per_sidestick_ratio", result["aggregate_model"])
        self.assertNotIn("pulse_delta_coefficient_deg_s_per_deg", result["aggregate_model"])

    def test_rejects_mixed_pitch_command_and_direct_yoke_units(self) -> None:
        result = review_traces(
            [(Path("a.jsonl"), trace()), (Path("b.jsonl"), direct_yoke_trace()), (Path("c.jsonl"), direct_yoke_trace())]
        )

        self.assertFalse(result["offline_model_fit_review_passed"])
        self.assertIn("mixed_input_units", result["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
