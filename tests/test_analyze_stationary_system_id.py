from __future__ import annotations

import unittest

from scripts.analyze_stationary_system_id import analyze_records


def record(stage: str, *, active: bool, delta: float) -> dict[str, object]:
    return {
        "phase": "APPROACH",
        "state": {"vertical_speed_mps": -4.2, "pitch_deg": 0.1, "q_deg_s": 0.02},
        "guidance": {
            "system_id_pitch_pulse_experiment_stage": stage,
            "system_id_pitch_pulse_base_demand_held": True,
            "system_id_pitch_pulse_base_command_deg": -0.7,
            "system_id_pitch_pulse_active": active,
            "system_id_pitch_pulse_delta_deg": delta,
            "system_id_pitch_pulse_reason": "active" if active else stage,
            "system_id_pitch_pulse_target_vs_error_mps": 0.05,
            "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
            "system_id_pitch_pulse_vertical_accel_mps2": 0.01,
            "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
            "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
        },
    }


class AnalyzeStationarySystemIdTests(unittest.TestCase):
    def test_eligible_trace_still_cannot_retune_pid(self) -> None:
        rows = [record("prehold", active=False, delta=0.0) for _ in range(5)]
        rows += [record("pulse", active=True, delta=0.3) for _ in range(5)]
        rows += [record("posthold", active=False, delta=0.0) for _ in range(5)]

        report = analyze_records(rows)

        self.assertTrue(report["stationary_reduced_order_trace_eligible"])
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_rejects_window_when_base_demand_is_not_held(self) -> None:
        rows = [record("prehold", active=False, delta=0.0) for _ in range(5)]
        rows += [record("pulse", active=True, delta=0.3) for _ in range(5)]
        rows += [record("posthold", active=False, delta=0.0) for _ in range(5)]
        rows[8]["guidance"]["system_id_pitch_pulse_base_demand_held"] = False

        report = analyze_records(rows)

        self.assertFalse(report["stationary_reduced_order_trace_eligible"])
        self.assertIn("base_demand_not_held_for_full_window", report["rejection_reasons"])

    def test_accepts_held_direct_yoke_baseline(self) -> None:
        rows = [record("prehold", active=False, delta=0.0) for _ in range(5)]
        rows += [record("pulse", active=True, delta=0.04) for _ in range(5)]
        rows += [record("posthold", active=False, delta=0.0) for _ in range(5)]
        for row in rows:
            guidance = row["guidance"]
            guidance["system_id_pitch_pulse_base_demand_held"] = False
            guidance["system_id_direct_yoke_pulse_window_requested"] = 1.0
            guidance["system_id_direct_yoke_base_held"] = 1.0
            guidance["system_id_direct_yoke_base_ratio"] = -0.01

        report = analyze_records(rows)

        self.assertTrue(report["stationary_reduced_order_trace_eligible"])
        self.assertEqual(report["base_input_kind"], "direct_yoke_ratio")
        self.assertAlmostEqual(report["base_yoke_ratio"], -0.01)
        self.assertIsNone(report["base_command_deg"])

    def test_accepts_explicitly_delivered_direct_yoke_zero_control(self) -> None:
        rows = [record("prehold", active=False, delta=0.0) for _ in range(5)]
        rows += [record("pulse", active=True, delta=0.0) for _ in range(5)]
        rows += [record("posthold", active=False, delta=0.0) for _ in range(5)]
        for row in rows:
            guidance = row["guidance"]
            guidance["system_id_pitch_pulse_base_demand_held"] = False
            guidance["system_id_direct_yoke_pulse_window_requested"] = 1.0
            guidance["system_id_direct_yoke_base_held"] = 1.0
            guidance["system_id_direct_yoke_base_ratio"] = -0.01
            guidance["system_id_direct_yoke_pulse_amplitude_ratio"] = 0.0
            guidance["system_id_direct_yoke_pulse_applied"] = 1.0

        report = analyze_records(rows)

        self.assertTrue(report["stationary_reduced_order_trace_eligible"])

    def test_rejects_trace_without_any_measurement_window(self) -> None:
        report = analyze_records([record("idle", active=False, delta=0.0)])

        self.assertFalse(report["stationary_reduced_order_trace_eligible"])
        self.assertIn("prehold_insufficient_samples", report["rejection_reasons"])
        self.assertIn("base_demand_not_held_for_full_window", report["rejection_reasons"])

    def test_rejects_prehold_when_configured_geometric_error_rate_is_exceeded(self) -> None:
        rows = [record("prehold", active=False, delta=0.0) for _ in range(5)]
        rows += [record("pulse", active=True, delta=0.3) for _ in range(5)]
        rows += [record("posthold", active=False, delta=0.0) for _ in range(5)]
        for row in rows:
            guidance = row["guidance"]
            guidance["system_id_pitch_pulse_max_abs_geometric_error_rate_mps"] = 0.2
            guidance["system_id_pitch_pulse_geometric_error_rate_mps"] = 0.05
        rows[2]["guidance"]["system_id_pitch_pulse_geometric_error_rate_mps"] = 0.3

        report = analyze_records(rows)

        self.assertFalse(report["stationary_reduced_order_trace_eligible"])
        self.assertIn("prehold_geometric_error_rate_failed", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
