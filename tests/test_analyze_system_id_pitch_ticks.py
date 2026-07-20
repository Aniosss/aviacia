from __future__ import annotations

import unittest

from scripts.analyze_system_id_pitch_ticks import analyze_records


def record(
    time_s: float,
    *,
    active: bool = False,
    command: float = -1.0,
    vs: float = -3.0,
    quasi_stationary: bool = False,
) -> dict[str, object]:
    return {
        "sim_time_s": time_s,
        "state": {
            "yoke_pitch_ratio": command / 2.0,
            "pitch_deg": command,
            "q_deg_s": command / 4.0,
            "vertical_speed_mps": vs,
        },
        "command": {"elevator_cmd_g": command},
        "guidance": {
            "system_id_pitch_pulse_active": active,
            "system_id_pitch_pulse_delta_deg": 0.3 if active else 0.0,
            "system_id_pitch_pulse_require_quasi_stationary": quasi_stationary,
            "system_id_pitch_pulse_target_vs_error_mps": 0.1 if quasi_stationary else None,
            "system_id_pitch_pulse_vertical_accel_mps2": 0.05 if quasi_stationary else None,
            "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.2 if quasi_stationary else None,
            "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.1 if quasi_stationary else None,
            "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.2 if quasi_stationary else None,
            "system_id_pitch_pulse_stationary_use_measured_vs": quasi_stationary,
            "system_id_pitch_pulse_guidance_vs_error_mps": -0.4 if quasi_stationary else None,
        },
    }


class AnalyzeSystemIdPitchTicksTests(unittest.TestCase):
    def test_reports_exact_tick_response_but_blocks_pid_retune(self) -> None:
        rows = [
            record(0.0, command=-1.0, vs=-3.0),
            record(0.05, command=-1.0, vs=-3.0),
            record(0.10, active=True, command=-0.7, vs=-2.9),
            record(0.15, active=True, command=-0.7, vs=-2.8),
            record(0.20, command=-1.0, vs=-2.7),
            record(0.25, command=-1.0, vs=-2.6),
        ]

        report = analyze_records(rows, "synthetic")

        self.assertTrue(report["pulse_observed"])
        self.assertTrue(report["pulse_contiguous"])
        self.assertEqual(report["sample_rate_hz"], 20.0)
        self.assertEqual(report["pulse"]["sample_count"], 2)
        self.assertAlmostEqual(report["measured_delta"]["vertical_speed_mps"], 0.35)
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_reports_quasi_stationary_admission_without_authorizing_retune(self) -> None:
        rows = [
            record(0.0),
            record(0.05, active=True, command=-0.7, vs=-2.9, quasi_stationary=True),
            record(0.10, active=True, command=-0.7, vs=-2.9, quasi_stationary=True),
            record(0.15),
        ]

        report = analyze_records(rows, "quasi-stationary-synthetic")

        admission = report["quasi_stationary_admission"]
        self.assertTrue(admission["enabled"])
        self.assertTrue(admission["recorded"])
        self.assertTrue(admission["within_limits_at_first_active_tick"])
        self.assertTrue(admission["context"]["stationary_use_measured_vs"])
        self.assertAlmostEqual(admission["context"]["guidance_vs_error_mps"], -0.4)
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_refuses_to_merge_interrupted_active_segments(self) -> None:
        rows = [
            record(0.0, command=-1.0),
            record(0.05, active=True, command=-0.7),
            record(0.10, command=-1.0),
            record(1.00, active=True, command=-0.7),
            record(1.05, active=True, command=-0.7),
        ]

        report = analyze_records(rows, "synthetic-interrupted")

        self.assertTrue(report["pulse_observed"])
        self.assertFalse(report["pulse_contiguous"])
        self.assertEqual(report["pulse_segment_count"], 2)
        self.assertEqual(report["reason"], "noncontiguous_active_records")
        self.assertNotIn("pulse", report)


if __name__ == "__main__":
    unittest.main()
