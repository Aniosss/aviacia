from __future__ import annotations

import unittest

from scripts.screen_pitch_pulse_admission import screen_records


CONFIG = {
    "system_id_pitch_pulse_allow_approach": True,
    "system_id_pitch_pulse_required_stable_s": 0.1,
    "system_id_pitch_pulse_max_abs_vs_mps": 5.0,
    "system_id_pitch_pulse_min_ias_mps": 60.0,
    "system_id_pitch_pulse_max_ias_mps": 90.0,
    "system_id_pitch_pulse_min_distance_m": 7000.0,
    "system_id_pitch_pulse_max_distance_m": 9000.0,
    "system_id_pitch_pulse_max_abs_geometric_error_m": 20.0,
    "system_id_pitch_pulse_max_abs_geometric_error_rate_mps": 0.2,
    "system_id_pitch_pulse_max_abs_base_command_tracking_error_deg": 0.1,
    "system_id_pitch_pulse_require_quasi_stationary": True,
    "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
    "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
    "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
}


def record(
    time_s: float,
    *,
    vs: float = -4.0,
    q: float = 0.05,
    geometric_error: float = 1.0,
    distance_m: float = 8000.0,
) -> dict[str, object]:
    return {
        "sim_time_s": time_s,
        "phase": "APPROACH",
        "state": {
            "weight_on_wheels": 0,
            "vertical_speed_mps": vs,
            "indicated_airspeed_mps": 75.0,
            "distance_to_threshold_m": distance_m,
            "q_deg_s": q,
        },
        "command": {"elevator_cmd_g": -0.7},
        "guidance": {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "glideslope_target_vs_mps": -4.0,
            "geometric_altitude_error_m": geometric_error,
            "pitch_pre_system_id_cmd_deg": -0.7,
        },
    }


class ScreenPitchPulseAdmissionTests(unittest.TestCase):
    def test_reports_continuous_window_without_authorizing_live_pulse(self) -> None:
        report = screen_records([record(0.0), record(0.05), record(0.10), record(0.15)], CONFIG)

        self.assertTrue(report["would_satisfy_dwell"])
        self.assertEqual(report["longest_stable_window"]["sample_count"], 3)
        self.assertFalse(report["live_pulse_authorized"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_reports_vertical_accel_as_the_blocker(self) -> None:
        report = screen_records([record(0.0), record(0.05, vs=-4.5), record(0.10, vs=-4.0)], CONFIG)

        self.assertFalse(report["would_satisfy_dwell"])
        self.assertGreater(report["blocking_reason_counts"]["vertical_accel"], 0)

    def test_allows_prearm_dwell_only_when_the_wider_window_is_explicit(self) -> None:
        config = {
            **CONFIG,
            "system_id_pitch_pulse_required_stable_s": 0.1,
            "system_id_pitch_pulse_min_distance_m": 8000.0,
            "system_id_pitch_pulse_max_distance_m": 8250.0,
            "system_id_pitch_pulse_stability_window_enabled": True,
            "system_id_pitch_pulse_stability_min_distance_m": 7500.0,
            "system_id_pitch_pulse_stability_max_distance_m": 9000.0,
        }
        records = [
            record(0.0, distance_m=8600.0),
            record(0.05, distance_m=8400.0),
            record(0.10, distance_m=8200.0),
            record(0.15, distance_m=8150.0),
        ]

        report = screen_records(records, config)

        self.assertTrue(report["would_satisfy_dwell"])
        self.assertTrue(report["would_arm_at_operating_point"])
        self.assertEqual(report["first_arm_snapshot"]["distance_to_threshold_m"], 8150.0)


if __name__ == "__main__":
    unittest.main()
