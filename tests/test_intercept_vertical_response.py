from __future__ import annotations

import unittest

from scripts.analyze_intercept_vertical_response import analyze_records, replay_command_surface


def record(*, vs: float, target: float, q: float | None = 0.0, accel: float | None = 1.0) -> dict:
    return {
        "phase": "INTERCEPT",
        "guidance": {
            "vertical_mode": "intercept_capture_profile",
            "intercept_capture_error_m": -12.0,
            "intercept_capture_target_vs_mps": target,
            "intercept_vertical_damping_deg": -0.3,
        },
        "errors": {"geometric_error_m": -12.0},
        "state": {
            "vertical_speed_mps": vs,
            "pitch_deg": 2.0,
            "q_deg_s": q,
            "normal_accel_g": accel,
        },
        "command": {"pitch_cmd_deg": 0.4},
    }


class InterceptVerticalResponseTests(unittest.TestCase):
    def test_flags_oversink_and_oscillation(self) -> None:
        report = analyze_records(
            [
                record(vs=-8.0, target=-4.0),
                record(vs=1.2, target=-4.0),
                record(vs=-8.3, target=-4.0),
            ]
        )

        self.assertEqual(report["capture_samples"], 3)
        self.assertIn("capture_oversink", report["flags"])
        self.assertIn("capture_uncommanded_climb", report["flags"])
        self.assertIn("capture_vertical_oscillation", report["flags"])

    def test_replay_marks_missing_pitch_rate_for_damped_profile(self) -> None:
        result = replay_command_surface(
            [record(vs=-5.0, target=-4.0, q=None)],
            {
                "altitude_hold_kp": 0.015,
                "altitude_hold_vs_gain": 0.35,
                "pitch_attitude_damping_gain": 0.16,
                "pitch_rate_damping_gain": 0.24,
                "intercept_vertical_damping_enabled": True,
                "max_pitch_command_deg": 11.0,
            },
        )

        self.assertEqual(result["replayed_samples"], 1)
        self.assertEqual(result["missing_q_samples"], 1)
        self.assertIn("rate_damping_unobservable_in_source_run", result["risk_flags"])

    def test_replay_reports_difference_from_recorded_command(self) -> None:
        result = replay_command_surface(
            [record(vs=-5.0, target=-4.0)],
            {
                "altitude_hold_kp": 0.015,
                "altitude_hold_vs_gain": 0.35,
                "max_pitch_command_deg": 11.0,
            },
        )

        comparison = result["recorded_command_comparison"]
        self.assertEqual(comparison["paired_samples"], 1)
        self.assertIsNotNone(comparison["capture_surface_minus_recorded_rms_deg"])

    def test_current_tick_schema_is_replayable(self) -> None:
        current_tick = {
            "phase": "INTERCEPT",
            "guidance": {
                "vertical_guidance_mode": "intercept_geometric_glideslope",
                "geometric_altitude_error_m": -12.0,
                "geometric_target_vs_mps": -4.0,
                "pitch_raw_cmd_deg": 0.4,
            },
            "state": {
                "vertical_speed_mps": -5.0,
                "pitch_deg": 2.0,
                "q_deg_s": 0.0,
                "normal_accel_g": 1.0,
            },
        }

        report = analyze_records([current_tick])
        replay = replay_command_surface(
            [current_tick],
            {"altitude_hold_kp": 0.015, "altitude_hold_vs_gain": 0.12},
        )

        self.assertEqual(report["capture_samples"], 1)
        self.assertEqual(replay["replayed_samples"], 1)
        self.assertEqual(replay["recorded_command_comparison"]["paired_samples"], 1)


if __name__ == "__main__":
    unittest.main()
