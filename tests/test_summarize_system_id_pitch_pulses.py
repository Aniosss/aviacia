from __future__ import annotations

import unittest

from scripts.summarize_system_id_pitch_pulses import summarize_records


def record(
    *,
    active: bool = False,
    completed: bool = False,
    vs: float = -3.0,
    pitch: float = 0.0,
    pitch_cmd: float = 0.0,
    delta: float = 0.0,
    dwell: float = 0.0,
    elapsed: float = 0.0,
) -> dict[str, object]:
    return {
        "guidance": {
            "system_id_pitch_pulse_active": active,
            "system_id_pitch_pulse_completed": completed,
            "system_id_pitch_pulse_delta_deg": delta,
            "system_id_pitch_pulse_stable_elapsed_s": dwell,
            "system_id_pitch_pulse_elapsed_s": elapsed,
        },
        "state": {
            "vertical_speed_mps": vs,
            "pitch_deg": pitch,
            "indicated_airspeed_mps": 70.0,
            "true_airspeed_mps": 72.0,
            "engine_left_thrust_norm": 0.4,
            "engine_right_thrust_norm": 0.6,
            "airbrake_position_pct": 0.0,
        },
        "command": {"pitch_cmd_deg": pitch_cmd, "throttle_left_norm": 0.4, "throttle_right_norm": 0.6},
    }


class SummarizeSystemIdPitchPulsesTests(unittest.TestCase):
    def test_summarizes_one_completed_pulse_without_claiming_a_plant_model(self) -> None:
        result = summarize_records(
            [
                record(vs=-3.0, pitch=0.0, pitch_cmd=-0.2),
                record(active=True, vs=-3.1, pitch=0.1, pitch_cmd=0.1, delta=0.3, dwell=1.1, elapsed=0.2),
                record(active=True, vs=-3.2, pitch=0.2, pitch_cmd=0.1, delta=0.3, dwell=1.6, elapsed=0.8),
                record(completed=True, vs=-3.3, pitch=0.3, pitch_cmd=-0.1, elapsed=1.0),
                record(completed=True, vs=-3.4, pitch=0.4, pitch_cmd=-0.2, elapsed=1.0),
            ],
            "synthetic",
        )

        self.assertTrue(result["pulse_observed"])
        self.assertTrue(result["pulse_completed"])
        self.assertEqual(result["active_sample_count"], 2)
        self.assertAlmostEqual(result["pulse_delta_deg"], 0.3)
        self.assertAlmostEqual(result["response"]["vertical_speed_delta_post_mps"], -0.4)
        self.assertAlmostEqual(result["pre"]["throttle_norm"], 0.5)
        self.assertAlmostEqual(result["response"]["indicated_airspeed_delta_post_mps"], 0.0)
        self.assertIn("not sufficient", result["analysis_limit"])
        self.assertIn("tick-rate", result["analysis_limit"])

    def test_distinguishes_direct_yoke_ratio_from_pitch_degrees(self) -> None:
        records = [
            {
                "guidance": {
                    "system_id_pitch_pulse_active": False,
                    "system_id_direct_yoke_pulse_enabled": True,
                },
                "state": {"vertical_speed_mps": -3.0, "pitch_deg": 0.0, "yoke_pitch_ratio": 0.01, "elevator_trim_ratio": 0.02},
                "command": {"control_mode": 1, "elevator_cmd_g": -0.3},
            },
            {
                "guidance": {
                    "system_id_pitch_pulse_active": True,
                    "system_id_pitch_pulse_completed": False,
                    "system_id_direct_yoke_pulse_enabled": True,
                    "system_id_direct_yoke_pulse_delta_ratio": -0.02,
                    "system_id_direct_yoke_pulse_applied": True,
                },
                "state": {"vertical_speed_mps": -3.1, "pitch_deg": -0.1, "yoke_pitch_ratio": -0.01, "elevator_trim_ratio": 0.0},
                "command": {"control_mode": 5, "elevator_cmd_g": -0.01},
            },
            {
                "guidance": {
                    "system_id_pitch_pulse_active": True,
                    "system_id_pitch_pulse_completed": True,
                    "system_id_direct_yoke_pulse_enabled": True,
                    "system_id_direct_yoke_pulse_delta_ratio": -0.02,
                    "system_id_direct_yoke_pulse_applied": True,
                },
                "state": {"vertical_speed_mps": -3.2, "pitch_deg": -0.2, "yoke_pitch_ratio": -0.01, "elevator_trim_ratio": 0.0},
                "command": {"control_mode": 5, "elevator_cmd_g": -0.01},
            },
        ]

        result = summarize_records(records, "direct")

        self.assertEqual(result["input_unit"], "sidestick_ratio")
        self.assertAlmostEqual(result["input_delta"], -0.02)
        self.assertNotIn("pulse_delta_deg", result)
        self.assertEqual(result["direct_yoke_delivery"]["mode5_sample_count"], 2)
        self.assertEqual(result["direct_yoke_delivery"]["applied_sample_count"], 2)
        self.assertEqual(result["direct_yoke_delivery"]["max_abs_trim_ratio"], 0.0)

    def test_uses_two_second_post_window_when_tick_times_are_available(self) -> None:
        records = [
            {**record(vs=-3.0), "sim_time_s": 0.0},
            {**record(active=True, vs=-3.1, delta=0.2), "sim_time_s": 1.0},
            {**record(active=True, vs=-3.2, delta=0.2), "sim_time_s": 2.0},
            {**record(completed=True, vs=-3.3), "sim_time_s": 3.0},
            {**record(completed=True, vs=-3.4), "sim_time_s": 3.5},
            {**record(completed=True, vs=-3.5), "sim_time_s": 4.0},
        ]

        result = summarize_records(records, "timed")

        self.assertAlmostEqual(result["post_response_delay_s"], 2.0)
        self.assertAlmostEqual(result["post"]["vertical_speed_mps"], -3.5)

    def test_reports_missing_pulse_explicitly(self) -> None:
        result = summarize_records([record()], "synthetic")

        self.assertFalse(result["pulse_observed"])
        self.assertEqual(result["reason"], "no_active_pulse_record")


if __name__ == "__main__":
    unittest.main()
