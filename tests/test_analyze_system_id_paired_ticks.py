from __future__ import annotations

import unittest

from scripts.analyze_system_id_paired_ticks import analyze_pairs


def tick(*, active: bool, amplitude: float, elevator: float, pitch: float, q: float, vs: float) -> dict[str, object]:
    return {
        "sim_time_s": 100.0,
        "phase": "APPROACH",
        "state": {
            "distance_to_threshold_m": 20_000.0,
            "vertical_speed_mps": vs,
            "pitch_deg": pitch,
            "q_deg_s": q,
            "yoke_pitch_ratio": 0.0,
        },
        "guidance": {
            "system_id_pitch_pulse_active": active,
            "system_id_pitch_pulse_delta_deg": amplitude if active else 0.0,
            "system_id_pitch_pulse_require_quasi_stationary": True,
            "system_id_pitch_pulse_target_vs_error_mps": 0.1,
            "system_id_pitch_pulse_vertical_accel_mps2": 0.01,
            "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
            "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
            "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
            "geometric_altitude_error_m": 0.1,
        },
        "command": {"elevator_cmd_g": elevator},
    }


def trace(amplitude: float) -> list[dict[str, object]]:
    sign = 1.0 if amplitude > 0.0 else -1.0
    rows = [tick(active=False, amplitude=0.0, elevator=-0.4, pitch=0.0, q=0.0, vs=-4.2) for _ in range(12)]
    rows.extend(tick(active=True, amplitude=amplitude, elevator=-0.4 + amplitude, pitch=0.01 * sign, q=0.01 * sign, vs=-4.2) for _ in range(20))
    rows.extend(tick(active=False, amplitude=0.0, elevator=-0.4, pitch=0.04 * sign, q=0.03 * sign, vs=-4.2) for _ in range(12))
    for index, row in enumerate(rows):
        row["sim_time_s"] = 100.0 + index * 0.05
    return rows


class PairedSystemIdTicksTests(unittest.TestCase):
    def test_accepts_matched_symmetric_attitude_response_without_allowing_retune(self) -> None:
        report = analyze_pairs([trace(0.3)], [trace(-0.3)])
        self.assertTrue(report["paired_incremental_contrast_valid"])
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])
        self.assertGreater(report["pairs"][0]["response_contrast"]["q_deg_s"], 0.01)

    def test_rejects_mismatched_operating_point(self) -> None:
        negative = trace(-0.3)
        for row in negative:
            row["state"]["distance_to_threshold_m"] = 19_000.0
        report = analyze_pairs([trace(0.3)], [negative])
        self.assertFalse(report["paired_incremental_contrast_valid"])
        self.assertIn("operating_point_mismatch", report["pairs"][0]["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
