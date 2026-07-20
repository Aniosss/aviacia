from __future__ import annotations

import unittest

from scripts.analyze_system_id_admission import analyze_records


def record(reason: str, *, active: bool = False, distance: float = 10000.0, vs: float = -4.0, geometric_error: float = 2.0) -> dict[str, object]:
    return {
        "sim_time_s": 12.5,
        "phase": "APPROACH",
        "state": {
            "distance_to_threshold_m": distance,
            "vertical_speed_mps": vs,
            "q_deg_s": 0.02,
        },
        "guidance": {
            "system_id_pitch_pulse_enabled": True,
            "system_id_pitch_pulse_active": active,
            "system_id_pitch_pulse_reason": reason,
            "geometric_altitude_error_m": geometric_error,
        },
    }


class AnalyzeSystemIdAdmissionTests(unittest.TestCase):
    def test_reports_blockers_without_authorizing_a_retune(self) -> None:
        report = analyze_records(
            [
                record("distance_low", distance=8100.0),
                record("distance_low", distance=8300.0),
                record("vertical_speed", vs=-4.2),
                record("geometric_error", geometric_error=7.0),
            ]
        )

        self.assertEqual(report["diagnosis"], "pulse_not_admitted")
        self.assertEqual(report["blocking_reason_counts"], {"distance_low": 2, "geometric_error": 1, "vertical_speed": 1})
        self.assertEqual(report["closest_blocking_examples"]["distance_low"]["distance_to_threshold_m"], 8300.0)
        self.assertFalse(report["pid_retune_allowed"])

    def test_reports_active_pulse(self) -> None:
        report = analyze_records([record("active", active=True)])

        self.assertEqual(report["diagnosis"], "pulse_observed")
        self.assertEqual(report["pulse_active_record_count"], 1)


if __name__ == "__main__":
    unittest.main()
