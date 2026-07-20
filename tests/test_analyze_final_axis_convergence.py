from __future__ import annotations

import unittest

from scripts.analyze_final_axis_convergence import analyze


def record(seq: int, distance_m: float, lateral_m: float, *, active: bool = True) -> dict:
    return {
        "seq": seq,
        "phase": "APPROACH",
        "state": {
            "distance_to_threshold_m": distance_m,
            "radio_altitude_m": 30.0 if distance_m == 100.0 else 150.0,
            "lateral_deviation_m": lateral_m,
            "roll_deg": 0.4,
        },
        "errors": {"heading_deg": 0.4},
        "guidance": {
            "final_axis_convergence_active": active,
            "final_axis_convergence_lateral_correction_deg": -0.5,
            "final_axis_convergence_intercept_angle_deg": -0.5,
            "final_axis_convergence_closure_boost_applied": False,
        },
        "command": {"roll_cmd_deg": -0.3},
    }


class FinalAxisAnalysisTests(unittest.TestCase):
    def test_reports_late_underclosure_when_axis_is_active_but_xte_stays_large(self) -> None:
        report = analyze(
            [
                record(1, 6200.0, -20.0),
                record(2, 2500.0, -13.0),
                record(3, 900.0, -11.0),
                record(4, 500.0, -10.8),
                record(5, 100.0, -10.7),
            ]
        )
        self.assertEqual(report["diagnosis"], "late_lateral_underclosure")
        self.assertFalse(report["gates"]["lateral_at_30m_abs_le_5m"])
        self.assertEqual(report["bands"]["near_final"]["records"], 3)

    def test_reports_acceptance_when_30m_gate_is_centered(self) -> None:
        report = analyze(
            [
                record(1, 900.0, -7.0),
                record(2, 500.0, -4.0),
                record(3, 100.0, -2.0),
            ]
        )
        self.assertEqual(report["diagnosis"], "lateral_acceptance_met")
        self.assertTrue(report["gates"]["lateral_at_30m_abs_le_5m"])

    def test_reports_owner_problem_when_axis_never_activates(self) -> None:
        report = analyze([record(1, 900.0, -10.0, active=False), record(2, 100.0, -9.0, active=False)])
        self.assertEqual(report["diagnosis"], "final_axis_not_owned")


if __name__ == "__main__":
    unittest.main()
