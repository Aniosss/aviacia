from __future__ import annotations

import unittest

from scripts.analyze_lateral_arbitration import analyze


def record(seq: int, source: str, lateral: float, *, hold: bool = False, drift: bool = False) -> dict:
    return {
        "seq": seq,
        "phase": "APPROACH",
        "state": {"distance_to_threshold_m": 900.0 - seq * 100.0, "radio_altitude_m": 30.0, "lateral_deviation_m": lateral},
        "errors": {"heading_deg": 0.2},
        "guidance": {
            "lateral_guidance_source": source,
            "final_axis_hold_active": hold,
            "final_axis_hold_reason": "small_lateral_gate" if not hold else "active",
            "drift_compensation_active": drift,
            "drift_compensation_reason": "active" if drift else "off",
            "final_axis_hold_cross_track_convergence_active": hold,
        },
    }


def capture_record(
    seq: int,
    phase: str,
    lateral: float,
    heading: float,
    *,
    target_heading_error: float,
) -> dict:
    return {
        "packet_sequence": seq,
        "phase": phase,
        "state": {
            "distance_to_threshold_m": 12000.0 - seq * 100.0,
            "radio_altitude_m": 650.0,
            "lateral_deviation_m": lateral,
            "heading_error_deg": heading,
        },
        "guidance": {
            "lateral_target_heading_error_deg": target_heading_error,
            "lateral_roll_raw_cmd_deg": 1.5,
        },
    }


class LateralArbitrationTests(unittest.TestCase):
    def test_reports_axis_drift_conflict_from_repeated_handoffs(self) -> None:
        records = [
            record(1, "drift_compensation", 10.0, drift=True),
            record(2, "final_axis_hold", 9.0, hold=True),
            record(3, "drift_compensation", 8.0, drift=True),
            record(4, "final_axis_hold", 7.0, hold=True),
            record(5, "drift_compensation", 6.0, drift=True),
        ]
        report = analyze(records, label="conflict")
        self.assertEqual(report["diagnosis"], "axis_drift_conflict")
        self.assertEqual(report["source_switch_count"], 4)

    def test_recommends_antidrift_for_late_axis_underclosure(self) -> None:
        report = analyze([record(1, "final_axis_hold", -8.0, hold=True)])
        self.assertEqual(report["diagnosis"], "late_axis_underclosure")
        self.assertIn("near-centerline anti-drift", report["recommended_profile_family"])

    def test_detects_release_before_lateral_rate_is_resolved(self) -> None:
        report = analyze(
            [
                capture_record(1, "INTERCEPT", 42.0, -3.2, target_heading_error=2.8),
                capture_record(2, "APPROACH", 34.0, -3.1, target_heading_error=2.5),
                capture_record(3, "APPROACH", -1.0, -3.8, target_heading_error=3.0),
                capture_record(4, "APPROACH", -95.0, -1.1, target_heading_error=4.8),
            ]
        )
        capture = report["capture_transition"]
        self.assertEqual(capture["diagnosis"], "premature_capture_with_residual_lateral_rate")
        self.assertEqual(capture["axis_crossing"]["sequence"], 3.0)
        self.assertEqual(capture["max_abs_lateral_after_release"]["lateral_deviation_m"], -95.0)


if __name__ == "__main__":
    unittest.main()
