from __future__ import annotations

import unittest

from scripts.analyze_vertical_control_comparison import compare_records


def _record(distance_m: float, *, vs: float, pitch: float, command: float, gain: float) -> dict[str, object]:
    return {
        "phase": "APPROACH",
        "state": {
            "distance_to_threshold_m": distance_m,
            "vertical_speed_mps": vs,
            "pitch_deg": pitch,
            "glideslope_deviation_dots": 0.1,
            "indicated_airspeed_mps": 70.0,
        },
        "guidance": {
            "pitch_raw_cmd_deg": command,
            "geometric_altitude_error_m": -10.0,
            "glideslope_target_vs_mps": -3.6,
            "glideslope_vs_gain_effective": gain,
        },
    }


class VerticalControlComparisonTests(unittest.TestCase):
    def test_summarizes_nested_controller_ticks_by_distance_band(self) -> None:
        baseline = [_record(9500.0, vs=-5.0, pitch=-1.0, command=-2.0, gain=1.15), _record(9200.0, vs=-2.0, pitch=1.0, command=1.0, gain=1.15)]
        comparison = [_record(9500.0, vs=-4.0, pitch=-0.5, command=-1.0, gain=0.8), _record(9200.0, vs=-3.0, pitch=0.5, command=0.0, gain=0.8)]
        report = compare_records(baseline, comparison, near_distance_m=9000.0, far_distance_m=10000.0)

        metric = report["distance_bands_m"][0]["metrics"]["vertical_speed_mps"]
        self.assertEqual(metric["baseline"]["sample_count"], 2)
        self.assertAlmostEqual(metric["baseline"]["peak_to_peak"], 3.0)
        self.assertAlmostEqual(metric["comparison"]["peak_to_peak"], 1.0)
        self.assertAlmostEqual(metric["span_delta_comparison_minus_baseline"], -2.0)
        self.assertFalse(report["causal_fit_allowed"])
        self.assertFalse(report["pid_retune_allowed"])

    def test_ignores_non_approach_and_out_of_band_records(self) -> None:
        baseline = [_record(9500.0, vs=-3.0, pitch=0.0, command=0.0, gain=1.0)]
        ignored = _record(8500.0, vs=-9.0, pitch=9.0, command=9.0, gain=9.0)
        ignored["phase"] = "INTERCEPT"
        report = compare_records(baseline + [ignored], baseline, near_distance_m=9000.0, far_distance_m=10000.0)
        metric = report["distance_bands_m"][0]["metrics"]["vertical_speed_mps"]
        self.assertEqual(metric["baseline"]["sample_count"], 1)
        self.assertAlmostEqual(metric["baseline"]["mean"], -3.0)


if __name__ == "__main__":
    unittest.main()
