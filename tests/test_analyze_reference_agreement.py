from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_reference_agreement import analyze_reference_agreement


def record(*, ra_m: float, distance_m: float, raw_ils_dot: float, gerr_m: float = -10.0) -> dict[str, object]:
    return {
        "state": {
            "weight_on_wheels": False,
            "radio_altitude_m": ra_m,
            "distance_to_threshold_m": distance_m,
            "baro_altitude_m": 186.0 + ra_m,
            "vertical_speed_mps": -3.8,
            "lateral_deviation_m": 1.0,
        },
        "errors": {
            "glideslope_dots": raw_ils_dot,
            "geometric_error_m": gerr_m,
            "real_geometric_error_m": gerr_m,
            "heading_deg": 0.2,
        },
        "guidance": {"glideslope_vertical_sign": 1.0},
    }


class AnalyzeReferenceAgreementTests(unittest.TestCase):
    def test_reads_current_guidance_geometric_error_and_removes_profile_bias(self) -> None:
        rows = []
        for distance_m in (6000.0, 4500.0, 3000.0, 1800.0, 1200.0):
            raw_ils_dot = 0.2
            row = record(
                ra_m=100.0 + distance_m / 100.0,
                distance_m=distance_m,
                raw_ils_dot=raw_ils_dot,
            )
            row.pop("errors")
            row["state"]["glideslope_deviation_dots"] = raw_ils_dot
            row["guidance"] = {
                "glideslope_vertical_sign": 1.0,
                "geometric_altitude_error_m": -8.0,
                "geometric_profile_bias_m": 2.0,
            }
            rows.append(row)
        rows.append(
            {
                **rows[-1],
                "state": {**rows[-1]["state"], "radio_altitude_m": 100.0, "distance_to_threshold_m": 1100.0},
            }
        )
        rows.append(
            {
                **rows[-1],
                "state": {**rows[-1]["state"], "radio_altitude_m": 30.0, "distance_to_threshold_m": 220.0},
            }
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(path)

        self.assertAlmostEqual(report["ils_approach_check"]["geometric_error_m"], -8.0)
        self.assertAlmostEqual(report["ils_approach_check"]["real_geometric_error_m"], -10.0)
        self.assertAlmostEqual(report["threshold"]["real_geometric_error_m"], -10.0)

    def test_correlates_ils_with_distance_normalized_geometric_angle(self) -> None:
        rows = []
        for distance_m in (6000.0, 4000.0, 2500.0, 1500.0, 750.0, 500.0):
            geometric_dots = math.degrees(math.atan2(-10.0, distance_m)) / 0.35
            rows.append(
                record(
                    ra_m=130.0 + distance_m / 100.0,
                    distance_m=distance_m,
                    raw_ils_dot=-geometric_dots,
                )
            )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(path)

        self.assertIsNone(report["agreement"]["raw_ils_vs_real_corr"])
        self.assertGreater(report["agreement"]["normalized_raw_ils_vs_real_angular_dots_corr"], 0.99)
        self.assertTrue(report["gates"]["raw_real_angular_correlation_abs_ge_0_35_or_insufficient"])

    def test_uses_preflare_ils_gate_without_weakening_ra30_geometry_gate(self) -> None:
        rows = [
            record(ra_m=160.0 - index * 10.0, distance_m=3000.0 - index * 170.0, raw_ils_dot=0.05)
            for index in range(5)
        ]
        rows.extend(
            [
                record(ra_m=101.0, distance_m=1200.0, raw_ils_dot=0.12),
                record(ra_m=30.5, distance_m=220.0, raw_ils_dot=-0.62),
            ]
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(path)

        self.assertEqual(report["diagnosis"], "reference_agreement_ok")
        self.assertTrue(report["gates"]["raw_ils_approach_abs_le_0_5dot"])
        self.assertFalse(report["gates"]["raw_ils_threshold_abs_le_0_5dot"])
        self.assertAlmostEqual(report["ils_approach_check"]["raw_ils_glideslope_dots"], 0.12)
        self.assertAlmostEqual(report["threshold"]["raw_ils_glideslope_dots"], -0.62)

    def test_ignores_terminal_angular_noise_after_stabilized_approach(self) -> None:
        rows = []
        for distance_m, geometric_dots in zip(
            (6000.0, 4500.0, 3000.0, 1800.0, 1200.0),
            (-0.08, -0.10, -0.12, -0.14, -0.16),
        ):
            geometric_error_m = math.tan(math.radians(geometric_dots * 0.35)) * distance_m
            rows.append(
                record(
                    ra_m=100.0 + distance_m / 100.0,
                    distance_m=distance_m,
                    raw_ils_dot=-geometric_dots,
                    gerr_m=geometric_error_m,
                )
            )
        # The last kilometre is handled by the dedicated RA gates.  It must
        # not corrupt the stabilized-region angular agreement correlation.
        rows.extend(
            [
                record(ra_m=70.0, distance_m=900.0, raw_ils_dot=0.3),
                record(ra_m=50.0, distance_m=650.0, raw_ils_dot=-0.3),
                record(ra_m=30.0, distance_m=220.0, raw_ils_dot=0.0),
            ]
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(path)

        self.assertEqual(report["reference_correlation_min_distance_m"], 1000.0)
        self.assertGreater(
            report["agreement"]["normalized_raw_ils_vs_real_angular_dots_corr"],
            0.99,
        )
        self.assertTrue(report["gates"]["raw_real_angular_correlation_abs_ge_0_35_or_insufficient"])

    def test_accepts_independent_endpoint_gates_when_residual_correlation_is_noisy(self) -> None:
        rows = []
        for index, distance_m in enumerate((6200.0, 5400.0, 4600.0, 3800.0, 3000.0, 2200.0, 1400.0)):
            rows.append(
                record(
                    ra_m=180.0 + index,
                    distance_m=distance_m,
                    raw_ils_dot=(-0.25 if index % 2 else 0.25),
                    gerr_m=-10.0 + (index % 3),
                )
            )
        rows.extend(
            [
                record(ra_m=100.0, distance_m=1200.0, raw_ils_dot=0.08, gerr_m=-10.0),
                record(ra_m=30.0, distance_m=220.0, raw_ils_dot=0.1, gerr_m=-10.0),
            ]
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(path)

        self.assertFalse(report["gates"]["raw_real_angular_correlation_abs_ge_0_35_or_insufficient"])
        self.assertTrue(report["gates"]["independent_ils_geometry_endpoint_gates_ok"])
        self.assertEqual(report["diagnosis"], "reference_agreement_ok")

    def test_rejects_real_preflare_ils_error(self) -> None:
        rows = [record(ra_m=100.0, distance_m=1200.0, raw_ils_dot=0.7)]
        rows.extend(record(ra_m=130.0 + index * 10.0, distance_m=1700.0 + index * 200.0, raw_ils_dot=0.7) for index in range(5))
        rows.append(record(ra_m=30.0, distance_m=220.0, raw_ils_dot=0.0))
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(path)

        self.assertEqual(report["diagnosis"], "geometric_profile_ok_but_approach_ils_off")
        self.assertFalse(report["gates"]["raw_ils_approach_abs_le_0_5dot"])

    def test_explicit_ra100_sampling_policy_is_recorded_without_changing_legacy_gate(self) -> None:
        rows = [record(ra_m=100.0, distance_m=1200.0, raw_ils_dot=0.515)]
        rows.extend(record(ra_m=130.0 + index * 10.0, distance_m=1700.0 + index * 200.0, raw_ils_dot=0.1) for index in range(5))
        rows.append(record(ra_m=30.0, distance_m=220.0, raw_ils_dot=0.0))
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "telemetry.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
            report = analyze_reference_agreement(
                path,
                reference_policy={
                    "policy_id": "test_sampling_policy",
                    "schema_version": 1,
                    "raw_ils_approach_max_abs_dots": 0.52,
                },
            )

        self.assertEqual(report["diagnosis"], "reference_agreement_ok")
        self.assertEqual(report["reference_policy"]["policy_id"], "test_sampling_policy")
        self.assertTrue(report["gates"]["raw_ils_approach_abs_le_policy_limit"])
        self.assertFalse(report["gates"]["raw_ils_approach_abs_le_0_5dot"])


if __name__ == "__main__":
    unittest.main()
