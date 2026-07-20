from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from scripts.check_xppython_collection import (
    TzAcceptanceConfig,
    _evaluate_tz_acceptance,
    _faults_enabled,
    check_collection,
    check_scenario,
)


def _record(
    *,
    seq: int,
    radio_altitude_m: float | None,
    distance_to_threshold_m: float,
    lateral_deviation_m: float | None = 0.0,
    glideslope_dots: float | None = 0.0,
    heading_error_deg: float | None = 0.0,
    crab_correction_deg: float | None = None,
    weight_on_wheels: bool = False,
) -> dict:
    return {
        "seq": seq,
        "phase": "ROLLOUT" if weight_on_wheels else "APPROACH",
        "state": {
            "radio_altitude_m": radio_altitude_m,
            "distance_to_threshold_m": distance_to_threshold_m,
            "lateral_deviation_m": lateral_deviation_m,
            "weight_on_wheels": weight_on_wheels,
            "ias_mps": 75.0,
            "ground_speed_mps": 76.0,
            "vertical_speed_mps": -2.5,
            "pitch_deg": 1.0,
            "roll_deg": 0.0,
        },
        "errors": {
            "glideslope_dots": glideslope_dots,
            "heading_deg": heading_error_deg,
            "localizer_dots": 0.1,
            "geometric_error_m": 0.0,
            "real_geometric_error_m": 0.0,
        },
        "command": {"roll_cmd_deg": 0.0, "pitch_cmd_deg": -1.0},
        "guidance": {
            "low_ias_guard_active": False,
            "final_guard_active": False,
            "drift_compensation_crosswind_correction_deg": crab_correction_deg,
        },
    }


class TzAcceptanceTests(unittest.TestCase):
    def test_missing_fault_enabled_list_is_treated_as_no_faults(self) -> None:
        self.assertEqual(_faults_enabled({"faults": {"enabled": None}}), set())
        self.assertEqual(_faults_enabled({"fault_profile": {"enabled": None}}), set())

    def test_collection_resolves_candidate_sweep_artifact_leaf(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            collection_dir = Path(tmp) / "collection"
            wrapper = collection_dir / "0000_engine_case"
            artifact = wrapper / wrapper.name
            artifact.mkdir(parents=True)
            (artifact / "controller_stdout.txt").write_text("", encoding="utf-8")

            with patch(
                "scripts.check_xppython_collection.check_scenario",
                return_value={"scenario": {"name": "engine_case"}},
            ) as check:
                reports = check_collection(collection_dir, controller_config=None)

        self.assertEqual(reports, [{"scenario": {"name": "engine_case"}}])
        self.assertEqual(check.call_args.args[0], artifact)

    def test_collection_resolves_uniquely_nested_candidate_leaf_with_different_name(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            collection_dir = Path(tmp) / "collection"
            wrapper = collection_dir / "0016_gear_case"
            artifact = wrapper / "0000_tz_five_group_v1_train_0016"
            artifact.mkdir(parents=True)
            (artifact / "controller_stdout.txt").write_text("", encoding="utf-8")

            with patch(
                "scripts.check_xppython_collection.check_scenario",
                return_value={"scenario": {"name": "gear_case"}},
            ) as check:
                reports = check_collection(collection_dir, controller_config=None)

        self.assertEqual(reports, [{"scenario": {"name": "gear_case"}}])
        self.assertEqual(check.call_args.args[0], artifact)

    def test_collection_leaves_ambiguous_replica_wrapper_unresolved(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            collection_dir = Path(tmp) / "collection"
            wrapper = collection_dir / "0016_gear_case"
            for name in ("0000_first", "0001_second"):
                leaf = wrapper / name
                leaf.mkdir(parents=True)
                (leaf / "controller_stdout.txt").write_text("", encoding="utf-8")

            with patch(
                "scripts.check_xppython_collection.check_scenario",
                return_value={"scenario": {"name": "ambiguous"}},
            ) as check:
                check_collection(collection_dir, controller_config=None)

        self.assertEqual(check.call_args.args[0], wrapper)

    def test_nominal_scenario_passes_all_strict_tz_gates(self) -> None:
        records = [
            _record(seq=1, radio_altitude_m=70.0, distance_to_threshold_m=1300.0),
            _record(
                seq=2,
                radio_altitude_m=30.4,
                distance_to_threshold_m=550.0,
                lateral_deviation_m=-4.8,
                glideslope_dots=1.4,
                heading_error_deg=-0.6,
            ),
            _record(seq=3, radio_altitude_m=8.0, distance_to_threshold_m=10.0),
            _record(
                seq=4,
                radio_altitude_m=0.0,
                distance_to_threshold_m=850.0,
                weight_on_wheels=True,
            ),
        ]

        report = _evaluate_tz_acceptance(records, {"faults": {"enabled": []}})

        self.assertTrue(report["accepted"])
        self.assertEqual(report["evidence_missing"], [])
        self.assertEqual(report["violations"], [])
        self.assertAlmostEqual(report["metrics"]["glideslope_at_30m"]["value_deg"], 0.49)
        self.assertEqual(report["metrics"]["glideslope_at_30m"]["criterion"], "nominal")
        self.assertTrue(report["metrics"]["heading_at_30m"]["applicable"])

    def test_nominal_scenario_reports_every_failed_tz_gate(self) -> None:
        records = [
            _record(seq=1, radio_altitude_m=60.0, distance_to_threshold_m=1200.0),
            _record(
                seq=2,
                radio_altitude_m=30.0,
                distance_to_threshold_m=500.0,
                lateral_deviation_m=5.1,
                glideslope_dots=1.5,
                heading_error_deg=0.71,
            ),
            _record(seq=3, radio_altitude_m=5.0, distance_to_threshold_m=5.0),
            _record(
                seq=4,
                radio_altitude_m=0.0,
                distance_to_threshold_m=901.0,
                weight_on_wheels=True,
            ),
        ]

        report = _evaluate_tz_acceptance(records, {"faults": {"enabled": []}})

        self.assertFalse(report["accepted"])
        self.assertEqual(
            set(report["violations"]),
            {
                "tz_lateral_at_30m_out_of_limit",
                "tz_glideslope_at_30m_out_of_limit",
                "tz_heading_at_30m_out_of_limit",
                "tz_touchdown_distance_out_of_limit",
            },
        )

    def test_crosswind_heading_is_evaluated_relative_to_logged_crab(self) -> None:
        records = [
            _record(
                seq=1,
                radio_altitude_m=30.0,
                distance_to_threshold_m=400.0,
                lateral_deviation_m=1.0,
                glideslope_dots=0.4,
                heading_error_deg=-4.4,
                crab_correction_deg=-4.1,
            ),
            _record(
                seq=2,
                radio_altitude_m=0.0,
                distance_to_threshold_m=400.0,
                weight_on_wheels=True,
            ),
        ]

        report = _evaluate_tz_acceptance(records, {"faults": {"enabled": []}})

        heading = report["metrics"]["heading_at_30m"]
        self.assertTrue(report["accepted"])
        self.assertEqual(heading["evaluation_basis"], "crab_relative")
        self.assertAlmostEqual(heading["raw_runway_relative_value_deg"], -4.4)
        self.assertAlmostEqual(heading["crab_correction_deg"], -4.1)
        self.assertAlmostEqual(heading["value_deg"], -0.3)
        self.assertTrue(heading["passed"])

    def test_fault_specific_limits_are_selected_from_enabled_faults(self) -> None:
        cases = (
            ("gear_misconfig", 1.9, 0.665, "gear", 0.7),
            ("stabilizer_bias", 2.8, 0.98, "stabilizer", 1.0),
            ("stabilizer_jam", 2.9, 1.015, "stabilizer", 1.0),
        )
        for fault, dots, expected_deg, criterion, limit_deg in cases:
            with self.subTest(fault=fault):
                records = [
                    _record(
                        seq=1,
                        radio_altitude_m=30.0,
                        distance_to_threshold_m=400.0,
                        lateral_deviation_m=1.0,
                        glideslope_dots=dots,
                        heading_error_deg=4.0,
                    ),
                    _record(
                        seq=2,
                        radio_altitude_m=0.0,
                        distance_to_threshold_m=400.0,
                        weight_on_wheels=True,
                    ),
                ]
                report = _evaluate_tz_acceptance(
                    records,
                    {"faults": {"enabled": [fault]}},
                )
                metric = report["metrics"]["glideslope_at_30m"]
                self.assertAlmostEqual(metric["value_deg"], expected_deg)
                self.assertEqual(metric["criterion"], criterion)
                self.assertEqual(metric["limit_deg"], limit_deg)
                self.assertFalse(report["metrics"]["heading_at_30m"]["applicable"])
                self.assertEqual(
                    "tz_glideslope_at_30m_out_of_limit" in report["violations"],
                    expected_deg > limit_deg,
                )

    def test_engine_asymmetry_uses_five_degree_heading_limit(self) -> None:
        records = [
            _record(
                seq=1,
                radio_altitude_m=30.0,
                distance_to_threshold_m=400.0,
                lateral_deviation_m=1.0,
                glideslope_dots=0.5,
                heading_error_deg=5.01,
            ),
            _record(
                seq=2,
                radio_altitude_m=0.0,
                distance_to_threshold_m=300.0,
                weight_on_wheels=True,
            ),
        ]

        report = _evaluate_tz_acceptance(
            records,
            {"faults": {"enabled": ["engine_asymmetry"]}},
        )

        heading = report["metrics"]["heading_at_30m"]
        self.assertTrue(heading["applicable"])
        self.assertEqual(heading["criterion"], "engine_asymmetry")
        self.assertEqual(heading["limit_deg"], 5.0)
        self.assertIn("tz_heading_at_30m_out_of_limit", report["violations"])
        glideslope = report["metrics"]["glideslope_at_30m"]
        self.assertTrue(glideslope["applicable"])
        self.assertEqual(glideslope["criterion"], "engine_asymmetry")
        self.assertAlmostEqual(glideslope["limit_deg"], 0.175)
        self.assertTrue(glideslope["passed"])

    def test_engine_asymmetry_requires_half_dot_glideslope_at_30m(self) -> None:
        records = [
            _record(
                seq=1,
                radio_altitude_m=30.0,
                distance_to_threshold_m=400.0,
                lateral_deviation_m=1.0,
                glideslope_dots=0.51,
                heading_error_deg=0.0,
            ),
            _record(
                seq=2,
                radio_altitude_m=0.0,
                distance_to_threshold_m=300.0,
                weight_on_wheels=True,
            ),
        ]

        report = _evaluate_tz_acceptance(
            records,
            {"faults": {"enabled": ["engine_asymmetry"]}},
        )

        self.assertIn("tz_glideslope_at_30m_out_of_limit", report["violations"])

    def test_missing_or_out_of_tolerance_evidence_cannot_pass(self) -> None:
        config = TzAcceptanceConfig(radio_altitude_tolerance_m=1.0)
        records = [
            _record(
                seq=1,
                radio_altitude_m=33.0,
                distance_to_threshold_m=400.0,
                lateral_deviation_m=None,
                glideslope_dots=None,
                heading_error_deg=None,
            )
        ]

        report = _evaluate_tz_acceptance(
            records,
            {"faults": {"enabled": []}},
            config=config,
        )

        self.assertFalse(report["accepted"])
        self.assertEqual(report["evaluation_sample"]["radio_altitude_error_m"], 3.0)
        self.assertEqual(
            set(report["evidence_missing"]),
            {
                "radio_altitude_30m_sample_outside_tolerance",
                "lateral_at_30m_missing",
                "glideslope_at_30m_missing",
                "heading_at_30m_missing",
                "touchdown_after_threshold_missing",
            },
        )

    def test_dot_angle_and_altitude_tolerance_are_explicitly_configurable(self) -> None:
        config = TzAcceptanceConfig(
            radio_altitude_tolerance_m=5.0,
            glideslope_dot_angle_deg=0.25,
        )
        records = [
            _record(
                seq=1,
                radio_altitude_m=34.0,
                distance_to_threshold_m=400.0,
                lateral_deviation_m=0.0,
                glideslope_dots=2.0,
                heading_error_deg=0.0,
            ),
            _record(
                seq=2,
                radio_altitude_m=5.0,
                distance_to_threshold_m=1.0,
            ),
            _record(
                seq=3,
                radio_altitude_m=0.0,
                distance_to_threshold_m=100.0,
                weight_on_wheels=True,
            ),
        ]

        report = _evaluate_tz_acceptance(
            records,
            {"faults": {"enabled": []}},
            config=config,
        )

        self.assertTrue(report["accepted"])
        self.assertEqual(report["requirements"]["radio_altitude_tolerance_m"], 5.0)
        self.assertEqual(report["requirements"]["glideslope_dot_angle_deg"], 0.25)
        self.assertEqual(report["metrics"]["glideslope_at_30m"]["value_deg"], 0.5)

    def test_check_scenario_adds_tz_result_without_replacing_legacy_verdict(self) -> None:
        records = [
            _record(seq=1, radio_altitude_m=70.0, distance_to_threshold_m=1300.0),
            _record(
                seq=2,
                radio_altitude_m=30.0,
                distance_to_threshold_m=500.0,
                lateral_deviation_m=4.0,
                glideslope_dots=1.0,
                heading_error_deg=0.5,
            ),
            _record(seq=3, radio_altitude_m=5.0, distance_to_threshold_m=1.0),
            _record(
                seq=4,
                radio_altitude_m=0.0,
                distance_to_threshold_m=100.0,
                weight_on_wheels=True,
            ),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            scenario_dir = Path(tmp)
            (scenario_dir / "scenario.json").write_text(
                json.dumps({"name": "tz_integration", "faults": {"enabled": []}}),
                encoding="utf-8",
            )
            (scenario_dir / "controller_stdout.txt").write_text("", encoding="utf-8")
            with patch(
                "scripts.check_xppython_collection.parse_controller_stdout",
                return_value=records,
            ):
                report = check_scenario(scenario_dir, geometric_bias_m=0.0)

        self.assertIn("accepted", report)
        self.assertIn("tz_acceptance", report)
        self.assertTrue(report["tz_acceptance"]["strict"])
        self.assertTrue(report["tz_acceptance"]["accepted"])


if __name__ == "__main__":
    unittest.main()
