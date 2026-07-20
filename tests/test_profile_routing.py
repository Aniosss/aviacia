from __future__ import annotations

import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from xp_pid_bridge.profile_routing import (
    load_routing_manifest,
    materialize_controller_profile,
    resolve_controller_profile,
    validate_routing_coverage,
)


class ProfileRoutingTests(unittest.TestCase):
    def _write_json(self, path: Path, payload: object) -> None:
        path.write_text(json.dumps(payload), encoding="utf-8")

    def test_materializes_bounded_top_level_override_with_verified_hash(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / "base.json"
            self._write_json(config, {"max_roll_command_deg": 12.0, "udp": {"state_bind_port": 1}})
            manifest_path = root / "routes.json"
            self._write_json(
                manifest_path,
                {
                    "schema_version": 1,
                    "routes": [
                        {
                            "id": "wind",
                            "match": {"tz_case": "wind"},
                            "base_config": "base.json",
                            "overrides": {"max_roll_command_deg": 10.0},
                        }
                    ],
                },
            )
            manifest, contract = load_routing_manifest(manifest_path, root)
            self.assertIsNotNone(manifest)
            coverage = validate_routing_coverage(manifest, contract, [{"name": "case", "tz_case": "wind"}])
            self.assertTrue(coverage["ok"])

            selection = resolve_controller_profile(
                {"name": "case", "tz_case": "wind"}, manifest, contract, manifest_path, root
            )
            effective = materialize_controller_profile(selection, root / "run", root)
            payload = json.loads(effective.read_text(encoding="utf-8"))

            self.assertEqual(payload["max_roll_command_deg"], 10.0)
            self.assertEqual(
                hashlib.sha256(effective.read_bytes()).hexdigest(), selection["effective_sha256"]
            )

    def test_rejects_missing_or_ambiguous_route_coverage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / "base.json"
            self._write_json(config, {"udp": {}})
            manifest_path = root / "routes.json"
            self._write_json(
                manifest_path,
                {
                    "schema_version": 1,
                    "routes": [
                        {"id": "one", "match": {"tz_case": "gear"}, "controller_config": "base.json"},
                        {"id": "two", "match": {"tz_case": "gear"}, "controller_config": "base.json"},
                    ],
                },
            )
            manifest, contract = load_routing_manifest(manifest_path, root)
            self.assertIsNotNone(manifest)

            coverage = validate_routing_coverage(
                manifest,
                contract,
                [{"name": "gear", "tz_case": "gear"}, {"name": "unseen", "tz_case": "unseen"}],
            )

            self.assertFalse(coverage["ok"])
            self.assertIn("scenario_gear_route_count_2", coverage["errors"])
            self.assertIn("scenario_unseen_route_count_0", coverage["errors"])

    def test_pending_profile_route_requires_explicit_coverage_override(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / "base.json"
            self._write_json(config, {"udp": {}})
            manifest_path = root / "routes.json"
            self._write_json(
                manifest_path,
                {
                    "schema_version": 1,
                    "routes": [{
                        "id": "pending",
                        "match": {"fault_category": "stabilizer_bias"},
                        "controller_config": "base.json",
                        "profile_status": "frozen_pending_coverage_validation",
                    }],
                },
            )
            manifest, contract = load_routing_manifest(manifest_path, root)
            scenario = {"name": "stab", "fault_category": "stabilizer_bias"}

            coverage = validate_routing_coverage(manifest, contract, [scenario])
            self.assertFalse(coverage["ok"])
            self.assertIn("scenario_stab_route_profile_not_live_admitted", coverage["errors"])
            with self.assertRaisesRegex(ValueError, "not live-admitted"):
                resolve_controller_profile(scenario, manifest, contract, manifest_path, root)

            coverage = validate_routing_coverage(
                manifest, contract, [scenario], allow_pending_profile_routes=True
            )
            self.assertTrue(coverage["ok"], coverage["errors"])
            selection = resolve_controller_profile(
                scenario,
                manifest,
                contract,
                manifest_path,
                root,
                allow_pending_profile_routes=True,
            )
            self.assertEqual(selection["route_id"], "pending")

    def test_allows_known_defaulted_controller_field_but_rejects_typo(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = root / "base.json"
            self._write_json(config, {"udp": {}})
            manifest_path = root / "routes.json"
            self._write_json(
                manifest_path,
                {
                    "schema_version": 1,
                    "routes": [
                        {
                            "id": "known_default",
                            "match": {"tz_case": "known"},
                            "base_config": "base.json",
                            "overrides": {"drift_compensation_enabled": True},
                        },
                        {
                            "id": "typo",
                            "match": {"tz_case": "typo"},
                            "base_config": "base.json",
                            "overrides": {"drift_compensation_enabld": True},
                        },
                    ],
                },
            )
            manifest, contract = load_routing_manifest(manifest_path, root)
            self.assertIsNotNone(manifest)
            coverage = validate_routing_coverage(
                manifest,
                contract,
                [{"name": "known", "tz_case": "known"}, {"name": "typo", "tz_case": "typo"}],
            )

            self.assertFalse(coverage["ok"])
            self.assertNotIn("route_known_default_route_override_key_invalid:drift_compensation_enabled", coverage["errors"])
            self.assertIn("route_typo_route_override_key_invalid:drift_compensation_enabld", coverage["errors"])

    def test_v2_fault_routing_has_one_valid_route_for_every_tz_case(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / (
            "config/pid_profiles/"
            "tz_v2_fault_routing_auto_intercept_capture_lateral_reacquire_manifest.json"
        )
        suite_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(suite_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)

        self.assertTrue(coverage["ok"], coverage["errors"])
        self.assertEqual(
            [item["route_ids"] for item in coverage["coverage"]],
            [
                ["nominal_auto_intercept_capture"],
                ["gear_wind_crab_early_axis_reacquire_v2"],
                ["stabilizer_lateral_capture_recovery_v1"],
                ["engine_lateral_capture_recovery_v1"],
                ["unseen_geometry_recovery_v1"],
            ],
        )

    def test_v3_fault_routing_keeps_one_valid_route_for_every_tz_case(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / (
            "config/pid_profiles/"
            "tz_v3_fault_routing_auto_intercept_capture_final_axis_owner_manifest.json"
        )
        suite_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(suite_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)

        self.assertTrue(coverage["ok"], coverage["errors"])
        self.assertEqual(
            [item["route_ids"] for item in coverage["coverage"]],
            [
                ["nominal_auto_intercept_capture"],
                ["gear_wind_crab_final_axis_owner_v3"],
                ["stabilizer_lateral_capture_recovery_v1"],
                ["engine_lateral_capture_recovery_v1"],
                ["unseen_geometry_recovery_v1"],
            ],
        )

    def test_v4_bridge045_fault_routing_keeps_one_valid_route_for_every_tz_case(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / (
            "config/pid_profiles/"
            "tz_v4_fault_routing_auto_intercept_bridge045_manifest.json"
        )
        suite_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(suite_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)

        self.assertTrue(coverage["ok"], coverage["errors"])
        self.assertEqual(
            [item["route_ids"] for item in coverage["coverage"]],
            [
                ["nominal_auto_intercept_bridge045"],
                ["gear_wind_crab_final_axis_owner_bridge045_v4"],
                ["stabilizer_lateral_capture_bridge045_v4"],
                ["engine_lateral_capture_bridge045_v4"],
                ["unseen_geometry_recovery_bridge045_v4"],
            ],
        )

    def test_v75_gear_bridge045_high_path_route_is_bounded_and_scenario_local(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v75_bridge045_high_path_recovery_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        gear_scenario = next(item for item in scenarios if item["tz_case"] == "gear")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [gear_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            gear_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_bridge045_intercept_high_path_recovery_v75")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["intercept_capture_high_path_recovery_enabled"])
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.5)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.35)
        self.assertTrue(payload["intercept_capture_sink_guard_require_geometric_line"])
        self.assertEqual(payload["plugin"]["max_yoke_pitch_ratio"], 0.45)

    def test_v76_gear_bridge045_combines_only_early_axis_and_bounded_vertical_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v76_bridge045_high_path_early_axis_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        gear_scenario = next(item for item in scenarios if item["tz_case"] == "gear")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [gear_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            gear_scenario, manifest, contract, manifest_path, workspace_root
        )
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["intercept_capture_high_path_recovery_enabled"])
        self.assertEqual(payload["final_axis_convergence_distance_m"], 24000.0)
        self.assertEqual(payload["final_axis_convergence_max_lateral_m"], 120.0)
        self.assertFalse(payload.get("drift_compensation_enabled", False))
        self.assertEqual(payload["pid"]["localizer"]["kp"], 4.0)

    def test_v77_gear_bridge045_adds_bounded_wind_feedforward_to_v75_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v77_bridge045_high_path_wind_feedforward_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        gear_scenario = next(item for item in scenarios if item["tz_case"] == "gear")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [gear_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            gear_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_bridge045_high_path_wind_feedforward_v77")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["intercept_capture_high_path_recovery_enabled"])
        self.assertTrue(payload["drift_compensation_enabled"])
        self.assertTrue(payload["drift_compensation_wind_triangle_enabled"])
        self.assertTrue(payload["drift_compensation_final_axis_feedforward_enabled"])
        self.assertEqual(payload["drift_compensation_max_correction_deg"], 2.0)
        self.assertEqual(payload["plugin"]["max_yoke_pitch_ratio"], 0.45)

    def test_v69_gear_feedforward_route_materializes_the_bounded_candidate(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v69_final_axis_feedforward_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)

        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            scenarios[0], manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_wind_crab_final_axis_feedforward_v69")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))
        self.assertTrue(payload["drift_compensation_final_axis_feedforward_enabled"])
        self.assertEqual(payload["drift_compensation_final_axis_feedforward_weight"], 0.35)

    def test_v70_gear_route_enables_intercept_phase_cross_track_closure(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v70_intercept_cross_track_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            scenarios[0], manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_wind_crab_intercept_cross_track_v70")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))
        self.assertTrue(payload["final_axis_hold_intercept_enabled"])
        self.assertTrue(payload["final_axis_hold_cross_track_convergence_enabled"])
        self.assertEqual(payload["final_axis_hold_cross_track_max_distance_m"], 6500.0)

    def test_v71_gear_route_enables_intercept_high_path_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v71_intercept_high_path_recovery_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            scenarios[0], manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_wind_crab_intercept_high_path_recovery_v71")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))
        self.assertTrue(payload["intercept_capture_above_profile_capture_enabled"])
        self.assertEqual(payload["above_profile_capture_distance_m"], 14000.0)
        self.assertEqual(payload["above_profile_capture_target_vs_mps"], -5.0)

    def test_v72_gear_route_adds_only_the_bounded_high_path_pitch_bias(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v72_intercept_high_path_pitch_bias_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            scenarios[0], manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_wind_crab_intercept_high_path_pitch_bias_v72")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))
        self.assertTrue(payload["intercept_capture_above_profile_capture_enabled"])
        self.assertEqual(payload["intercept_capture_above_profile_pitch_bias_deg"], -0.8)

    def test_v73_gear_route_uses_rate_aware_high_path_recovery_without_fixed_bias(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/gear_v73_intercept_high_path_rate_aware_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_gear_final_axis_feedforward_20260711.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            scenarios[0], manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "gear_wind_crab_intercept_high_path_rate_aware_v73")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))
        self.assertFalse(payload["intercept_capture_above_profile_capture_enabled"])
        self.assertTrue(payload["intercept_capture_high_path_recovery_enabled"])
        self.assertEqual(payload["intercept_capture_auto_offset_min_abs_m"], 0.1)
        self.assertEqual(payload["intercept_capture_sink_guard_descent_mps"], 6.2)
        self.assertEqual(payload["intercept_capture_sink_guard_release_descent_mps"], 5.4)
        self.assertEqual(payload["intercept_capture_sink_guard_min_pitch_deg"], 0.8)
        self.assertEqual(payload["intercept_capture_high_path_recovery_release_error_m"], 10.0)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.5)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.35)
        self.assertNotIn("intercept_capture_above_profile_pitch_bias_deg", payload)

    def test_v4_engine_route_enables_only_bounded_rudder_assist(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v4_engine_yaw_assist_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_assist_v4")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["rudder_control_enabled"])
        self.assertEqual(payload["rudder_heading_gain"], 0.18)
        self.assertEqual(payload["rudder_yaw_rate_damping_gain"], 0.08)
        self.assertEqual(payload["max_rudder_command_deg"], 3.0)
        self.assertEqual(payload["max_rudder_command_rate_deg_s"], 2.0)
        self.assertEqual(payload["roll_heading_gain"], 0.48)

    def test_v15_engine_route_materializes_bounded_left_throttle_compensation(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v15_engine_thrust_balance_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, scenarios)
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            scenarios[0], manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_thrust_balance_v15")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])
        self.assertEqual(payload["engine_asymmetry_weak_engine"], "left")
        self.assertAlmostEqual(payload["engine_asymmetry_weak_engine_command_scale"], 0.7694711751047342)
        self.assertTrue(payload["rudder_control_enabled"])

    def test_v16_engine_route_retains_thrust_balance_and_damps_vertical_response(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v16_engine_vertical_damped_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_vertical_damped_v16")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])
        self.assertAlmostEqual(payload["max_glideslope_descent_mps"], 6.2)
        self.assertAlmostEqual(payload["glideslope_vs_gain"], 0.75)
        self.assertAlmostEqual(payload["pitch_rate_damping_gain"], 0.32)
        self.assertAlmostEqual(payload["max_pitch_command_rate_deg_s"], 0.65)

    def test_v17_engine_route_delays_capture_handoff_without_widening_final_gate(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v17_engine_capture_handoff_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_capture_handoff_v17")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["intercept_capture_release_distance_m"], 4500.0)
        self.assertAlmostEqual(payload["intercept_lateral_arm_m"], 20.0)
        self.assertAlmostEqual(payload["max_pitch_command_rate_deg_s"], 0.85)
        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])

    def test_v18_engine_route_blends_vertical_laws_before_existing_handoff(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v18_engine_prehandoff_vertical_blend_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_prehandoff_vertical_blend_v18")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["intercept_capture_release_distance_m"], 6000.0)
        self.assertAlmostEqual(payload["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertAlmostEqual(payload["max_pitch_command_rate_deg_s"], 0.65)
        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])

    def test_v19_engine_route_recovers_high_geometry_before_ils_entry(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v19_engine_high_path_recovery_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_high_path_recovery_v19")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["intercept_approach_vertical_blend_distance_m"], 3000.0)
        self.assertAlmostEqual(payload["above_profile_capture_distance_m"], 9000.0)
        self.assertAlmostEqual(payload["above_profile_capture_error_m"], 15.0)
        self.assertTrue(payload["intercept_capture_high_path_recovery_enabled"])
        self.assertTrue(payload["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertAlmostEqual(
            payload["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.6
        )
        self.assertAlmostEqual(
            payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.35
        )
        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])

    def test_v20_engine_route_keeps_final_axis_active_during_bounded_yaw_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v20_engine_final_axis_yaw_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_final_axis_yaw_v20")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["rudder_heading_gain"], 0.26)
        self.assertAlmostEqual(payload["final_axis_convergence_gain_deg_per_m"], 0.055)
        self.assertAlmostEqual(payload["final_axis_convergence_near_gain_deg_per_m"], 0.08)
        self.assertAlmostEqual(payload["final_axis_convergence_blend_weight"], 0.72)
        self.assertAlmostEqual(payload["final_axis_convergence_heading_gate_override_distance_m"], 6000.0)
        self.assertAlmostEqual(payload["unstable_approach_max_heading_error_deg"], 4.8)
        self.assertAlmostEqual(payload["unstable_approach_timeout_s"], 3.0)
        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])

    def test_v21_engine_route_uses_live_calibrated_glideslope_polarity(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v21_engine_glideslope_polarity_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_glideslope_polarity_v21")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["glideslope_vertical_sign"], -1.0)
        self.assertAlmostEqual(payload["rudder_heading_gain"], 0.26)
        self.assertAlmostEqual(payload["final_axis_convergence_gain_deg_per_m"], 0.055)
        self.assertTrue(payload["engine_asymmetry_throttle_compensation_enabled"])

    def test_v22_engine_route_increases_only_high_path_recovery_authority(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v22_engine_high_path_authority_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_high_path_authority_v22")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["glideslope_vertical_sign"], 1.0)
        self.assertAlmostEqual(payload["intercept_capture_high_path_recovery_pitch_gain_deg_per_m"], 0.025)
        self.assertAlmostEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.70)
        self.assertAlmostEqual(payload["glideslope_vs_gain"], 0.75)
        self.assertAlmostEqual(payload["max_glideslope_descent_mps"], 6.2)

    def test_v23_engine_route_keeps_ils_feedback_bounded_by_geometry(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v23_engine_geometry_led_vertical_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))[0]

        selection = resolve_controller_profile(
            scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_geometry_led_vertical_v23")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertAlmostEqual(payload["geometric_profile_ils_blend"], 0.08)
        self.assertAlmostEqual(payload["glideslope_vertical_sign"], 1.0)
        self.assertAlmostEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.70)
        self.assertAlmostEqual(payload["max_glideslope_descent_mps"], 6.2)

    def test_v5_engine_route_combines_bounded_yaw_and_high_path_capture(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v5_engine_yaw_vertical_capture_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_vertical_capture_v5")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["rudder_control_enabled"])
        self.assertEqual(payload["rudder_heading_gain"], 0.18)
        self.assertEqual(payload["above_profile_capture_distance_m"], 9000.0)
        self.assertEqual(payload["above_profile_capture_error_m"], 20.0)
        self.assertEqual(payload["above_profile_capture_target_vs_mps"], -5.6)
        self.assertEqual(payload["above_profile_capture_max_descent_mps"], 6.0)
        self.assertEqual(payload["above_profile_capture_max_throttle"], 0.1)
        self.assertEqual(payload["above_profile_capture_airbrake_cmd_mm"], 0.0)

    def test_v6_engine_route_increases_only_bounded_yaw_authority_over_v5(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v6_engine_yaw_gain_vertical_capture_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_gain_vertical_capture_v6")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertEqual(payload["rudder_heading_gain"], 0.26)
        self.assertEqual(payload["rudder_yaw_rate_damping_gain"], 0.10)
        self.assertEqual(payload["max_rudder_command_deg"], 3.5)
        self.assertEqual(payload["max_rudder_command_rate_deg_s"], 2.5)
        self.assertEqual(payload["above_profile_capture_target_vs_mps"], -5.6)
        self.assertEqual(payload["above_profile_capture_max_descent_mps"], 6.0)

    def test_v7_engine_route_starts_existing_high_path_capture_during_intercept(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v7_engine_yaw_early_vertical_capture_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_early_vertical_capture_v7")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["intercept_capture_above_profile_capture_enabled"])
        self.assertEqual(payload["rudder_heading_gain"], 0.26)
        self.assertEqual(payload["above_profile_capture_target_vs_mps"], -5.6)
        self.assertEqual(payload["above_profile_capture_max_descent_mps"], 6.0)

    def test_v8_engine_route_uses_bounded_latched_approach_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v8_engine_yaw_latched_approach_recovery_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_latched_approach_recovery_v8")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["intercept_capture_high_path_recovery_enabled"])
        self.assertTrue(payload["intercept_capture_high_path_recovery_apply_in_approach"])
        self.assertEqual(payload["intercept_capture_high_path_recovery_release_error_m"], 10.0)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_extra_descent_mps"], 0.75)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 0.5)

    def test_v10_engine_route_does_not_latch_a_below_path_spawn_offset(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v10_engine_yaw_low_path_direct_capture_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_low_path_direct_capture_v10")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertFalse(payload["intercept_capture_auto_offset_enabled"])
        self.assertEqual(payload["intercept_capture_offset_m"], 0.0)

    def test_v13_engine_route_uses_bounded_startup_energy_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v13_engine_startup_energy_recovery_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_startup_energy_recovery_v13")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertEqual(payload["startup_command_stabilize_pitch_deg"], 1.25)
        self.assertEqual(payload["startup_command_stabilize_handoff_min_ias_mps"], 70.0)
        self.assertEqual(payload["startup_command_stabilize_handoff_max_abs_vs_mps"], 4.5)
        self.assertEqual(payload["startup_command_stabilize_handoff_stable_s"], 3.0)
        self.assertEqual(payload["intercept_heading_arm_deg"], 4.0)
        self.assertEqual(payload["intercept_lateral_arm_m"], 20.0)
        recovery = payload["collection_startup_recovery"]
        self.assertEqual(recovery["startup_command_stabilize_target_vs_mps"], -1.0)
        self.assertEqual(recovery["startup_command_stabilize_vs_gain_deg_per_mps"], 0.65)
        self.assertEqual(recovery["startup_command_stabilize_max_pitch_deg"], 7.5)
        self.assertEqual(payload["rudder_heading_gain"], 0.26)

    def test_v14_engine_route_retains_auto_capture_with_startup_recovery(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v14_engine_yaw_auto_capture_startup_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/xppython_06r_tz_acceptance_v1/suite.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_yaw_auto_capture_startup_v14")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertTrue(payload["intercept_capture_auto_offset_enabled"])
        self.assertEqual(payload["intercept_heading_arm_deg"], 4.0)
        self.assertEqual(payload["intercept_lateral_arm_m"], 20.0)
        self.assertEqual(payload["rudder_heading_gain"], 0.22)
        self.assertEqual(payload["collection_startup_recovery"]["startup_command_stabilize_target_vs_mps"], -1.0)

    def test_v24_engine_route_restores_ils_calibrated_geometry(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v24_engine_ils_calibrated_geometry_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_ils_calibrated_geometry_v24")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertEqual(payload["geometric_profile_altitude_bias_m"], -24.0)
        self.assertEqual(payload["geometric_profile_ils_blend"], 0.0)
        self.assertEqual(payload["threshold_crossing_height_m"], 15.24)

    def test_v25_engine_route_raises_only_high_path_recovery_authority(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v25_engine_high_path_authority_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_high_path_authority_v25")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertEqual(payload["geometric_profile_altitude_bias_m"], 0.0)
        self.assertEqual(payload["geometric_profile_ils_blend"], 0.08)
        self.assertEqual(payload["above_profile_capture_pitch_ceiling_deg"], -3.75)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 1.0)

    def test_v26_engine_route_raises_threshold_crossing_to_preserve_flare_window(self) -> None:
        workspace_root = Path(__file__).resolve().parents[1]
        manifest_path = workspace_root / "config/pid_profiles/tz_v26_engine_threshold_window_manifest.json"
        scenario_path = workspace_root / "config/scenario_sets/diagnostics/tz_v1_engine_asymmetry_v7.json"
        manifest, contract = load_routing_manifest(manifest_path, workspace_root)
        scenarios = json.loads(scenario_path.read_text(encoding="utf-8"))
        engine_scenario = next(item for item in scenarios if item["tz_case"] == "engine_asymmetry")

        self.assertIsNotNone(manifest)
        coverage = validate_routing_coverage(manifest, contract, [engine_scenario])
        self.assertTrue(coverage["ok"], coverage["errors"])
        selection = resolve_controller_profile(
            engine_scenario, manifest, contract, manifest_path, workspace_root
        )
        self.assertEqual(selection["route_id"], "engine_threshold_window_v26")
        with tempfile.TemporaryDirectory() as tmp:
            profile = materialize_controller_profile(selection, Path(tmp), workspace_root)
            payload = json.loads(profile.read_text(encoding="utf-8"))

        self.assertEqual(payload["threshold_crossing_height_m"], 20.0)
        self.assertEqual(payload["geometric_profile_altitude_bias_m"], 0.0)
        self.assertEqual(payload["intercept_capture_high_path_recovery_max_pitch_assist_deg"], 1.0)



if __name__ == "__main__":
    unittest.main()
