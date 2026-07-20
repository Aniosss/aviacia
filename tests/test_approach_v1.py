from __future__ import annotations

import argparse
import math
import json
import tempfile
import unittest
from dataclasses import asdict, replace
from pathlib import Path
from unittest.mock import patch

from xp_pid_bridge.adapters import DEFAULT_DREFS, XPlaneConnectXAdapter
from xp_pid_bridge.approach import ApproachProfile, VappEstimator
from xp_pid_bridge.cascade_v3 import CascadeV3ApproachController
from xp_pid_bridge.contracts import ApproachCommand, ApproachState, ReferenceState, ScenarioConfig
from xp_pid_bridge.controller_v1 import BaselineApproachController
from xp_pid_bridge.glideslope_controller import (
    EngineAsymmetryCompensationObserver,
    TwoPidApproachController,
    engine_asymmetry_fault_status_estimate,
    engine_asymmetry_throttle_pair,
    load_config,
    predictive_lateral_brake,
    startup_handoff_state_stable,
)
from xp_pid_bridge.legacy_xpcx import (
    SmoothCommandDirector,
    SmoothLateralDirector,
    approach_command_from_legacy,
    lateral_director_from_plugin_config,
    legacy_flaps_command,
    legacy_phase_gate_diagnostics,
    managed_speed_target_mps,
    prefinal_vertical_reference_altitude_m,
    legacy_phase_gates,
    reference_from_legacy,
    simulator_state_from_approach_state,
)
from xp_pid_bridge.packets import ControlCommand
from xp_pid_bridge.faults import FAULT_BITS
from xp_pid_bridge.phase_replay import replay_final_entry_gates
from xp_pid_bridge.run_logging import RunLogger, analyze_run, tuning_recommendations
from xp_pid_bridge.scenario import (
    GLIDESLOPE_TUNING_FAULTS,
    ScenarioSamplerConfig,
    sample_scenarios,
    write_scenarios,
)
from xp_pid_bridge.setup_audit import audit_legacy_xpcx_setup
from scripts.check_xppython_collection import (
    _closest_airborne_prethreshold,
    _first_wow_before_threshold,
    _signed_distance_to_threshold_m,
    _post_spawn_state,
    check_scenario,
)
from scripts.build_step3_pid_corrections_dataset import _export_candidate
from scripts.collect_xppython_scenarios import (
    _controller_snapshot_from_pairs,
    _early_reject_reason,
    _health_check_report,
    _midcourse_reject_reason,
    _premature_low_ra_reason,
    _post_spawn_precheck,
    _touchdown_stop_candidate,
    expected_spawn_plugin_version,
    spawn_plugin_version_contract,
)
from scripts.export_xppython_collection import parse_controller_stdout
from scripts.run_pid_candidate_sweep import _run_collect
from scripts.run_neural_pid_v1_collection_batch import (
    DEFAULT_ENGINE_STAB_WIND_PROFILES,
    DEFAULT_GEAR_WIND_PROFILES,
    DEFAULT_STABILIZER_BIAS_PROFILES,
    _effective_midcourse_reject_policy,
    _effective_post_spawn_policy,
    _effective_profiles_path,
    _uses_engine_stab_wind_profiles,
    _uses_gear_wind_profiles,
    _uses_stabilizer_bias_profiles,
    build_sweep_command,
)
from scripts.run_xpcx_legacy_pid import _apply_legacy_xpcx_command
from scripts.send_xppython_spawn import scenario_to_spawn_payload
from scripts.tune_pid_from_dataset import score_records


def make_state(**overrides) -> ApproachState:
    values = dict(
        sim_time_s=1.0,
        latitude_deg=55.95,
        longitude_deg=37.30,
        altitude_m=800.0,
        radio_altitude_m=600.0,
        indicated_airspeed_mps=72.0,
        true_airspeed_mps=72.0,
        ground_speed_mps=72.0,
        vertical_speed_mps=-3.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        yaw_deg=60.0,
        p_deg_s=0.0,
        q_deg_s=0.0,
        r_deg_s=0.0,
        normal_accel_g=1.0,
        localizer_deviation_dots=-1.5,
        glideslope_deviation_dots=-1.0,
        distance_to_threshold_m=12000.0,
        lateral_deviation_m=500.0,
        reference_altitude_m=820.0,
        vertical_error_m=20.0,
        runway_heading_deg=75.074,
        heading_error_deg=-15.0,
        gross_weight_kg=180000.0,
        fuel_total_kg=35000.0,
        flap_ratio=0.75,
        flap_config=6,
        gear_down=True,
        throttle_norm=0.2,
        speedbrake_ratio=0.0,
        stall_warning=False,
        overspeed_warning=False,
        vapp_mps=72.0,
        vapp_kt=140.0,
    )
    values.update(overrides)
    return ApproachState(**values)


class ApproachV1Tests(unittest.TestCase):
    def test_predictive_lateral_brake_is_disabled_outside_its_time_horizon(self) -> None:
        intercept, strength, time_to_axis_s = predictive_lateral_brake(
            -2.0,
            100.0,
            4.0,
            geometric_lateral_sign=-1.0,
            horizon_s=20.0,
            full_strength_time_s=5.0,
            max_brake_intercept_deg=0.8,
        )

        self.assertEqual(intercept, -2.0)
        self.assertEqual(strength, 0.0)
        self.assertEqual(time_to_axis_s, 25.0)

    def test_predictive_lateral_brake_reverses_only_an_imminent_toward_axis_demand(self) -> None:
        intercept, strength, time_to_axis_s = predictive_lateral_brake(
            -2.0,
            30.0,
            6.0,
            geometric_lateral_sign=-1.0,
            horizon_s=20.0,
            full_strength_time_s=5.0,
            max_brake_intercept_deg=0.8,
        )

        self.assertAlmostEqual(time_to_axis_s, 5.0)
        self.assertEqual(strength, 1.0)
        self.assertEqual(intercept, 0.8)

    def test_predictive_lateral_brake_does_not_override_an_existing_outward_demand(self) -> None:
        intercept, strength, time_to_axis_s = predictive_lateral_brake(
            0.5,
            30.0,
            6.0,
            geometric_lateral_sign=-1.0,
            horizon_s=20.0,
            full_strength_time_s=5.0,
            max_brake_intercept_deg=0.8,
        )

        self.assertAlmostEqual(time_to_axis_s, 5.0)
        self.assertEqual(strength, 0.0)
        self.assertEqual(intercept, 0.5)

    def test_gear_misconfiguration_flag_forces_a_fail_closed_abort_before_touchdown(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        controller = TwoPidApproachController(config)
        state = simulator_state_from_approach_state(make_state(radio_altitude_m=500.0), ScenarioConfig())
        state.fault_flags = FAULT_BITS["gear_misconfig"]

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertEqual(controller.phase, "ABORT")
        self.assertEqual(controller.last_guidance["abort_reason"], "gear_misconfig")
        self.assertTrue(math.isfinite(command.elevator_cmd_g))

    def test_stabilizer_jam_can_use_a_dedicated_fail_closed_shield(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.abort_on_stabilizer_jam = True
        controller = TwoPidApproachController(config)
        state = simulator_state_from_approach_state(make_state(radio_altitude_m=500.0), ScenarioConfig())
        state.fault_flags = FAULT_BITS["stabilizer_jam"]

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertEqual(controller.phase, "ABORT")
        self.assertEqual(controller.last_guidance["abort_reason"], "stabilizer_jam")
        self.assertTrue(math.isfinite(command.elevator_cmd_g))

    def test_unstable_heading_gate_uses_crab_compensated_residual_only_when_enabled(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.unstable_approach_timeout_s = 0.0
        config.unstable_approach_max_geometric_error_m = 999.0
        config.unstable_approach_heading_crab_compensation_enabled = True

        def approach_state(sim_time_s: float, heading_error_deg: float):
            state = simulator_state_from_approach_state(
                make_state(
                    sim_time_s=sim_time_s,
                    radio_altitude_m=150.0,
                    heading_error_deg=heading_error_deg,
                    yaw_deg=75.074 + heading_error_deg,
                    lateral_deviation_m=0.0,
                    localizer_deviation_dots=0.0,
                    glideslope_deviation_dots=0.0,
                    distance_to_threshold_m=4000.0,
                    vertical_speed_mps=-3.8,
                ),
                ScenarioConfig(),
            )
            state.crosswind_mps = -6.0
            return state

        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.update(approach_state(1.0, -6.0))

        self.assertEqual(controller.phase, "APPROACH")
        self.assertAlmostEqual(
            controller.last_guidance["unstable_heading_crab_correction_deg"],
            math.degrees(math.asin(-6.0 / 72.0)),
        )
        self.assertLess(
            abs(controller.last_guidance["unstable_heading_error_effective_deg"]),
            config.unstable_approach_max_heading_error_deg,
        )

        controller.update(approach_state(2.0, -9.0))

        self.assertEqual(controller.phase, "ABORT")
        self.assertEqual(controller.last_guidance["abort_reason"], "unstable_heading_error")

        raw_config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        raw_config.unstable_approach_timeout_s = 0.0
        raw_config.unstable_approach_max_geometric_error_m = 999.0
        raw_controller = TwoPidApproachController(raw_config)
        raw_controller.phase = "APPROACH"
        raw_controller.update(approach_state(1.0, -6.0))

        self.assertEqual(raw_controller.phase, "ABORT")

    def test_unstable_heading_gate_allows_only_converging_lateral_target_recovery(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.unstable_approach_timeout_s = 0.0
        config.unstable_approach_max_geometric_error_m = 999.0
        config.unstable_approach_heading_crab_compensation_enabled = True
        config.unstable_approach_allow_converging_heading_target_recovery = True
        config.unstable_approach_heading_target_recovery_min_distance_m = 1000.0
        config.unstable_approach_heading_target_recovery_max_lateral_m = 15.0
        config.unstable_approach_heading_target_recovery_max_error_deg = 5.0
        config.unstable_approach_heading_target_recovery_min_improvement_deg_s = 0.5

        def state_for(yaw_deg: float) -> SimulatorState:
            state = simulator_state_from_approach_state(
                make_state(
                    sim_time_s=1.0,
                    radio_altitude_m=150.0,
                    yaw_deg=yaw_deg,
                    heading_error_deg=yaw_deg - 75.074,
                    lateral_deviation_m=5.0,
                    localizer_deviation_dots=0.0,
                    glideslope_deviation_dots=0.0,
                    distance_to_threshold_m=3000.0,
                ),
                ScenarioConfig(),
            )
            state.crosswind_mps = -6.0
            return state

        converging_controller = TwoPidApproachController(config)
        converging_controller.phase = "APPROACH"
        converging_controller._last_sim_time_s = 0.95
        converging_controller._last_lateral_target_heading_deg = 71.0
        converging_controller._last_lateral_target_heading_error_deg = -4.0
        converging_controller.update(state_for(74.0))

        self.assertEqual(converging_controller.phase, "APPROACH")
        self.assertEqual(
            converging_controller.last_guidance["converging_heading_target_recovery_active"],
            1.0,
        )
        self.assertGreater(
            converging_controller.last_guidance["heading_target_recovery_improvement_deg_s"],
            config.unstable_approach_heading_target_recovery_min_improvement_deg_s,
        )

        diverging_controller = TwoPidApproachController(config)
        diverging_controller.phase = "APPROACH"
        diverging_controller._last_sim_time_s = 0.95
        diverging_controller._last_lateral_target_heading_deg = 71.0
        diverging_controller._last_lateral_target_heading_error_deg = -3.0
        diverging_controller.update(state_for(75.0))

        self.assertEqual(diverging_controller.phase, "ABORT")
        self.assertEqual(diverging_controller.last_guidance["abort_reason"], "unstable_heading_error")

    def test_crosswind_guidance_filter_smooths_shared_crab_reference(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.drift_compensation_crosswind_filter_tau_s = 2.0
        controller = TwoPidApproachController(config)

        self.assertAlmostEqual(controller._crosswind_for_guidance(-6.0, 1.0), -6.0)
        self.assertAlmostEqual(controller._crosswind_for_guidance(-3.0, 1.0), -5.0)

        self.assertTrue(math.isnan(controller._crosswind_for_guidance(math.nan, 1.0)))
        self.assertAlmostEqual(controller._crosswind_for_guidance(-3.0, 1.0), -3.0)

        controller._reset_for_teleport()
        self.assertAlmostEqual(controller._crosswind_for_guidance(-3.0, 1.0), -3.0)

    def test_engine_asymmetry_throttle_compensation_restores_weakened_command(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.engine_asymmetry_throttle_compensation_enabled = True
        config.engine_asymmetry_weak_engine = "left"
        config.engine_asymmetry_weak_engine_command_scale = 0.8

        left, right, active, reason = engine_asymmetry_throttle_pair(0.4, config, active=True)

        self.assertTrue(active)
        self.assertEqual(reason, "left")
        self.assertAlmostEqual(left, 0.5)
        self.assertAlmostEqual(right, 0.4)

        left, right, active, reason = engine_asymmetry_throttle_pair(0.4, config, active=False)
        self.assertFalse(active)
        self.assertEqual(reason, "disabled")
        self.assertAlmostEqual(left, 0.4)
        self.assertAlmostEqual(right, 0.4)

        config.engine_asymmetry_weak_engine_command_scale = 0.2
        left, right, active, reason = engine_asymmetry_throttle_pair(0.4, config, active=True)
        self.assertFalse(active)
        self.assertEqual(reason, "invalid_command_scale")
        self.assertAlmostEqual(left, 0.4)
        self.assertAlmostEqual(right, 0.4)

    def test_auto_engine_asymmetry_observer_identifies_and_latches_side(self) -> None:
        observer = EngineAsymmetryCompensationObserver()

        for _ in range(2):
            weak_engine, scale, active, reason = observer.update(
                left_thrust_norm=0.72,
                right_thrust_norm=0.80,
                previous_left_command_norm=0.80,
                previous_right_command_norm=0.80,
            )
            self.assertEqual(weak_engine, "left")
            self.assertAlmostEqual(scale or 0.0, 0.9)
            self.assertFalse(active)
            self.assertEqual(reason, "auto_candidate")

        weak_engine, scale, active, reason = observer.update(
            left_thrust_norm=0.72,
            right_thrust_norm=0.80,
            previous_left_command_norm=0.80,
            previous_right_command_norm=0.80,
        )
        self.assertEqual(weak_engine, "left")
        self.assertAlmostEqual(scale or 0.0, 0.9)
        self.assertTrue(active)
        self.assertEqual(reason, "auto_identified")

        # Once the weak engine has been boosted, equal absolute thrust still
        # yields the same command-normalized scale and must not disable it.
        weak_engine, scale, active, reason = observer.update(
            left_thrust_norm=0.80,
            right_thrust_norm=0.80,
            previous_left_command_norm=0.80 / 0.9,
            previous_right_command_norm=0.80,
        )
        self.assertEqual(weak_engine, "left")
        self.assertAlmostEqual(scale or 0.0, 0.9)
        self.assertTrue(active)
        self.assertEqual(reason, "auto_identified")

        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.engine_asymmetry_throttle_compensation_enabled = True
        config.engine_asymmetry_weak_engine = "auto"
        left, right, active, reason = engine_asymmetry_throttle_pair(
            0.4,
            config,
            active=True,
            observed_weak_engine=weak_engine,
            observed_command_scale=scale,
        )
        self.assertTrue(active)
        self.assertEqual(reason, "left")
        self.assertAlmostEqual(left, 0.4 / 0.9)
        self.assertAlmostEqual(right, 0.4)

    def test_auto_engine_asymmetry_uses_directional_bridge_status_before_thrust_observer(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.engine_asymmetry_throttle_compensation_enabled = True
        config.engine_asymmetry_weak_engine = "auto"
        config.engine_asymmetry_weak_engine_command_scale = 0.904

        side, scale, active, reason = engine_asymmetry_fault_status_estimate(
            FAULT_BITS["engine_asymmetry"],
            1,
            2,
            config,
        )

        self.assertTrue(active)
        self.assertEqual(side, "right")
        self.assertAlmostEqual(scale or 0.0, 0.904)
        self.assertEqual(reason, "auto_fault_status_right")
        left, right, allocated, allocation_reason = engine_asymmetry_throttle_pair(
            0.452,
            config,
            active=True,
            observed_weak_engine=side,
            observed_command_scale=scale,
        )
        self.assertTrue(allocated)
        self.assertEqual(allocation_reason, "right")
        self.assertAlmostEqual(left, 0.452)
        self.assertAlmostEqual(right, 0.5)

        side, scale, active, reason = engine_asymmetry_fault_status_estimate(
            FAULT_BITS["engine_asymmetry"],
            2,
            2,
            config,
        )
        self.assertFalse(active)
        self.assertIsNone(side)
        self.assertIsNone(scale)
        self.assertEqual(reason, "auto_fault_status_ambiguous")

    def test_startup_handoff_gate_requires_stable_airspeed_vertical_speed_and_pitch(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "ismpu_bridge_06r_smooth_glideslope_config.json"
        )
        config.startup_command_stabilize_handoff_min_ias_mps = 70.0
        config.startup_command_stabilize_handoff_max_abs_vs_mps = 4.5
        config.startup_command_stabilize_handoff_max_abs_pitch_deg = 8.0

        stable = simulator_state_from_approach_state(
            make_state(indicated_airspeed_mps=74.0, vertical_speed_mps=-4.0, pitch_deg=3.0),
            ScenarioConfig(),
        )
        self.assertTrue(startup_handoff_state_stable(stable, config))

        self.assertFalse(
            startup_handoff_state_stable(
                simulator_state_from_approach_state(
                    make_state(indicated_airspeed_mps=69.9), ScenarioConfig()
                ),
                config,
            )
        )
        self.assertFalse(
            startup_handoff_state_stable(
                simulator_state_from_approach_state(
                    make_state(vertical_speed_mps=-4.6), ScenarioConfig()
                ),
                config,
            )
        )
        self.assertFalse(
            startup_handoff_state_stable(
                simulator_state_from_approach_state(make_state(pitch_deg=8.1), ScenarioConfig()),
                config,
            )
        )

    def test_collection_batch_routes_engine_stab_wind_profiles(self) -> None:
        args = argparse.Namespace(
            profiles="fallback_profiles.json",
            sensor_profiles="",
            sensor_control_degradation_profiles="",
            loc_invalid_profiles="",
            clean_ils_reference_profiles="",
            clean_vertical_balance_profiles="",
            weather_final_axis_profiles="",
            engine_stab_wind_profiles=str(DEFAULT_ENGINE_STAB_WIND_PROFILES),
            stabilizer_bias_profiles=str(DEFAULT_STABILIZER_BIAS_PROFILES),
            disable_sensor_profile_routing=False,
            disable_clean_ils_reference_profile_routing=False,
            disable_clean_vertical_balance_profile_routing=False,
            disable_weather_final_axis_profile_routing=False,
            disable_engine_stab_wind_profile_routing=False,
            disable_stabilizer_bias_profile_routing=False,
            disable_large_offset_profile_routing=False,
        )
        scenario = {
            "name": "combined_approach_faults_test",
            "faults": {"enabled": ["engine_asymmetry", "stabilizer_bias"]},
        }

        self.assertTrue(_uses_engine_stab_wind_profiles(args, [scenario]))
        self.assertEqual(_effective_profiles_path(args, [scenario]), DEFAULT_ENGINE_STAB_WIND_PROFILES)
        self.assertEqual(
            DEFAULT_ENGINE_STAB_WIND_PROFILES.name,
            "step3_engine_stab_wind_near_parallel_repair_manifest.json",
        )

    def test_collection_batch_does_not_route_engine_stab_wind_for_single_fault(self) -> None:
        args = argparse.Namespace(
            profiles="fallback_profiles.json",
            sensor_profiles="",
            sensor_control_degradation_profiles="",
            loc_invalid_profiles="",
            clean_ils_reference_profiles="",
            clean_vertical_balance_profiles="",
            weather_final_axis_profiles="",
            engine_stab_wind_profiles=str(DEFAULT_ENGINE_STAB_WIND_PROFILES),
            stabilizer_bias_profiles=str(DEFAULT_STABILIZER_BIAS_PROFILES),
            disable_sensor_profile_routing=False,
            disable_clean_ils_reference_profile_routing=False,
            disable_clean_vertical_balance_profile_routing=False,
            disable_weather_final_axis_profile_routing=False,
            disable_engine_stab_wind_profile_routing=False,
            disable_stabilizer_bias_profile_routing=False,
            disable_large_offset_profile_routing=False,
        )
        scenario = {
            "name": "engine_asymmetry_only_test",
            "faults": {"enabled": ["engine_asymmetry"]},
        }

        self.assertFalse(_uses_engine_stab_wind_profiles(args, [scenario]))
        self.assertEqual(_effective_profiles_path(args, [scenario]), Path("fallback_profiles.json"))

    def test_collection_batch_routes_gear_misconfig_to_v90_candidate_bank(self) -> None:
        args = argparse.Namespace(
            profiles="fallback_profiles.json",
            gear_wind_profiles=str(DEFAULT_GEAR_WIND_PROFILES),
            gear_wind_max_lateral_offset_nm=0.25,
            disable_gear_wind_profile_routing=False,
        )
        scenario = {
            "name": "gear_wind_candidate_test",
            "faults": {"enabled": ["gear_misconfig"]},
            "weather": {"wind_speed_kt": 12.0},
        }

        self.assertTrue(_uses_gear_wind_profiles(args, [scenario]))
        self.assertEqual(_effective_profiles_path(args, [scenario]), DEFAULT_GEAR_WIND_PROFILES)
        self.assertEqual(DEFAULT_GEAR_WIND_PROFILES.name, "gear_v90_cap50_candidate_manifest.json")

    def test_gear_candidate_bank_suppresses_generic_large_offset_routing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            profiles = root / "profiles.json"
            scenarios.write_text(
                json.dumps([{"name": "gear_in_envelope", "lateral_offset_nm": 0.1, "faults": {"enabled": ["gear_misconfig"]}}]),
                encoding="utf-8",
            )
            profiles.write_text(json.dumps({"profiles": [{"name": "baseline", "config": "base.json"}]}), encoding="utf-8")
            args = argparse.Namespace(
                scenarios=str(scenarios), profiles=str(profiles), shadow_model="", start=0, limit=1,
                replicates=3, min_accepted_replicas=0, screening_replicates=1, max_seconds=1.0,
                first_telemetry_timeout_s=1.0, health_check_after_s=60.0, health_check_max_abs_hdef=1.2,
                health_check_max_abs_gerr_m=85.0, health_check_min_ias_mps=58.0,
                health_check_max_ias_mps=92.0, health_check_max_abs_vs_mps=14.0,
                midcourse_reject_after_s=120.0,
                post_spawn_precheck=False, early_reject=False, dry_run=True,
                disable_large_offset_profile_routing=False,
                gear_wind_profiles=str(DEFAULT_GEAR_WIND_PROFILES),
                gear_wind_max_lateral_offset_nm=0.25,
                disable_gear_wind_profile_routing=False,
            )

            command = build_sweep_command(args, root / "out")
            self.assertEqual(command[command.index("--profiles") + 1], str(DEFAULT_GEAR_WIND_PROFILES))
            self.assertIn("--disable-large-offset-profile-routing", command)
            self.assertEqual(command[command.index("--midcourse-reject-min-gerr-m") + 1], "-30.0")
            self.assertEqual(command[command.index("--midcourse-reject-max-abs-vs-mps") + 1], "7.0")

    def test_gear_candidate_bank_tightens_only_its_midcourse_quality_gate(self) -> None:
        args = argparse.Namespace(
            gear_wind_profiles=str(DEFAULT_GEAR_WIND_PROFILES),
            gear_wind_max_lateral_offset_nm=0.25,
            disable_gear_wind_profile_routing=False,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
        )
        gear = {"lateral_offset_nm": 0.1, "faults": {"enabled": ["gear_misconfig"]}}
        non_gear = {"lateral_offset_nm": 0.1, "faults": {"enabled": []}}

        self.assertEqual(_effective_midcourse_reject_policy(args, [gear])["min_gerr_m"], -30.0)
        self.assertEqual(_effective_midcourse_reject_policy(args, [gear])["max_abs_vs_mps"], 7.0)
        self.assertEqual(_effective_midcourse_reject_policy(args, [gear])["max_distance_m"], 9500.0)
        self.assertEqual(_effective_midcourse_reject_policy(args, [non_gear])["min_gerr_m"], 0.0)
        policy = _effective_post_spawn_policy(args, [gear])
        self.assertEqual(policy["max_ias_error_kt"], 12.0)
        self.assertEqual(policy["tail_max_ias_error_kt"], 8.0)
        self.assertEqual(policy["tail_max_abs_vs_mps"], 4.5)
        self.assertEqual(_effective_post_spawn_policy(args, [non_gear])["tail_max_abs_vs_mps"], 0.0)

    def test_collection_batch_does_not_route_v90_outside_lateral_envelope(self) -> None:
        args = argparse.Namespace(
            profiles="fallback_profiles.json",
            gear_wind_profiles=str(DEFAULT_GEAR_WIND_PROFILES),
            gear_wind_max_lateral_offset_nm=0.25,
            disable_gear_wind_profile_routing=False,
        )
        scenario = {
            "name": "gear_outside_v90_envelope",
            "lateral_offset_nm": 0.8,
            "faults": {"enabled": ["gear_misconfig"]},
        }

        self.assertFalse(_uses_gear_wind_profiles(args, [scenario]))
        self.assertEqual(_effective_profiles_path(args, [scenario]), Path("fallback_profiles.json"))

    def test_collection_batch_does_not_route_v90_without_gear_fault(self) -> None:
        args = argparse.Namespace(
            profiles="fallback_profiles.json",
            gear_wind_profiles=str(DEFAULT_GEAR_WIND_PROFILES),
            gear_wind_max_lateral_offset_nm=0.25,
            disable_gear_wind_profile_routing=False,
        )

        self.assertFalse(_uses_gear_wind_profiles(args, [{"name": "wind_only", "faults": {"enabled": []}}]))
        self.assertEqual(_effective_profiles_path(args, [{"name": "wind_only", "faults": {"enabled": []}}]), Path("fallback_profiles.json"))

    def test_collection_batch_requires_strict_tz_unless_explicitly_diagnostic(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / "scenarios.json"
            profiles = root / "profiles.json"
            scenarios.write_text(json.dumps([{"name": "clean"}]), encoding="utf-8")
            profiles.write_text(json.dumps({"profiles": [{"name": "baseline", "config": "base.json"}]}), encoding="utf-8")
            args = argparse.Namespace(
                scenarios=str(scenarios), profiles=str(profiles), shadow_model="", start=0, limit=1,
                replicates=3, min_accepted_replicas=0, screening_replicates=1, max_seconds=1.0,
                first_telemetry_timeout_s=1.0, health_check_after_s=60.0, health_check_max_abs_hdef=1.2,
                health_check_max_abs_gerr_m=85.0, health_check_min_ias_mps=58.0,
                health_check_max_ias_mps=92.0, health_check_max_abs_vs_mps=14.0,
                post_spawn_precheck=False, early_reject=False, dry_run=True,
                disable_large_offset_profile_routing=False,
            )

            command = build_sweep_command(args, root / "out")
            self.assertIn("--require-strict-tz", command)
            args.allow_non_strict_tz = True
            self.assertNotIn("--require-strict-tz", build_sweep_command(args, root / "out_diagnostic"))

    def test_collection_batch_routes_isolated_stabilizer_bias_profiles(self) -> None:
        args = argparse.Namespace(
            profiles="fallback_profiles.json",
            sensor_profiles="",
            sensor_control_degradation_profiles="",
            loc_invalid_profiles="",
            clean_ils_reference_profiles="",
            clean_vertical_balance_profiles="",
            weather_final_axis_profiles="",
            engine_stab_wind_profiles=str(DEFAULT_ENGINE_STAB_WIND_PROFILES),
            stabilizer_bias_profiles=str(DEFAULT_STABILIZER_BIAS_PROFILES),
            disable_sensor_profile_routing=False,
            disable_clean_ils_reference_profile_routing=False,
            disable_clean_vertical_balance_profile_routing=False,
            disable_weather_final_axis_profile_routing=False,
            disable_engine_stab_wind_profile_routing=False,
            disable_stabilizer_bias_profile_routing=False,
            disable_large_offset_profile_routing=False,
        )
        scenario = {"name": "stabilizer_bias_only_test", "faults": {"enabled": ["stabilizer_bias"]}}

        self.assertTrue(_uses_stabilizer_bias_profiles(args, [scenario]))
        self.assertEqual(_effective_profiles_path(args, [scenario]), DEFAULT_STABILIZER_BIAS_PROFILES)
        self.assertEqual(DEFAULT_STABILIZER_BIAS_PROFILES.name, "step3_stabilizer_bias_manifest.json")

    def test_profile_spawn_and_reference_altitude(self) -> None:
        profile = ApproachProfile()
        lat, lon, alt_m = profile.spawn_position(12.0, 1.5)
        self.assertTrue(math.isfinite(lat))
        self.assertTrue(math.isfinite(lon))
        expected = profile.reference_altitude_m(12.0 * 1852.0)
        self.assertAlmostEqual(alt_m, expected, delta=1.0)

    def test_vapp_estimator_interpolates_and_falls_back(self) -> None:
        estimator = VappEstimator()
        self.assertAlmostEqual(estimator.estimate_kt(None), 140.0)
        self.assertGreater(estimator.estimate_kt(190000.0), estimator.estimate_kt(150000.0))

    def test_controller_progresses_from_intercept(self) -> None:
        controller = BaselineApproachController()
        command, reference = controller.update(make_state())
        self.assertEqual(reference.phase, "INTERCEPT")
        self.assertTrue(command.valid)
        state2 = make_state(
            sim_time_s=2.0,
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.2,
            heading_error_deg=2.0,
            yaw_deg=73.0,
            distance_to_threshold_m=5000.0,
            lateral_deviation_m=50.0,
            flap_config=7,
        )
        _command2, reference2 = controller.update(state2)
        self.assertIn(reference2.phase, {"GS_CAPTURE", "TRACK_TO_THRESHOLD"})

    def test_controller_does_not_descend_before_final_alignment(self) -> None:
        controller = BaselineApproachController()
        state = make_state(
            altitude_m=1300.0,
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.1,
            heading_error_deg=2.0,
            yaw_deg=73.0,
            distance_to_threshold_m=10000.0,
            lateral_deviation_m=500.0,
            vertical_error_m=-40.0,
        )
        command, reference = controller.update(state)
        self.assertIn(reference.phase, {"INTERCEPT", "LOC_CAPTURE"})
        self.assertAlmostEqual(reference.reference_altitude_m, controller.config.intercept_platform_altitude_m)
        self.assertTrue(command.valid)

    def test_legacy_controller_uses_glideslope_vertical_speed_guidance(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=-0.5,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-4.0,
            pitch_deg=1.0,
            q_deg_s=0.2,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")
        nominal_descent = -state.ground_speed_mps * math.tan(math.radians(config.glideslope_nominal_deg))
        target_vs = nominal_descent - config.glideslope_vs_error_gain_mps_per_dot * sim_state.glideslope_deviation_dots
        expected = (
            config.approach_pitch_base_deg
            + config.glideslope_vs_gain * (target_vs - state.vertical_speed_mps)
            - config.pitch_attitude_damping_gain * state.pitch_deg
            - config.pitch_rate_damping_gain * state.q_deg_s
        )
        self.assertAlmostEqual(command.elevator_cmd_g, expected)

    def test_legacy_controller_reduces_vertical_speed_feedback_outside_rate_envelope(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.geometric_glideslope_enabled = False
        config.glideslope_vs_gain = 0.8
        config.glideslope_vs_gain_high_rate_start_mps = 4.0
        config.glideslope_vs_gain_high_rate_full_mps = 7.0
        config.glideslope_vs_gain_high_rate_min_scale = 0.5
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-7.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        nominal_descent = -state.ground_speed_mps * math.tan(math.radians(config.glideslope_nominal_deg))
        expected_gain = 0.4
        expected = config.approach_pitch_base_deg + expected_gain * (nominal_descent - state.vertical_speed_mps)
        self.assertAlmostEqual(controller.last_guidance["glideslope_vs_gain_effective"], expected_gain)
        self.assertAlmostEqual(command.elevator_cmd_g, expected)

    def test_legacy_controller_predicts_only_accelerating_sink_when_approach_lead_enabled(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.geometric_glideslope_enabled = False
        config.approach_vs_lead_enabled = True
        config.approach_vs_lead_time_s = 0.3
        config.approach_vs_lead_max_correction_mps = 0.5
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        first = make_state(
            sim_time_s=1.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-3.0,
        )
        controller.update(simulator_state_from_approach_state(first, ScenarioConfig()))
        second = make_state(
            sim_time_s=2.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=11900.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-4.5,
        )

        command = controller.update(simulator_state_from_approach_state(second, ScenarioConfig()))

        nominal_descent = -second.ground_speed_mps * math.tan(math.radians(config.glideslope_nominal_deg))
        predicted_vs = -5.0
        expected = config.approach_pitch_base_deg + config.glideslope_vs_gain * (nominal_descent - predicted_vs)
        self.assertAlmostEqual(controller.last_guidance["approach_vs_lead_correction_mps"], 0.5)
        self.assertAlmostEqual(controller.last_guidance["approach_vs_predicted_mps"], predicted_vs)
        self.assertAlmostEqual(command.elevator_cmd_g, expected)

    def test_approach_vs_feedback_filter_is_opt_in_and_bypasses_an_oversink(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        controller = TwoPidApproachController(config)

        feedback, filtered, bypass, raw_weight = controller._approach_vs_feedback_measurement(-4.0, -4.0, 1.0)
        self.assertEqual((feedback, filtered, bypass, raw_weight), (-4.0, -4.0, False, 1.0))

        config.approach_vs_feedback_filter_enabled = True
        config.approach_vs_feedback_filter_tau_s = 1.0
        config.approach_vs_feedback_filter_oversink_margin_mps = 0.5
        controller = TwoPidApproachController(config)
        first, first_filtered, first_bypass, first_raw_weight = controller._approach_vs_feedback_measurement(-4.0, -4.0, 1.0)
        recovery, recovery_filtered, recovery_bypass, recovery_raw_weight = controller._approach_vs_feedback_measurement(-2.0, -4.0, 1.0)
        oversink, oversink_filtered, oversink_bypass, oversink_raw_weight = controller._approach_vs_feedback_measurement(-6.0, -4.0, 1.0)

        self.assertEqual((first, first_filtered, first_bypass, first_raw_weight), (-4.0, -4.0, False, 0.0))
        self.assertEqual((recovery, recovery_filtered, recovery_bypass, recovery_raw_weight), (-3.0, -3.0, False, 0.0))
        self.assertEqual((oversink, oversink_filtered, oversink_bypass, oversink_raw_weight), (-6.0, -4.5, True, 1.0))

    def test_approach_vs_feedback_filter_blends_before_full_oversink_bypass(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.approach_vs_feedback_filter_enabled = True
        config.approach_vs_feedback_filter_tau_s = 1.0
        config.approach_vs_feedback_filter_oversink_margin_mps = 0.5
        config.approach_vs_feedback_filter_oversink_blend_width_mps = 1.0
        controller = TwoPidApproachController(config)

        controller._approach_vs_feedback_measurement(-4.0, -4.0, 1.0)
        feedback, filtered, bypass, raw_weight = controller._approach_vs_feedback_measurement(-5.0, -4.0, 1.0)
        severe_feedback, _, severe_bypass, severe_raw_weight = controller._approach_vs_feedback_measurement(-6.0, -4.0, 1.0)

        self.assertAlmostEqual(filtered, -4.5)
        self.assertTrue(bypass)
        self.assertAlmostEqual(raw_weight, 0.5)
        self.assertAlmostEqual(feedback, -4.75)
        self.assertTrue(severe_bypass)
        self.assertAlmostEqual(severe_raw_weight, 1.0)
        self.assertAlmostEqual(severe_feedback, -6.0)

    def test_approach_target_vs_governor_is_opt_in_and_rate_limited(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        controller = TwoPidApproachController(config)

        governed, active = controller._govern_approach_target_vs(-5.0, 1.0)
        self.assertEqual(governed, -5.0)
        self.assertFalse(active)

        config.approach_target_vs_governor_enabled = True
        config.approach_target_vs_rate_limit_mps2 = 0.5
        controller = TwoPidApproachController(config)
        first, first_active = controller._govern_approach_target_vs(-3.0, 1.0)
        second, second_active = controller._govern_approach_target_vs(-5.0, 1.0)
        third, third_active = controller._govern_approach_target_vs(-2.0, 1.0)

        self.assertEqual(first, -3.0)
        self.assertFalse(first_active)
        self.assertEqual(second, -3.5)
        self.assertTrue(second_active)
        self.assertEqual(third, -3.0)
        self.assertTrue(third_active)

    def test_approach_vs_integral_is_opt_in_bounded_and_resets_outside_window(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            distance_to_threshold_m=2_000.0,
            vertical_speed_mps=-3.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        correction, accumulated_error, active = controller._approach_vs_integral_correction(
            simulator_state_from_approach_state(state, ScenarioConfig()),
            -4.0,
            1.0,
        )
        self.assertEqual(correction, 0.0)
        self.assertEqual(accumulated_error, 0.0)
        self.assertFalse(active)

        config.approach_vs_integral_enabled = True
        config.approach_vs_integral_start_distance_m = 3_000.0
        config.approach_vs_integral_stop_distance_m = 800.0
        config.approach_vs_integral_gain_deg_per_m = 0.05
        config.approach_vs_integral_limit_m = 3.0
        config.approach_vs_integral_max_abs_pitch_deg = 0.10
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        simulated = simulator_state_from_approach_state(state, ScenarioConfig())

        correction, accumulated_error, active = controller._approach_vs_integral_correction(
            simulated, -4.0, 1.0
        )
        self.assertTrue(active)
        self.assertAlmostEqual(accumulated_error, -1.0)
        self.assertAlmostEqual(correction, -0.05)

        correction, accumulated_error, active = controller._approach_vs_integral_correction(
            simulated, -4.0, 10.0
        )
        self.assertTrue(active)
        self.assertAlmostEqual(accumulated_error, -3.0)
        self.assertAlmostEqual(correction, -0.10)

        outside_window = make_state(
            distance_to_threshold_m=500.0,
            vertical_speed_mps=-3.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        correction, accumulated_error, active = controller._approach_vs_integral_correction(
            simulator_state_from_approach_state(outside_window, ScenarioConfig()),
            -4.0,
            1.0,
        )
        self.assertFalse(active)
        self.assertEqual(accumulated_error, 0.0)
        self.assertEqual(correction, 0.0)

    def test_legacy_controller_can_deadband_small_glideslope_errors(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.geometric_glideslope_enabled = False
        config.glideslope_error_deadband_dots = 0.1
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.05,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-4.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        controller.update(sim_state)

        nominal_descent = -state.ground_speed_mps * math.tan(math.radians(config.glideslope_nominal_deg))
        self.assertAlmostEqual(controller.last_guidance["glideslope_shaped_error_dots"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["glideslope_vs_error_correction_mps"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["glideslope_target_vs_mps"], nominal_descent)

    def test_legacy_controller_ils_error_filter_is_opt_in_and_causal(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.glideslope_error_filter_enabled = True
        config.glideslope_error_filter_tau_s = 1.0
        controller = TwoPidApproachController(config)
        first = simulator_state_from_approach_state(
            make_state(glideslope_deviation_dots=0.0), ScenarioConfig()
        )
        second = simulator_state_from_approach_state(
            make_state(glideslope_deviation_dots=1.0), ScenarioConfig()
        )

        _correction, _gain, _shaped, filtered_first, active_first = (
            controller._glideslope_vs_error_correction_mps(first, 1.0)
        )
        _correction, _gain, _shaped, filtered_second, active_second = (
            controller._glideslope_vs_error_correction_mps(second, 1.0)
        )

        self.assertTrue(active_first)
        self.assertTrue(active_second)
        self.assertAlmostEqual(filtered_first, 0.0)
        self.assertGreater(filtered_second, 0.6)
        self.assertLess(filtered_second, 0.7)

        config.glideslope_error_filter_enabled = False
        disabled = TwoPidApproachController(config)
        _correction, _gain, _shaped, filtered_disabled, active_disabled = (
            disabled._glideslope_vs_error_correction_mps(second, 1.0)
        )
        self.assertFalse(active_disabled)
        self.assertAlmostEqual(filtered_disabled, 1.0)

    def test_legacy_controller_schedules_glideslope_error_gain_near_threshold(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.geometric_glideslope_enabled = False
        config.glideslope_vs_error_gain_mps_per_dot = 1.4
        config.glideslope_vs_error_gain_near_mps_per_dot = 3.2
        config.glideslope_vs_error_gain_far_distance_m = 9000.0
        config.glideslope_vs_error_gain_near_distance_m = 3000.0
        config.glideslope_vs_error_correction_limit_mps = 2.4

        def active_gain_at(distance_m: float) -> float:
            controller = TwoPidApproachController(config)
            controller.phase = "APPROACH"
            state = make_state(
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.5,
                lateral_deviation_m=0.0,
                heading_error_deg=0.0,
                yaw_deg=75.074,
                distance_to_threshold_m=distance_m,
                ground_speed_mps=80.0,
                vertical_speed_mps=-4.0,
            )
            sim_state = simulator_state_from_approach_state(state, ScenarioConfig())
            controller.update(sim_state)
            return float(controller.last_guidance["glideslope_vs_error_gain_active"])

        self.assertAlmostEqual(active_gain_at(12000.0), 1.4)
        self.assertAlmostEqual(active_gain_at(3000.0), 3.2)

    def test_legacy_controller_can_invert_raw_glideslope_vertical_sign(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.geometric_glideslope_enabled = False
        config.glideslope_vertical_sign = -1.0
        config.glideslope_vs_error_gain_mps_per_dot = 2.0
        config.glideslope_error_deadband_dots = 0.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.5,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-4.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        controller.update(sim_state)

        nominal_descent = -state.ground_speed_mps * math.tan(math.radians(config.glideslope_nominal_deg))
        self.assertAlmostEqual(controller.last_guidance["glideslope_shaped_error_dots"], -0.5)
        self.assertAlmostEqual(controller.last_guidance["glideslope_vs_error_correction_mps"], -1.0)
        self.assertAlmostEqual(controller.last_guidance["glideslope_target_vs_mps"], nominal_descent + 1.0)

    def test_legacy_controller_can_scale_negative_glideslope_error_gain(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        config.geometric_glideslope_enabled = False
        config.glideslope_vertical_sign = -1.0
        config.glideslope_vs_error_gain_mps_per_dot = 2.0
        config.glideslope_vs_error_negative_gain_scale = 2.5
        config.glideslope_error_deadband_dots = 0.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.4,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=80.0,
            vertical_speed_mps=-4.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        controller.update(sim_state)

        self.assertAlmostEqual(controller.last_guidance["glideslope_vs_error_gain_active"], 5.0)
        self.assertAlmostEqual(controller.last_guidance["glideslope_vs_error_correction_mps"], -2.0)

    def test_legacy_controller_can_invert_localizer_lateral_sign_for_wide_intercept(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.localizer_lateral_sign = -1.0
        config.localizer_intercept_deg_per_dot = 10.0
        config.max_intercept_angle_deg = 28.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=-2.5,
            glideslope_deviation_dots=0.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=3400.0,
            distance_to_threshold_m=20000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.last_guidance["localizer_lateral_sign"], -1.0)
        self.assertGreater(controller.last_guidance["lateral_intercept_angle_deg"], 0.0)
        self.assertGreater(controller.last_guidance["lateral_target_heading_deg"], state.runway_heading_deg)
        self.assertGreater(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_uses_geometric_lateral_intercept_when_localizer_saturates(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_hdef_dots = 1.2
        config.geometric_lateral_min_abs_lateral_m = 450.0
        config.geometric_lateral_lookahead_ratio = 0.12
        config.geometric_lateral_lookahead_min_m = 1200.0
        config.geometric_lateral_lookahead_max_m = 4200.0
        config.geometric_lateral_max_correction_deg = 26.0
        config.max_intercept_angle_deg = 28.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=-2.5,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=3400.0,
            distance_to_threshold_m=20000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "geometry")
        self.assertEqual(controller.last_guidance["geometric_lateral_active"], 1.0)
        self.assertLess(controller.last_guidance["geometric_lateral_intercept_angle_deg"], 0.0)
        self.assertLess(controller.last_guidance["lateral_target_heading_deg"], state.runway_heading_deg)
        self.assertLess(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_uses_geometric_lateral_when_localizer_invalid(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_hdef_dots = 1.2
        config.geometric_lateral_min_abs_lateral_m = 450.0
        config.geometric_lateral_lookahead_ratio = 0.12
        config.geometric_lateral_lookahead_min_m = 1200.0
        config.geometric_lateral_lookahead_max_m = 4200.0
        config.geometric_lateral_max_correction_deg = 26.0
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_capture_m = 900.0
        config.large_offset_lateral_lookahead_ratio = 0.18
        config.large_offset_lateral_lookahead_min_m = 1800.0
        config.large_offset_lateral_lookahead_max_m = 5200.0
        config.large_offset_lateral_max_correction_deg = 18.0
        config.max_intercept_angle_deg = 28.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=math.nan,
            yaw_deg=62.0,
            heading_error_deg=-13.0,
            lateral_deviation_m=2400.0,
            distance_to_threshold_m=24000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "large_offset_capture")
        self.assertEqual(controller.last_guidance["geometric_lateral_active"], 1.0)
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))
        self.assertLess(command.aileron_cmd_deg, 0.0)
        self.assertTrue(math.isnan(controller.last_guidance["localizer_intercept_angle_deg"]))

    def test_legacy_controller_holds_runway_heading_when_localizer_invalid_without_geometry(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = False
        config.large_offset_lateral_enabled = False
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=math.nan,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=120.0,
            distance_to_threshold_m=12000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "runway_heading_fallback")
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))
        self.assertGreater(command.aileron_cmd_deg, 0.0)

    def test_final_geometric_bias_is_local_smooth_and_excluded_from_real_error(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json"
        )
        config.geometric_profile_final_altitude_bias_m = 10.0
        config.geometric_profile_final_bias_start_distance_m = 1500.0
        config.geometric_profile_final_bias_full_distance_m = 900.0
        controller = TwoPidApproachController(config)

        self.assertEqual(controller._effective_geometric_profile_bias_m(1500.0), (0.0, 0.0))
        midpoint_bias_m, midpoint_progress = controller._effective_geometric_profile_bias_m(1200.0)
        self.assertAlmostEqual(midpoint_progress, 0.5)
        self.assertAlmostEqual(midpoint_bias_m, 5.0)
        self.assertEqual(controller._effective_geometric_profile_bias_m(900.0), (10.0, 1.0))

        controller.phase = "APPROACH"
        distance_m = 900.0
        baseline_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=baseline_reference_m,
            radio_altitude_m=80.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=75.0,
            indicated_airspeed_mps=75.0,
            vertical_speed_mps=-3.9,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertAlmostEqual(controller.last_guidance["geometric_altitude_error_m"], 10.0)
        self.assertAlmostEqual(controller.last_guidance["real_profile_vs_damper_error_m"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["geometric_profile_bias_m"], 10.0)
        self.assertAlmostEqual(controller.last_guidance["geometric_profile_final_bias_progress"], 1.0)

    def test_geometric_profile_angle_can_be_calibrated_without_changing_ils_target_angle(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json"
        )
        config.geometric_profile_glideslope_deg = 3.1
        controller = TwoPidApproachController(config)
        distance_m = 8000.0
        state = make_state(
            altitude_m=0.0,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=75.0,
            indicated_airspeed_mps=75.0,
        )

        valid, reference_m, _, nominal_descent_mps, _ = controller._geometric_profile(
            simulator_state_from_approach_state(state, ScenarioConfig())
        )

        expected_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + distance_m * math.tan(math.radians(3.1))
        )
        self.assertTrue(valid)
        self.assertAlmostEqual(reference_m, expected_reference_m)
        self.assertAlmostEqual(
            nominal_descent_mps,
            -75.0 * math.tan(math.radians(config.glideslope_nominal_deg)),
        )

    def test_legacy_controller_arms_approach_from_geometric_lateral_when_localizer_invalid(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = True
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_release_m = 160.0
        config.intercept_heading_arm_deg = 8.0
        config.intercept_geometric_glideslope_arm_m = 35.0
        config.max_roll_command_rate_deg_s = 999.0
        distance_m = 3200.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=math.nan,
            glideslope_deviation_dots=math.nan,
            altitude_m=reference_altitude_m,
            yaw_deg=74.0,
            heading_error_deg=-1.0,
            lateral_deviation_m=60.0,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=76.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["phase_gate_geometric_lateral_captured"], 1.0)
        self.assertEqual(controller.last_guidance["phase_gate_localizer_signal_valid"], 0.0)
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_can_hold_intercept_altitude_before_lateral_capture(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_lateral_arm_m = 150.0
        config.intercept_altitude_m = 1400.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            altitude_m=1550.0,
            yaw_deg=75.0,
            heading_error_deg=0.0,
            lateral_deviation_m=600.0,
            distance_to_threshold_m=24000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_altitude_hold")
        self.assertEqual(controller.last_guidance["intercept_altitude_error_m"], -150.0)

    def test_system_id_altitude_hold_is_explicit_diagnostic_opt_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.intercept_altitude_m = 1400.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.2
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = math.inf
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        state = make_state(
            sim_time_s=10.0,
            altitude_m=1400.0,
            vertical_speed_mps=0.0,
            q_deg_s=0.0,
            distance_to_threshold_m=8000.0,
            indicated_airspeed_mps=75.0,
            ground_speed_mps=75.0,
            lateral_deviation_m=500.0,
            heading_error_deg=10.0,
        )

        blocked = TwoPidApproachController(config)
        blocked.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        blocked.update(simulator_state_from_approach_state(replace(state, sim_time_s=10.1), ScenarioConfig()))
        self.assertEqual(blocked.phase, "INTERCEPT")
        self.assertEqual(blocked.last_guidance["vertical_guidance_mode"], "intercept_altitude_hold")
        self.assertEqual(blocked.last_guidance["system_id_pitch_pulse_reason"], "vertical_guidance")

        config.system_id_pitch_pulse_allow_intercept_altitude_hold = True
        enabled = TwoPidApproachController(config)
        enabled.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        enabled.update(simulator_state_from_approach_state(replace(state, sim_time_s=10.1), ScenarioConfig()))
        self.assertEqual(enabled.phase, "INTERCEPT")
        self.assertEqual(enabled.last_guidance["vertical_guidance_mode"], "intercept_altitude_hold")
        self.assertEqual(enabled.last_guidance["system_id_pitch_pulse_reason"], "active")
        self.assertEqual(enabled.last_guidance["system_id_pitch_pulse_active"], 1.0)

    def test_system_id_attitude_hold_is_explicit_diagnostic_opt_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_amplitude_deg = 0.2
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        state = make_state(
            sim_time_s=10.0,
            altitude_m=config.intercept_altitude_m - 100.0,
            pitch_deg=1.25,
            vertical_speed_mps=-0.4,
            q_deg_s=0.0,
            distance_to_threshold_m=8000.0,
            indicated_airspeed_mps=75.0,
            ground_speed_mps=75.0,
            lateral_deviation_m=500.0,
            heading_error_deg=10.0,
        )
        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        controller.update(simulator_state_from_approach_state(replace(state, sim_time_s=10.1), ScenarioConfig()))
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(
            controller.last_guidance["vertical_guidance_mode"],
            "intercept_system_id_attitude_hold",
        )
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_reason"], "active")

    def test_system_id_direct_yoke_pulse_bypasses_pitch_target_inner_loop(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        config.system_id_direct_yoke_pulse_enabled = True
        config.system_id_direct_yoke_pulse_amplitude_ratio = 0.02
        config.system_id_direct_yoke_pulse_max_abs_ratio = 0.05
        controller = TwoPidApproachController(config)
        approach_state = make_state(
            sim_time_s=10.0,
            altitude_m=config.intercept_altitude_m - 100.0,
            pitch_deg=1.25,
            vertical_speed_mps=-0.4,
            q_deg_s=0.0,
            distance_to_threshold_m=8000.0,
            indicated_airspeed_mps=75.0,
            ground_speed_mps=75.0,
            lateral_deviation_m=500.0,
            heading_error_deg=10.0,
        )
        state = replace(
            simulator_state_from_approach_state(approach_state, ScenarioConfig()),
            yoke_pitch_ratio=0.03,
        )

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertEqual(command.control_mode, 5)
        self.assertAlmostEqual(command.elevator_cmd_g, 0.05)
        self.assertEqual(controller.last_guidance["system_id_direct_yoke_pulse_applied"], 1.0)
        self.assertEqual(controller.last_guidance["system_id_direct_yoke_base_held"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["system_id_direct_yoke_target_ratio"], 0.05)

    def test_system_id_direct_yoke_zero_control_requires_explicit_opt_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        config.system_id_direct_yoke_pulse_enabled = True
        config.system_id_direct_yoke_pulse_amplitude_ratio = 0.0
        config.system_id_direct_yoke_pulse_max_abs_ratio = 0.05
        config.system_id_direct_yoke_zero_control_enabled = True
        controller = TwoPidApproachController(config)
        approach_state = make_state(
            sim_time_s=10.0,
            altitude_m=config.intercept_altitude_m - 100.0,
            pitch_deg=1.25,
            vertical_speed_mps=-0.4,
            q_deg_s=0.0,
            distance_to_threshold_m=8000.0,
            indicated_airspeed_mps=75.0,
            ground_speed_mps=75.0,
            lateral_deviation_m=500.0,
            heading_error_deg=10.0,
        )
        state = replace(
            simulator_state_from_approach_state(approach_state, ScenarioConfig()),
            yoke_pitch_ratio=0.03,
        )

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertEqual(command.control_mode, 5)
        self.assertAlmostEqual(command.elevator_cmd_g, 0.03)
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 1.0)
        self.assertEqual(controller.last_guidance["system_id_direct_yoke_pulse_applied"], 1.0)

    def test_system_id_pitch_zero_control_requires_explicit_opt_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_amplitude_deg = 0.0
        config.system_id_pitch_zero_control_enabled = True
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        controller = TwoPidApproachController(config)
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=10.0,
                altitude_m=config.intercept_altitude_m - 100.0,
                pitch_deg=1.25,
                vertical_speed_mps=-0.4,
                q_deg_s=0.0,
                distance_to_threshold_m=8000.0,
                indicated_airspeed_mps=75.0,
                ground_speed_mps=75.0,
                lateral_deviation_m=500.0,
                heading_error_deg=10.0,
            ),
            ScenarioConfig(),
        )

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertEqual(command.control_mode, 1)
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 1.0)
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_delta_deg"], 0.0)
        self.assertEqual(controller.last_guidance["system_id_direct_yoke_pulse_applied"], 0.0)

    def test_system_id_energy_hold_is_limited_to_an_active_pulse(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_amplitude_deg = 0.2
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        config.altitude_priority_error_m = 1_000.0
        config.system_id_energy_hold_enabled = True
        config.system_id_energy_hold_throttle_norm = 0.21
        controller = TwoPidApproachController(config)
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=10.0,
                altitude_m=config.intercept_altitude_m - 100.0,
                pitch_deg=1.25,
                vertical_speed_mps=-0.4,
                q_deg_s=0.0,
                distance_to_threshold_m=8000.0,
                indicated_airspeed_mps=75.0,
                ground_speed_mps=75.0,
                lateral_deviation_m=500.0,
                heading_error_deg=10.0,
            ),
            ScenarioConfig(),
        )

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertAlmostEqual(command.throttle_left_norm, 0.21)
        self.assertAlmostEqual(command.throttle_right_norm, 0.21)
        self.assertEqual(controller.last_guidance["system_id_energy_hold_requested"], 1.0)
        self.assertEqual(controller.last_guidance["system_id_energy_hold_delivered"], 1.0)

    def test_system_id_energy_hold_can_explicitly_cover_a_held_measurement_window(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_amplitude_deg = 0.2
        config.system_id_pitch_pulse_duration_s = 0.5
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_hold_base_demand_enabled = True
        config.system_id_pitch_pulse_hold_pre_s = 0.5
        config.system_id_pitch_pulse_hold_post_s = 0.5
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        config.altitude_priority_error_m = 1_000.0
        config.system_id_energy_hold_enabled = True
        config.system_id_energy_hold_throttle_norm = 0.21
        config.system_id_energy_hold_include_pulse_hold_window = True
        controller = TwoPidApproachController(config)
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=10.0,
                altitude_m=config.intercept_altitude_m - 100.0,
                pitch_deg=1.25,
                vertical_speed_mps=-0.4,
                q_deg_s=0.0,
                distance_to_threshold_m=8000.0,
                indicated_airspeed_mps=75.0,
                ground_speed_mps=75.0,
                lateral_deviation_m=500.0,
                heading_error_deg=10.0,
            ),
            ScenarioConfig(),
        )

        controller.update(state)
        command = controller.update(replace(state, sim_time_s=10.1))

        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_experiment_stage"], "prehold")
        self.assertEqual(controller.last_guidance["system_id_energy_hold_window_active"], 1.0)
        self.assertAlmostEqual(command.throttle_left_norm, 0.21)
        self.assertEqual(controller.last_guidance["system_id_energy_hold_requested"], 1.0)
        self.assertEqual(controller.last_guidance["system_id_energy_hold_delivered"], 1.0)

    def test_system_id_energy_hold_can_record_only_an_exact_altitude_priority_minimum(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_follow_geometric_glideslope = False
        config.intercept_max_distance_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_allow_intercept_attitude_hold = True
        config.system_id_pitch_pulse_amplitude_deg = 0.2
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 1.0
        config.system_id_pitch_pulse_min_ias_mps = 60.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 7000.0
        config.system_id_pitch_pulse_max_distance_m = 9000.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = math.inf
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.03
        config.altitude_priority_error_m = 50.0
        config.altitude_priority_min_throttle = 0.25
        config.system_id_energy_hold_enabled = True
        config.system_id_energy_hold_throttle_norm = 0.25
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=10.0,
                altitude_m=config.intercept_altitude_m - 100.0,
                pitch_deg=1.25,
                vertical_speed_mps=-0.4,
                q_deg_s=0.0,
                distance_to_threshold_m=8000.0,
                indicated_airspeed_mps=75.0,
                ground_speed_mps=75.0,
                lateral_deviation_m=500.0,
                heading_error_deg=10.0,
            ),
            ScenarioConfig(),
        )

        protected = TwoPidApproachController(config)
        protected.update(state)
        protected.update(replace(state, sim_time_s=10.1))
        self.assertEqual(protected.last_guidance["system_id_energy_hold_requested"], 0.0)
        self.assertEqual(protected.last_guidance["system_id_energy_hold_reason"], "altitude_priority")

        config.system_id_energy_hold_allow_altitude_priority_match = True
        compatible = TwoPidApproachController(config)
        compatible.update(state)
        command = compatible.update(replace(state, sim_time_s=10.1))
        self.assertAlmostEqual(command.throttle_left_norm, 0.25)
        self.assertAlmostEqual(command.throttle_right_norm, 0.25)
        self.assertEqual(compatible.last_guidance["system_id_energy_hold_requested"], 1.0)
        self.assertEqual(compatible.last_guidance["system_id_energy_hold_delivered"], 1.0)
        self.assertEqual(
            compatible.last_guidance["system_id_energy_hold_reason"],
            "requested_altitude_priority_match",
        )
        self.assertEqual(
            compatible.last_guidance["system_id_energy_hold_altitude_priority_compatible"],
            1.0,
        )

    def test_system_id_energy_hold_waives_only_a_bounded_centered_ils_geometry_conflict(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.system_id_energy_hold_allow_ils_centered_geometry_conflict = True
        config.system_id_energy_hold_max_abs_geometric_conflict_m = 21.0
        config.system_id_pitch_pulse_max_abs_glideslope_dots = 0.10
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        centred_state = simulator_state_from_approach_state(
            make_state(glideslope_deviation_dots=0.05),
            ScenarioConfig(),
        )

        self.assertTrue(
            controller._system_id_energy_hold_may_waive_geometry_guard(
                centred_state,
                -16.0,
                diagnostic_window_active=True,
                energy_hold_requested=True,
            )
        )
        self.assertFalse(
            controller._system_id_energy_hold_may_waive_geometry_guard(
                centred_state,
                -16.0,
                diagnostic_window_active=False,
                energy_hold_requested=True,
            )
        )
        self.assertFalse(
            controller._system_id_energy_hold_may_waive_geometry_guard(
                replace(centred_state, glideslope_deviation_dots=0.11),
                -16.0,
                diagnostic_window_active=True,
                energy_hold_requested=True,
            )
        )
        self.assertFalse(
            controller._system_id_energy_hold_may_waive_geometry_guard(
                centred_state,
                -21.1,
                diagnostic_window_active=True,
                energy_hold_requested=True,
            )
        )

    def test_target_heading_gate_holds_approach_until_track_is_converged(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_lateral_arm_m = 100.0
        config.intercept_target_heading_arm_deg = 1.0
        config.intercept_geometric_glideslope_arm_m = 35.0
        config.max_roll_command_rate_deg_s = 999.0
        distance_m = 3200.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        controller = TwoPidApproachController(config)
        state = make_state(
            altitude_m=reference_altitude_m,
            radio_altitude_m=80.0,
            yaw_deg=74.0,
            heading_error_deg=-1.0,
            lateral_deviation_m=20.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=76.0,
        )

        controller._last_lateral_target_heading_error_deg = 2.0
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["phase_gate_target_heading_captured"], 0.0)

        controller._last_lateral_target_heading_error_deg = 0.5
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["phase_gate_target_heading_captured"], 1.0)

    def test_physical_lateral_gate_holds_radio_localizer_capture_until_axis_is_near(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_lateral_arm_m = 100.0
        config.intercept_geometric_glideslope_arm_m = 35.0
        config.max_roll_command_rate_deg_s = 999.0
        distance_m = 3200.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        controller = TwoPidApproachController(config)

        far_state = make_state(
            altitude_m=reference_altitude_m,
            radio_altitude_m=80.0,
            yaw_deg=75.0,
            heading_error_deg=0.0,
            lateral_deviation_m=300.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=76.0,
        )
        controller.update(simulator_state_from_approach_state(far_state, ScenarioConfig()))
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["phase_gate_physical_lateral_captured"], 0.0)

        near_state = replace(far_state, lateral_deviation_m=80.0)
        controller.update(simulator_state_from_approach_state(near_state, ScenarioConfig()))
        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["phase_gate_physical_lateral_captured"], 1.0)

    def test_intercept_geometric_glideslope_clamps_target_vertical_speed(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.max_glideslope_descent_mps = 2.0
        config.max_glideslope_climb_mps = 0.5
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            altitude_m=reference_altitude_m + 500.0,
            vertical_speed_mps=-1.0,
            yaw_deg=75.0,
            heading_error_deg=-8.0,
            lateral_deviation_m=1_000.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=-2.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_geometric_glideslope")
        self.assertEqual(controller.last_guidance["geometric_target_vs_mps"], -2.0)

    def test_intercept_geometric_high_path_error_limit_only_shapes_position_term(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            altitude_m=reference_altitude_m + 500.0,
            vertical_speed_mps=-5.0,
            yaw_deg=75.0,
            heading_error_deg=-8.0,
            lateral_deviation_m=1_000.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=-2.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        frozen = TwoPidApproachController(config)
        frozen.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        self.assertTrue(math.isinf(config.intercept_geometric_high_path_error_limit_m))
        self.assertEqual(
            frozen.last_guidance["intercept_geometric_high_path_error_limited"],
            0.0,
        )
        self.assertAlmostEqual(
            frozen.last_guidance["intercept_geometric_pitch_altitude_error_m"],
            frozen.last_guidance["intercept_geometric_vs_governor_altitude_error_m"],
        )

        limited_config = replace(config, intercept_geometric_high_path_error_limit_m=20.0)
        limited = TwoPidApproachController(limited_config)
        limited.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        guidance = limited.last_guidance
        self.assertEqual(limited.phase, "INTERCEPT")
        self.assertEqual(guidance["vertical_guidance_mode"], "intercept_geometric_glideslope")
        self.assertEqual(guidance["intercept_geometric_high_path_error_limited"], 1.0)
        self.assertEqual(guidance["intercept_geometric_pitch_altitude_error_m"], -20.0)
        self.assertLess(
            guidance["intercept_geometric_vs_governor_altitude_error_m"],
            -20.0,
        )
        self.assertLess(guidance["pitch_raw_cmd_deg"], 0.0)
        self.assertGreater(
            guidance["pitch_raw_cmd_deg"], frozen.last_guidance["pitch_raw_cmd_deg"] + 5.0,
        )

    def test_intercept_geometric_oversink_guard_is_opt_in_and_bounded(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.intercept_geometric_oversink_guard_enabled = True
        config.intercept_geometric_oversink_guard_margin_mps = 0.75
        config.intercept_geometric_oversink_guard_gain_deg_per_mps = 1.0
        config.intercept_geometric_oversink_guard_max_pitch_deg = 2.0
        config.intercept_geometric_oversink_guard_pitch_rate_damping_gain = 0.0
        config.intercept_geometric_oversink_guard_max_descent_mps = 5.0
        config.intercept_geometric_oversink_guard_pitch_rate_deg_s = 2.0
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            altitude_m=reference_altitude_m + 500.0,
            vertical_speed_mps=-8.0,
            yaw_deg=75.0,
            heading_error_deg=-8.0,
            lateral_deviation_m=1_000.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=-2.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller = TwoPidApproachController(config)
        command = controller.update(
            simulator_state_from_approach_state(state, ScenarioConfig())
        )

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(
            controller.last_guidance["intercept_geometric_oversink_guard_active"],
            1.0,
        )
        self.assertGreater(controller.last_guidance["intercept_geometric_oversink_guard_excess_mps"], 0.0)
        expected_floor_deg = min(
            2.0,
            -5.0 - state.vertical_speed_mps - 0.75,
        )
        self.assertAlmostEqual(
            controller.last_guidance["intercept_geometric_oversink_guard_pitch_floor_deg"],
            expected_floor_deg,
        )
        self.assertAlmostEqual(controller.last_guidance["pitch_raw_cmd_deg"], expected_floor_deg)
        self.assertEqual(
            controller.last_guidance["intercept_geometric_oversink_guard_reference_vs_mps"],
            -5.0,
        )
        self.assertGreater(command.elevator_cmd_g, 0.0)

    def test_intercept_geometric_oversink_guard_is_disabled_in_frozen_default(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        self.assertFalse(config.intercept_geometric_oversink_guard_enabled)

    def test_intercept_geometric_vs_governor_is_opt_in_rate_bounded_and_pre_pid(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.intercept_geometric_vs_governor_enabled = True
        config.intercept_geometric_vs_governor_max_descent_mps = 5.0
        config.intercept_geometric_vs_governor_descent_rate_mps2 = 0.5
        config.intercept_geometric_vs_governor_oversink_error_scale_mps = 1.0
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            altitude_m=reference_altitude_m + 500.0,
            vertical_speed_mps=-5.0,
            yaw_deg=75.0,
            heading_error_deg=-8.0,
            lateral_deviation_m=1_000.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=-2.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        guidance = controller.last_guidance
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertTrue(guidance["intercept_geometric_vs_governor_active"])
        self.assertLess(guidance["intercept_geometric_vs_governor_requested_vs_mps"], -5.0)
        self.assertEqual(guidance["geometric_target_vs_mps"], -5.0)
        self.assertEqual(guidance["geometric_vs_error_mps"], 0.0)
        governed_error, scale, oversink = controller._govern_intercept_geometric_altitude_error(
            -40.0,
            -5.0,
            -6.0,
        )
        self.assertEqual(governed_error, 0.0)
        self.assertEqual(scale, 0.0)
        self.assertEqual(oversink, 1.0)
        controller._govern_intercept_geometric_target_vs(-4.0, 1.0)
        governed, active, rate_limited = controller._govern_intercept_geometric_target_vs(-5.0, 1.0)
        self.assertTrue(active)
        self.assertTrue(rate_limited)
        self.assertEqual(governed, -4.5)

    def test_intercept_geometric_vs_governor_is_disabled_in_frozen_default(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        controller = TwoPidApproachController(config)

        governed, active, rate_limited = controller._govern_intercept_geometric_target_vs(-6.3, 1.0)

        self.assertFalse(config.intercept_geometric_vs_governor_enabled)
        self.assertEqual(governed, -6.3)
        self.assertFalse(active)
        self.assertFalse(rate_limited)

    def test_system_id_pitch_pulse_is_disabled_in_frozen_default(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)
        controller.update(
            simulator_state_from_approach_state(
                make_state(
                    altitude_m=reference_altitude_m,
                    distance_to_threshold_m=distance_m,
                    vertical_speed_mps=-3.0,
                    yaw_deg=75.0,
                    heading_error_deg=-8.0,
                    lateral_deviation_m=1_000.0,
                    localizer_deviation_dots=-2.0,
                    glideslope_deviation_dots=0.0,
                    ground_speed_mps=80.0,
                    indicated_airspeed_mps=80.0,
                ),
                ScenarioConfig(),
            )
        )

        self.assertFalse(config.system_id_pitch_pulse_enabled)
        self.assertFalse(config.system_id_pitch_pulse_allow_approach)
        self.assertFalse(config.system_id_pitch_pulse_hold_base_demand_enabled)
        self.assertTrue(math.isinf(config.system_id_pitch_pulse_max_abs_geometric_error_m))
        self.assertTrue(math.isinf(config.system_id_pitch_pulse_max_abs_glideslope_dots))
        self.assertTrue(
            math.isinf(
                config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg
            )
        )
        self.assertFalse(config.system_id_pitch_pulse_require_quasi_stationary)
        self.assertTrue(math.isinf(config.system_id_pitch_pulse_max_abs_target_vs_error_mps))
        self.assertTrue(math.isinf(config.system_id_pitch_pulse_max_abs_vs_accel_mps2))
        self.assertTrue(math.isinf(config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s))
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 0.0)
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_reason"], "disabled")

    def test_system_id_pitch_pulse_requires_stable_dwell_and_stays_in_command_limits(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.5
        config.system_id_pitch_pulse_duration_s = 0.15
        config.system_id_pitch_pulse_required_stable_s = 0.10
        config.system_id_pitch_pulse_max_abs_vs_mps = 4.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)
        commands = []
        for index in range(8):
            commands.append(
                controller.update(
                    simulator_state_from_approach_state(
                        make_state(
                            sim_time_s=1.0 + index * 0.05,
                            altitude_m=reference_altitude_m,
                            distance_to_threshold_m=distance_m,
                            vertical_speed_mps=-3.0,
                            yaw_deg=75.0,
                            heading_error_deg=-8.0,
                            lateral_deviation_m=1_000.0,
                            localizer_deviation_dots=-2.0,
                            glideslope_deviation_dots=0.0,
                            ground_speed_mps=80.0,
                            indicated_airspeed_mps=80.0,
                        ),
                        ScenarioConfig(),
                    )
                )
            )
            if controller.last_guidance["system_id_pitch_pulse_active"]:
                break

        guidance = controller.last_guidance
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(guidance["system_id_pitch_pulse_active"], 1.0)
        self.assertEqual(guidance["system_id_pitch_pulse_reason"], "active")
        self.assertAlmostEqual(guidance["system_id_pitch_pulse_delta_deg"], 0.5)
        self.assertAlmostEqual(
            commands[-1].elevator_cmd_g - guidance["pitch_pre_system_id_cmd_deg"],
            0.5,
        )
        self.assertLessEqual(abs(commands[-1].elevator_cmd_g), config.max_pitch_command_deg)

    def test_system_id_pitch_pulse_can_require_ils_centre(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 4.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_glideslope_dots = 0.10
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)
        blocked_state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m,
            distance_to_threshold_m=distance_m,
            vertical_speed_mps=-3.0,
            yaw_deg=75.0,
            heading_error_deg=-8.0,
            lateral_deviation_m=1_000.0,
            localizer_deviation_dots=-2.0,
            glideslope_deviation_dots=0.30,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(blocked_state, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_reason"], "glideslope_error")

        centred_state = replace(
            blocked_state,
            sim_time_s=1.1,
            glideslope_deviation_dots=0.0,
        )
        controller.update(simulator_state_from_approach_state(centred_state, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_reason"], "active")
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 1.0)

    def test_system_id_pitch_pulse_holds_the_pre_pulse_base_demand(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.5
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 4.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_hold_base_demand_enabled = True
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 100.0
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)

        first_command = controller.update(
            simulator_state_from_approach_state(
                make_state(
                    sim_time_s=1.0,
                    altitude_m=reference_altitude_m,
                    distance_to_threshold_m=distance_m,
                    vertical_speed_mps=-3.0,
                    yaw_deg=75.0,
                    heading_error_deg=-8.0,
                    lateral_deviation_m=1_000.0,
                    localizer_deviation_dots=-2.0,
                    glideslope_deviation_dots=0.0,
                    ground_speed_mps=80.0,
                    indicated_airspeed_mps=80.0,
                ),
                ScenarioConfig(),
            )
        )
        first_base = controller.last_guidance["pitch_pre_system_id_cmd_deg"]
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 1.0)
        self.assertAlmostEqual(first_command.elevator_cmd_g, first_base + 0.5)

        second_command = controller.update(
            simulator_state_from_approach_state(
                make_state(
                    sim_time_s=1.05,
                    altitude_m=reference_altitude_m + 50.0,
                    distance_to_threshold_m=distance_m,
                    vertical_speed_mps=-3.0,
                    yaw_deg=75.0,
                    heading_error_deg=-8.0,
                    lateral_deviation_m=1_000.0,
                    localizer_deviation_dots=-2.0,
                    glideslope_deviation_dots=0.0,
                    ground_speed_mps=80.0,
                    indicated_airspeed_mps=80.0,
                ),
                ScenarioConfig(),
            )
        )

        guidance = controller.last_guidance
        self.assertEqual(guidance["system_id_pitch_pulse_active"], 1.0)
        self.assertEqual(guidance["system_id_pitch_pulse_base_demand_held"], 1.0)
        self.assertAlmostEqual(guidance["system_id_pitch_pulse_base_command_deg"], first_base)
        self.assertNotAlmostEqual(guidance["pitch_pre_system_id_cmd_deg"], first_base)
        self.assertAlmostEqual(second_command.elevator_cmd_g, first_base + 0.5)

    def test_system_id_full_hold_window_captures_pre_pulse_and_post_pulse_baseline(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 0.10
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 10.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_hold_base_demand_enabled = True
        config.system_id_pitch_pulse_hold_pre_s = 0.10
        config.system_id_pitch_pulse_hold_post_s = 0.10
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        stages = []
        for _ in range(6):
            _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False, -0.7)
            stages.append((controller._system_id_pitch_pulse_stage, active, reason))

        self.assertEqual(stages[0], ("prehold", False, "prehold"))
        self.assertEqual(stages[1], ("pulse", True, "active"))
        self.assertEqual(stages[2], ("pulse", True, "active"))
        self.assertEqual(stages[3], ("posthold", False, "posthold"))
        self.assertEqual(stages[4], ("posthold", False, "posthold"))
        self.assertEqual(stages[5], ("complete", False, "complete"))
        self.assertAlmostEqual(controller._system_id_pitch_pulse_base_command_deg, -0.7)
        self.assertFalse(controller._system_id_pitch_pulse_hold_window_active)

    def test_system_id_prehold_requires_stationarity_until_the_pulse_starts(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 0.10
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 10.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_hold_base_demand_enabled = True
        config.system_id_pitch_pulse_hold_pre_s = 0.10
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.1
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.1
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        self.assertEqual(
            controller._system_id_pitch_pulse(state, 0.05, False, -0.7)[2],
            "vertical_accel_nonfinite",
        )
        self.assertEqual(controller._system_id_pitch_pulse(state, 0.05, False, -0.7)[2], "prehold")
        reset_state = replace(state, q_deg_s=0.16)
        _, active, reason = controller._system_id_pitch_pulse(reset_state, 0.05, False, -0.7)

        self.assertFalse(active)
        self.assertEqual(reason, "prehold_reset")
        self.assertEqual(controller._system_id_pitch_pulse_stage, "idle")
        self.assertFalse(controller._system_id_pitch_pulse_completed)
        self.assertIsNone(controller._system_id_pitch_pulse_base_command_deg)

    def test_system_id_full_hold_window_requires_base_hold(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 0.10
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 10.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_hold_pre_s = 0.10
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False, -0.7)

        self.assertFalse(active)
        self.assertEqual(reason, "hold_window_requires_base_hold")
        self.assertTrue(controller._system_id_pitch_pulse_completed)

    def test_system_id_pitch_pulse_can_finish_below_its_arm_distance_only_with_explicit_floor(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 0.10
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_completion_min_distance_m = 14_900.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 10.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_hold_base_demand_enabled = True
        config.system_id_pitch_pulse_hold_post_s = 0.10
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }

        def state_at(distance_m: float) -> SimulatorState:
            return simulator_state_from_approach_state(
                make_state(
                    indicated_airspeed_mps=80.0,
                    vertical_speed_mps=-3.0,
                    distance_to_threshold_m=distance_m,
                ),
                ScenarioConfig(),
            )

        self.assertEqual(controller._system_id_pitch_pulse(state_at(15_000.0), 0.05, False, -0.7)[2], "active")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(14_950.0), 0.05, False, -0.7)[2], "active")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(14_925.0), 0.05, False, -0.7)[2], "posthold")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(14_910.0), 0.05, False, -0.7)[2], "posthold")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(14_905.0), 0.05, False, -0.7)[2], "complete")

        legacy = TwoPidApproachController(config)
        legacy.config.system_id_pitch_pulse_completion_min_distance_m = 15_000.0
        legacy.phase = "APPROACH"
        legacy.last_guidance = controller.last_guidance.copy()
        self.assertEqual(legacy._system_id_pitch_pulse(state_at(15_000.0), 0.05, False, -0.7)[2], "active")
        self.assertEqual(legacy._system_id_pitch_pulse(state_at(14_950.0), 0.05, False, -0.7)[2], "interrupted")

    def test_system_id_pitch_pulse_can_accumulate_dwell_before_a_narrow_arm_window(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 2.0
        config.system_id_pitch_pulse_required_stable_s = 3.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 8_000.0
        config.system_id_pitch_pulse_max_distance_m = 8_250.0
        config.system_id_pitch_pulse_stability_window_enabled = True
        config.system_id_pitch_pulse_stability_min_distance_m = 7_500.0
        config.system_id_pitch_pulse_stability_max_distance_m = 9_000.0
        config.system_id_pitch_pulse_require_quasi_stationary = False
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 10.0
        config.system_id_pitch_pulse_allow_approach = True
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }

        def state_at(distance_m: float) -> SimulatorState:
            return simulator_state_from_approach_state(
                make_state(
                    indicated_airspeed_mps=80.0,
                    vertical_speed_mps=-3.0,
                    distance_to_threshold_m=distance_m,
                ),
                ScenarioConfig(),
            )

        self.assertEqual(controller._system_id_pitch_pulse(state_at(8_900.0), 1.0, False, -0.7)[2], "dwell")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(8_700.0), 1.0, False, -0.7)[2], "dwell")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(8_400.0), 1.0, False, -0.7)[2], "arm_distance_high")
        self.assertEqual(controller._system_id_pitch_pulse(state_at(8_200.0), 1.0, False, -0.7)[2], "active")

        legacy = TwoPidApproachController(config)
        legacy.config.system_id_pitch_pulse_stability_window_enabled = False
        legacy.phase = "APPROACH"
        legacy.last_guidance = controller.last_guidance.copy()
        self.assertEqual(legacy._system_id_pitch_pulse(state_at(8_900.0), 1.0, False, -0.7)[2], "stability_distance_high")

    def test_system_id_pitch_pulse_rejects_large_geometric_path_error(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.5
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 4.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 10.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)
        controller.update(
            simulator_state_from_approach_state(
                make_state(
                    altitude_m=reference_altitude_m + 20.0,
                    distance_to_threshold_m=distance_m,
                    vertical_speed_mps=-3.0,
                    yaw_deg=75.0,
                    heading_error_deg=-8.0,
                    lateral_deviation_m=1_000.0,
                    localizer_deviation_dots=-2.0,
                    glideslope_deviation_dots=0.0,
                    ground_speed_mps=80.0,
                    indicated_airspeed_mps=80.0,
                ),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 0.0)
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_reason"], "geometric_error")
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_stable_elapsed_s"], 0.0)

    def test_system_id_pitch_pulse_prefers_current_tick_geometry_and_target_vs(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 20.5
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.25
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.2
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        # Deliberately stale values emulate the historical bug: the gate must
        # use the values supplied by the current controller tick instead.
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                q_deg_s=0.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(
            state,
            0.05,
            False,
            geometric_error_m_current=-20.6,
            target_vs_mps_current=-3.0,
        )

        self.assertFalse(active)
        self.assertEqual(reason, "geometric_error")

        _, active, reason = controller._system_id_pitch_pulse(
            state,
            0.05,
            False,
            geometric_error_m_current=0.0,
            target_vs_mps_current=-2.6,
        )

        self.assertFalse(active)
        self.assertEqual(reason, "target_vs_error")

    def test_system_id_pitch_pulse_rejects_slew_backlog(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 20.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = 0.1
        controller = TwoPidApproachController(config)
        controller.phase = "INTERCEPT"
        controller.last_guidance = {
            "vertical_guidance_mode": "intercept_geometric_glideslope",
            "geometric_altitude_error_m": 0.0,
        }
        controller._last_pitch_cmd_deg = -0.6
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(
            state,
            0.05,
            False,
            base_pitch_cmd_deg=0.0,
        )

        self.assertFalse(active)
        self.assertEqual(reason, "pitch_tracking")
        self.assertAlmostEqual(
            controller._system_id_pitch_pulse_base_tracking_error_deg,
            0.6,
        )

    def test_system_id_pitch_pulse_only_checks_tracking_before_start(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 20.0
        config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg = 0.1
        controller = TwoPidApproachController(config)
        controller.phase = "INTERCEPT"
        controller.last_guidance = {
            "vertical_guidance_mode": "intercept_geometric_glideslope",
            "geometric_altitude_error_m": 0.0,
        }
        controller._last_pitch_cmd_deg = 0.0
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(
            state,
            0.05,
            False,
            base_pitch_cmd_deg=0.0,
        )
        self.assertTrue(active)
        self.assertEqual(reason, "active")

        controller._last_pitch_cmd_deg = 0.25
        _, active, reason = controller._system_id_pitch_pulse(
            state,
            0.05,
            False,
            base_pitch_cmd_deg=-1.0,
        )
        self.assertTrue(active)
        self.assertEqual(reason, "active")

    def test_system_id_pitch_pulse_requires_trajectory_relative_quasi_stationarity(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 5.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.25
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.2
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        stable_state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                q_deg_s=0.1,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(stable_state, 0.05, False)
        self.assertFalse(active)
        self.assertEqual(reason, "vertical_accel_nonfinite")

        _, active, reason = controller._system_id_pitch_pulse(stable_state, 0.05, False)
        self.assertTrue(active)
        self.assertEqual(reason, "active")
        self.assertAlmostEqual(controller._system_id_pitch_pulse_target_vs_error_mps, 0.0)
        self.assertAlmostEqual(controller._system_id_pitch_pulse_vertical_accel_mps2, 0.0)

    def test_system_id_pitch_pulse_quasi_stationary_gate_rejects_trajectory_error(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 5.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.25
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.2
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-2.6,
                q_deg_s=0.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False)

        self.assertFalse(active)
        self.assertEqual(reason, "target_vs_error")

    def test_system_id_approach_probe_can_use_measured_vs_only_when_explicitly_requested(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 5.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_stationary_use_measured_vs = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.25
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.2
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-2.6,
                q_deg_s=0.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False)
        self.assertFalse(active)
        self.assertEqual(reason, "vertical_accel_nonfinite")

        _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False)
        self.assertTrue(active)
        self.assertEqual(reason, "active")
        self.assertAlmostEqual(controller._system_id_pitch_pulse_target_vs_error_mps, 0.0)
        self.assertAlmostEqual(controller._system_id_pitch_pulse_guidance_vs_error_mps, -0.4)

    def test_system_id_pitch_pulse_quasi_stationary_gate_rejects_geometric_error_rate(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 30.0
        config.system_id_pitch_pulse_max_abs_geometric_error_rate_mps = 0.1
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.25
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.2
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                q_deg_s=0.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        controller._system_id_pitch_pulse(state, 0.05, False)
        controller.last_guidance["geometric_altitude_error_m"] = 0.02
        _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False)

        self.assertFalse(active)
        self.assertEqual(reason, "geometric_error_rate")

    def test_system_id_pitch_pulse_only_checks_quasi_stationarity_before_start(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 5.0
        config.system_id_pitch_pulse_allow_approach = True
        config.system_id_pitch_pulse_require_quasi_stationary = True
        config.system_id_pitch_pulse_max_abs_target_vs_error_mps = 0.25
        config.system_id_pitch_pulse_max_abs_vs_accel_mps2 = 0.2
        config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s = 0.15
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
            "glideslope_target_vs_mps": -3.0,
        }
        stable_state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                q_deg_s=0.1,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )

        # The first sample seeds the finite-difference VS acceleration; the
        # second one is the first eligible quasi-stationary admission tick.
        controller._system_id_pitch_pulse(stable_state, 0.05, False)
        _, active, reason = controller._system_id_pitch_pulse(stable_state, 0.05, False)
        self.assertTrue(active)
        self.assertEqual(reason, "active")
        response_state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-2.4,
                q_deg_s=0.4,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )
        _, active, reason = controller._system_id_pitch_pulse(response_state, 0.05, False)

        self.assertTrue(active)
        self.assertEqual(reason, "active")

    def test_system_id_pitch_pulse_allows_stable_approach_only_when_opted_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 5.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 20.0
        state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-4.5,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
        }

        _, active, reason = controller._system_id_pitch_pulse(state, 0.05, False)
        self.assertFalse(active)
        self.assertEqual(reason, "phase")

        config.system_id_pitch_pulse_allow_approach = True
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller.last_guidance = {
            "vertical_guidance_mode": "glideslope_vs_hold_blended_geometry",
            "geometric_altitude_error_m": 0.0,
        }
        delta, active, reason = controller._system_id_pitch_pulse(state, 0.05, False)

        self.assertTrue(active)
        self.assertEqual(reason, "active")
        self.assertAlmostEqual(delta, 0.3)

    def test_system_id_pitch_pulse_aborts_if_its_safety_envelope_breaks_mid_pulse(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.3
        config.system_id_pitch_pulse_duration_s = 1.0
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 4.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        config.system_id_pitch_pulse_max_abs_geometric_error_m = 20.0
        controller = TwoPidApproachController(config)
        controller.phase = "INTERCEPT"
        controller.last_guidance = {
            "vertical_guidance_mode": "intercept_geometric_glideslope",
            "geometric_altitude_error_m": 0.0,
        }
        stable_state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-3.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )
        _, active, reason = controller._system_id_pitch_pulse(stable_state, 0.05, False)
        self.assertTrue(active)
        self.assertEqual(reason, "active")

        unsafe_state = simulator_state_from_approach_state(
            make_state(
                indicated_airspeed_mps=80.0,
                vertical_speed_mps=-5.0,
                distance_to_threshold_m=20_000.0,
            ),
            ScenarioConfig(),
        )
        _, active, reason = controller._system_id_pitch_pulse(unsafe_state, 0.05, False)
        self.assertFalse(active)
        self.assertEqual(reason, "interrupted")
        self.assertTrue(controller._system_id_pitch_pulse_completed)

        _, active, reason = controller._system_id_pitch_pulse(stable_state, 0.05, False)
        self.assertFalse(active)
        self.assertEqual(reason, "complete")

    def test_system_id_pitch_pulse_resets_dwell_when_vertical_speed_is_unsafe(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.system_id_pitch_pulse_enabled = True
        config.system_id_pitch_pulse_amplitude_deg = 0.5
        config.system_id_pitch_pulse_duration_s = 0.2
        config.system_id_pitch_pulse_required_stable_s = 0.0
        config.system_id_pitch_pulse_max_abs_vs_mps = 4.0
        config.system_id_pitch_pulse_min_ias_mps = 70.0
        config.system_id_pitch_pulse_max_ias_mps = 90.0
        config.system_id_pitch_pulse_min_distance_m = 15_000.0
        config.system_id_pitch_pulse_max_distance_m = 25_000.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)
        controller.update(
            simulator_state_from_approach_state(
                make_state(
                    altitude_m=reference_altitude_m,
                    distance_to_threshold_m=distance_m,
                    vertical_speed_mps=-5.0,
                    yaw_deg=75.0,
                    heading_error_deg=-8.0,
                    lateral_deviation_m=1_000.0,
                    localizer_deviation_dots=-2.0,
                    glideslope_deviation_dots=0.0,
                    ground_speed_mps=80.0,
                    indicated_airspeed_mps=80.0,
                ),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_active"], 0.0)
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_reason"], "vertical_speed")
        self.assertEqual(controller.last_guidance["system_id_pitch_pulse_stable_elapsed_s"], 0.0)

    def test_intercept_hold_profile_waits_for_geometric_glideslope_capture(self) -> None:
        profile_path = (
            Path(__file__).resolve().parents[1]
            / "baselines"
            / "xppython_udp_uuee06r_clean_baseline_20260706"
            / "config"
            / "pid_v2_clean_ils_intercept_hold.json"
        )
        config = load_config(profile_path)
        controller = TwoPidApproachController(config)
        distance_m = 22224.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            altitude_m=reference_altitude_m + 80.0,
            vertical_speed_mps=-0.2,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_altitude_hold")
        self.assertGreater(command.elevator_cmd_g, -2.0)

    def test_intercept_capture_profile_descends_from_spawn_margin_to_glidepath(self) -> None:
        profile_path = (
            Path(__file__).resolve().parents[1]
            / "baselines"
            / "xppython_udp_uuee06r_clean_baseline_20260706"
            / "config"
            / "pid_v2_clean_ils_capture_profile.json"
        )
        config = load_config(profile_path)
        config.intercept_capture_sink_guard_descent_mps = 5.5
        config.intercept_capture_sink_guard_release_descent_mps = 3.0
        config.max_pitch_command_rate_deg_s = 999.0
        config.above_profile_energy_guard_distance_m = 25_000.0
        config.above_profile_energy_guard_error_m = 10.0
        config.above_profile_energy_guard_min_vs_mps = -6.0
        config.above_profile_energy_guard_pitch_ceiling_deg = -2.8
        controller = TwoPidApproachController(config)
        distance_m = 20_000.0
        nominal_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        progress = (
            (config.intercept_capture_start_distance_m - distance_m)
            / (config.intercept_capture_start_distance_m - config.intercept_capture_release_distance_m)
        )
        capture_offset_m = config.intercept_capture_offset_m * (1.0 - progress)
        state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + capture_offset_m,
            vertical_speed_mps=-4.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertAlmostEqual(controller.last_guidance["reference_altitude_m"], state.altitude_m, places=4)
        self.assertAlmostEqual(controller.last_guidance["intercept_capture_offset_m"], capture_offset_m, places=4)

        nominal_state = make_state(
            sim_time_s=2.0,
            altitude_m=nominal_reference_m,
            vertical_speed_mps=-4.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(nominal_state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")

        bounded_controller = TwoPidApproachController(config)
        high_state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + capture_offset_m + 500.0,
            vertical_speed_mps=-5.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        bounded_controller.update(simulator_state_from_approach_state(high_state, ScenarioConfig()))

        self.assertEqual(bounded_controller.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertEqual(bounded_controller.last_guidance["geometric_target_vs_mps"], -4.8)
        self.assertEqual(bounded_controller.last_guidance["intercept_capture_sink_guard_active"], 0.0)
        self.assertEqual(
            bounded_controller.last_guidance["intercept_capture_sink_guard_protection_needed"],
            0.0,
        )

        below_capture_state = make_state(
            sim_time_s=2.0,
            altitude_m=nominal_reference_m + capture_offset_m - 100.0,
            vertical_speed_mps=-5.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        bounded_controller.update(simulator_state_from_approach_state(below_capture_state, ScenarioConfig()))
        self.assertEqual(bounded_controller.last_guidance["intercept_capture_sink_guard_active"], 1.0)
        self.assertEqual(
            bounded_controller.last_guidance["intercept_capture_sink_guard_protection_needed"],
            1.0,
        )
        self.assertGreaterEqual(
            bounded_controller.last_guidance["pitch_raw_cmd_deg"],
            config.intercept_capture_sink_guard_min_pitch_deg,
        )

        near_above_controller = TwoPidApproachController(config)
        config.intercept_capture_sink_guard_above_line_margin_m = 15.0
        near_above_state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + capture_offset_m + 10.0,
            vertical_speed_mps=-5.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        near_above_controller.update(simulator_state_from_approach_state(near_above_state, ScenarioConfig()))
        self.assertEqual(near_above_controller.last_guidance["intercept_capture_sink_guard_active"], 1.0)
        self.assertEqual(
            near_above_controller.last_guidance["intercept_capture_sink_guard_protection_needed"],
            1.0,
        )

        config.intercept_capture_sink_guard_require_geometric_line = True
        geometric_high_controller = TwoPidApproachController(config)
        geometric_high_controller.update(simulator_state_from_approach_state(near_above_state, ScenarioConfig()))
        self.assertEqual(geometric_high_controller.last_guidance["intercept_capture_sink_guard_active"], 0.0)
        self.assertEqual(
            geometric_high_controller.last_guidance[
                "intercept_capture_sink_guard_geometric_line_protection_needed"
            ],
            0.0,
        )

        geometric_low_controller = TwoPidApproachController(config)
        geometric_low_state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m - 5.0,
            vertical_speed_mps=-5.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        geometric_low_controller.update(simulator_state_from_approach_state(geometric_low_state, ScenarioConfig()))
        self.assertEqual(geometric_low_controller.last_guidance["intercept_capture_sink_guard_active"], 1.0)
        self.assertEqual(
            geometric_low_controller.last_guidance[
                "intercept_capture_sink_guard_geometric_line_protection_needed"
            ],
            1.0,
        )

        released_state = make_state(
            sim_time_s=3.0,
            altitude_m=nominal_reference_m + capture_offset_m - 100.0,
            vertical_speed_mps=-2.9,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        released_command = bounded_controller.update(
            simulator_state_from_approach_state(released_state, ScenarioConfig())
        )
        self.assertEqual(bounded_controller.last_guidance["intercept_capture_sink_guard_active"], 0.0)
        self.assertTrue(math.isfinite(released_command.elevator_cmd_g))

    def test_dynamic_intercept_sink_guard_fades_as_vertical_speed_recovers(self) -> None:
        profile_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v95_sink_guard_early_hysteresis_diagnostic.json"
        )
        config = load_config(profile_path)
        config.intercept_capture_auto_offset_enabled = False
        config.intercept_capture_offset_m = 40.0
        config.intercept_capture_sink_guard_dynamic_enabled = True
        config.intercept_capture_sink_guard_recovery_gain_deg_per_mps = 0.32
        config.intercept_capture_sink_guard_recovery_max_pitch_deg = 0.8
        config.intercept_capture_sink_guard_recovery_pitch_rate_damping_gain = 0.10
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        capture_progress = (
            (config.intercept_capture_start_distance_m - distance_m)
            / (config.intercept_capture_start_distance_m - config.intercept_capture_release_distance_m)
        )
        capture_reference_m = reference_altitude_m + config.intercept_capture_offset_m * (1.0 - capture_progress)

        oversink_state = make_state(
            sim_time_s=1.0,
            altitude_m=capture_reference_m,
            vertical_speed_mps=-7.0,
            q_deg_s=0.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=1.0,
            glideslope_deviation_dots=1.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(oversink_state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_capture_sink_guard_active"], 1.0)
        self.assertEqual(controller.last_guidance["intercept_capture_sink_guard_dynamic_enabled"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["intercept_capture_sink_guard_recovery_vs_error_mps"],
            2.6,
        )
        self.assertAlmostEqual(
            controller.last_guidance["intercept_capture_sink_guard_pitch_floor_deg"],
            0.8,
        )

        recovering_state = make_state(
            sim_time_s=2.0,
            altitude_m=capture_reference_m,
            vertical_speed_mps=-4.7,
            q_deg_s=2.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=1.0,
            glideslope_deviation_dots=1.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(recovering_state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_capture_sink_guard_active"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["intercept_capture_sink_guard_recovery_vs_error_mps"],
            0.3,
        )
        self.assertAlmostEqual(
            controller.last_guidance["intercept_capture_sink_guard_pitch_floor_deg"],
            0.0,
        )

        released_state = make_state(
            sim_time_s=3.0,
            altitude_m=capture_reference_m,
            vertical_speed_mps=-4.3,
            q_deg_s=1.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=1.0,
            glideslope_deviation_dots=1.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(released_state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_capture_sink_guard_active"], 0.0)
        self.assertAlmostEqual(
            controller.last_guidance["intercept_capture_sink_guard_pitch_floor_deg"],
            0.0,
        )

    def test_intercept_capture_vs_lead_predicts_only_accelerating_sink(self) -> None:
        profile_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v95_sink_guard_early_hysteresis_diagnostic.json"
        )
        lead_config = load_config(profile_path)
        lead_config.intercept_capture_auto_offset_enabled = False
        lead_config.intercept_capture_offset_m = 40.0
        lead_config.intercept_capture_vs_lead_enabled = True
        lead_config.intercept_capture_vs_lead_time_s = 0.4
        lead_config.intercept_capture_vs_lead_max_correction_mps = 0.8
        lead_config.intercept_capture_sink_guard_descent_mps = math.inf
        lead_config.max_pitch_command_rate_deg_s = 999.0
        baseline_config = load_config(profile_path)
        baseline_config.intercept_capture_auto_offset_enabled = False
        baseline_config.intercept_capture_offset_m = 40.0
        baseline_config.intercept_capture_sink_guard_descent_mps = math.inf
        baseline_config.max_pitch_command_rate_deg_s = 999.0
        lead_controller = TwoPidApproachController(lead_config)
        baseline_controller = TwoPidApproachController(baseline_config)

        distance_m = 20_000.0
        reference_altitude_m = (
            lead_config.runway_elevation_m
            + lead_config.threshold_crossing_height_m
            + lead_config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(lead_config.glideslope_nominal_deg)) * distance_m
        )
        capture_progress = (
            (lead_config.intercept_capture_start_distance_m - distance_m)
            / (lead_config.intercept_capture_start_distance_m - lead_config.intercept_capture_release_distance_m)
        )
        capture_reference_m = reference_altitude_m + lead_config.intercept_capture_offset_m * (
            1.0 - capture_progress
        )

        def capture_state(sim_time_s: float, vertical_speed_mps: float) -> ApproachState:
            return make_state(
                sim_time_s=sim_time_s,
                altitude_m=capture_reference_m,
                vertical_speed_mps=vertical_speed_mps,
                yaw_deg=75.074,
                heading_error_deg=0.0,
                lateral_deviation_m=0.0,
                distance_to_threshold_m=distance_m,
                localizer_deviation_dots=1.0,
                glideslope_deviation_dots=1.0,
                ground_speed_mps=80.0,
                indicated_airspeed_mps=80.0,
            )

        first = simulator_state_from_approach_state(capture_state(1.0, -4.0), ScenarioConfig())
        second = simulator_state_from_approach_state(capture_state(1.2, -4.4), ScenarioConfig())
        lead_controller.update(first)
        baseline_controller.update(first)
        lead_command = lead_controller.update(second)
        baseline_command = baseline_controller.update(second)

        self.assertAlmostEqual(
            lead_controller.last_guidance["intercept_capture_vertical_accel_mps2"], -2.0
        )
        self.assertAlmostEqual(
            lead_controller.last_guidance["intercept_capture_vs_lead_correction_mps"], 0.8
        )
        self.assertAlmostEqual(
            lead_controller.last_guidance["intercept_capture_predicted_vs_mps"], -5.2
        )
        self.assertAlmostEqual(
            lead_command.elevator_cmd_g - baseline_command.elevator_cmd_g,
            lead_config.altitude_hold_vs_gain * 0.8,
        )
        self.assertEqual(
            baseline_controller.last_guidance["intercept_capture_vs_lead_correction_mps"], 0.0
        )

    def test_intercept_capture_auto_offset_starts_from_observed_spawn_altitude(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.intercept_capture_auto_offset_enabled = True
        config.intercept_capture_auto_offset_limit_m = 100.0
        config.intercept_capture_auto_offset_min_abs_m = 5.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = 22_000.0
        nominal_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + 50.0,
            vertical_speed_mps=-3.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertEqual(controller.last_guidance["intercept_capture_offset_source"], "auto_spawn")
        self.assertAlmostEqual(controller.last_guidance["intercept_capture_offset_m"], 50.0)
        self.assertAlmostEqual(controller.last_guidance["reference_altitude_m"], state.altitude_m)

    def test_startup_handoff_primes_pitch_and_roll_rate_limiters(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.max_pitch_command_rate_deg_s = 1.0
        config.max_roll_command_rate_deg_s = 1.0
        controller = TwoPidApproachController(config)
        controller.prime_startup_handoff(ControlCommand(elevator_cmd_g=4.0, aileron_cmd_deg=2.0))
        controller._last_sim_time_s = 0.0
        distance_m = 20_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 50.0,
            vertical_speed_mps=-3.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertAlmostEqual(command.elevator_cmd_g, 3.8)
        self.assertAlmostEqual(command.aileron_cmd_deg, 1.8)

    def test_intercept_capture_profile_releases_to_geometric_guidance(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 120.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_follow_geometric_glideslope = True
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = config.intercept_capture_release_distance_m
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m,
            vertical_speed_mps=-4.0,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_geometric_glideslope")

    def test_intercept_capture_can_blend_into_approach_vertical_law_before_handoff(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 120.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_approach_vertical_blend_distance_m = 3_000.0
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 7_500.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 40.0,
            vertical_speed_mps=-2.5,
            pitch_deg=1.0,
            q_deg_s=0.2,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=0.5,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller = TwoPidApproachController(config)
        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_approach_vertical_blend_weight"], 0.5)
        self.assertTrue(math.isfinite(controller.last_guidance["intercept_approach_vertical_blend_target_vs_mps"]))
        self.assertTrue(math.isfinite(controller.last_guidance["intercept_approach_vertical_blend_pitch_cmd_deg"]))
        self.assertAlmostEqual(command.elevator_cmd_g, controller.last_guidance["pitch_raw_cmd_deg"])

    def test_vertical_blend_preserves_active_high_path_capture_descent_target(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 120.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_approach_vertical_blend_distance_m = 3_000.0
        config.intercept_capture_above_profile_capture_enabled = True
        config.geometric_profile_ils_blend = 1.0
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.above_profile_capture_target_vs_mps = -5.2
        config.above_profile_capture_max_descent_mps = 5.8
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 7_500.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 85.0,
            vertical_speed_mps=-2.5,
            pitch_deg=1.0,
            q_deg_s=0.2,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["above_profile_capture_active"], 1.0)
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 1.0)
        self.assertLessEqual(
            controller.last_guidance["intercept_approach_vertical_blend_target_vs_mps"],
            -5.2,
        )
        self.assertGreaterEqual(
            controller.last_guidance["intercept_approach_vertical_blend_target_vs_mps"],
            -config.max_glideslope_descent_mps,
        )

    def test_zero_offset_vertical_blend_holds_approach_until_blend_window_ends(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_approach_vertical_blend_distance_m = 3_000.0
        config.intercept_require_geometric_glideslope = False
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)

        def captured_state(sim_time_s: float, distance_m: float) -> ApproachState:
            reference_altitude_m = (
                config.runway_elevation_m
                + config.threshold_crossing_height_m
                + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
            )
            return make_state(
                sim_time_s=sim_time_s,
                altitude_m=reference_altitude_m,
                vertical_speed_mps=-4.0,
                yaw_deg=75.074,
                heading_error_deg=0.0,
                lateral_deviation_m=0.0,
                distance_to_threshold_m=distance_m,
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.0,
                ground_speed_mps=80.0,
                indicated_airspeed_mps=80.0,
            )

        controller.update(simulator_state_from_approach_state(captured_state(1.0, 7_500.0), ScenarioConfig()))
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 1.0)

        controller.update(simulator_state_from_approach_state(captured_state(2.0, 5_990.0), ScenarioConfig()))
        self.assertEqual(controller.phase, "APPROACH")

    def test_approach_vertical_handoff_starts_from_last_intercept_pitch_command(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.approach_vertical_handoff_enabled = True
        config.approach_vertical_handoff_duration_s = 4.0
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = 12_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )

        def captured_state(
            sim_time_s: float,
            glideslope_dots: float,
            heading_error_deg: float = 0.0,
        ) -> ApproachState:
            return make_state(
                sim_time_s=sim_time_s,
                altitude_m=reference_altitude_m,
                vertical_speed_mps=-4.0,
                yaw_deg=75.074,
                heading_error_deg=heading_error_deg,
                lateral_deviation_m=0.0,
                distance_to_threshold_m=distance_m,
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=glideslope_dots,
                ground_speed_mps=80.0,
                indicated_airspeed_mps=80.0,
            )

        intercept_command = controller.update(
            simulator_state_from_approach_state(captured_state(1.0, 1.0, 20.0), ScenarioConfig())
        )
        first_approach_command = controller.update(
            simulator_state_from_approach_state(captured_state(2.0, 0.0), ScenarioConfig())
        )
        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["approach_vertical_handoff_active"], 1.0)
        self.assertAlmostEqual(first_approach_command.elevator_cmd_g, intercept_command.elevator_cmd_g)

        mid_handoff_command = controller.update(
            simulator_state_from_approach_state(captured_state(4.0, 0.0), ScenarioConfig())
        )
        self.assertEqual(controller.last_guidance["approach_vertical_handoff_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["approach_vertical_handoff_weight"], 0.5)
        self.assertNotAlmostEqual(mid_handoff_command.elevator_cmd_g, intercept_command.elevator_cmd_g)

    def test_intercept_vertical_blend_can_wait_for_capture_vs_alignment(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 40.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_approach_vertical_blend_distance_m = 3_000.0
        config.intercept_approach_vertical_blend_max_vs_error_mps = 0.5
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = 7_500.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )

        misaligned = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 20.0,
            vertical_speed_mps=-1.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(misaligned, ScenarioConfig()))
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 0.0)
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_armed"], 0.0)

        aligned = make_state(
            sim_time_s=2.0,
            altitude_m=reference_altitude_m,
            vertical_speed_mps=-5.3,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(aligned, ScenarioConfig()))
        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_armed"], 1.0)
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 1.0)

    def test_intercept_vertical_blend_can_wait_for_geometric_altitude_alignment(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 40.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_approach_vertical_blend_distance_m = 3_000.0
        config.intercept_approach_vertical_blend_max_vs_error_mps = 0.5
        config.intercept_approach_vertical_blend_max_geometric_error_m = 5.0
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        distance_m = 7_500.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )

        high_but_rate_aligned = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 40.0,
            vertical_speed_mps=-5.3,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(high_but_rate_aligned, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_armed"], 0.0)
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 0.0)

        aligned = make_state(
            sim_time_s=2.0,
            # The fixture's default geographic position places its geometric
            # reference 24 m below this analytic glidepath altitude.
            altitude_m=reference_altitude_m - 24.0,
            vertical_speed_mps=-4.2,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(aligned, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_armed"], 1.0)
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 1.0)

    def test_intercept_geometric_path_blend_uses_geometry_until_gs_is_valid(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 0.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_approach_vertical_blend_distance_m = 3_000.0
        config.intercept_follow_geometric_glideslope = True
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 7_500.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 20.0,
            vertical_speed_mps=-2.5,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=math.nan,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_geometric_glideslope")
        self.assertEqual(controller.last_guidance["intercept_approach_vertical_blend_active"], 1.0)
        self.assertTrue(math.isfinite(controller.last_guidance["intercept_approach_vertical_blend_target_vs_mps"]))

    def test_intercept_capture_can_opt_in_to_attitude_and_rate_damping(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 100.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_follow_geometric_glideslope = True
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 10_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 20.0,
            vertical_speed_mps=-2.5,
            pitch_deg=3.0,
            q_deg_s=1.2,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        undamped = TwoPidApproachController(config)
        undamped_command = undamped.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        config.intercept_vertical_damping_enabled = True
        damped = TwoPidApproachController(config)
        damped_command = damped.update(simulator_state_from_approach_state(state, ScenarioConfig()))
        expected_damping = (
            -config.pitch_attitude_damping_gain * state.pitch_deg
            - config.pitch_rate_damping_gain * state.q_deg_s
        )

        self.assertEqual(damped.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertAlmostEqual(damped.last_guidance["intercept_vertical_damping_deg"], expected_damping)
        self.assertAlmostEqual(damped_command.elevator_cmd_g - undamped_command.elevator_cmd_g, expected_damping)

    def test_intercept_capture_requires_explicit_opt_in_for_above_profile_recovery(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 100.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_capture_max_descent_mps = 4.6
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.above_profile_capture_target_vs_mps = -5.2
        config.above_profile_capture_max_descent_mps = 5.8
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 12_000.0
        nominal_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + 85.0,
            vertical_speed_mps=-2.0,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        disabled = TwoPidApproachController(config)
        disabled.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(disabled.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertEqual(disabled.last_guidance["above_profile_capture_active"], 0.0)
        self.assertAlmostEqual(disabled.last_guidance["geometric_target_vs_mps"], -4.6)

        config.intercept_capture_above_profile_capture_enabled = True
        enabled = TwoPidApproachController(config)
        enabled_command = enabled.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(enabled.last_guidance["above_profile_capture_active"], 1.0)
        self.assertAlmostEqual(enabled.last_guidance["above_profile_capture_target_vs_mps"], -5.2)
        self.assertAlmostEqual(enabled.last_guidance["geometric_target_vs_mps"], -5.2)

        config.intercept_capture_above_profile_pitch_bias_deg = -0.8
        biased = TwoPidApproachController(config)
        biased_command = biased.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(biased.last_guidance["above_profile_capture_active"], 1.0)
        self.assertAlmostEqual(biased.last_guidance["intercept_high_path_pitch_bias_deg"], -0.8)
        self.assertAlmostEqual(biased_command.elevator_cmd_g - enabled_command.elevator_cmd_g, -0.8)

    def test_intercept_high_path_recovery_latches_and_fades_by_geometric_error(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 100.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_capture_max_descent_mps = 4.6
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.above_profile_capture_target_vs_mps = -5.2
        config.above_profile_capture_max_descent_mps = 5.8
        config.max_pitch_command_rate_deg_s = 999.0
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.intercept_capture_above_profile_pitch_bias_deg = -0.8
        distance_m = 12_000.0
        nominal_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        high_state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + 85.0,
            vertical_speed_mps=-2.0,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(high_state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.5)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_pitch_assist_deg"], -0.35)
        self.assertAlmostEqual(controller.last_guidance["geometric_target_vs_mps"], -5.1)

        fast_descent = make_state(
            sim_time_s=2.0,
            altitude_m=nominal_reference_m + 85.0,
            vertical_speed_mps=-6.1,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(fast_descent, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.5)

        recovered = make_state(
            sim_time_s=3.0,
            altitude_m=nominal_reference_m - 50.0,
            vertical_speed_mps=-4.0,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(recovered, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_pitch_assist_deg"], 0.0)

    def test_intercept_high_path_recovery_pauses_extra_descent_during_oversink(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 100.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -8.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.intercept_capture_high_path_recovery_oversink_limit_mps = 5.0
        distance_m = 12_000.0
        nominal_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + 85.0,
            vertical_speed_mps=-5.1,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_oversink_limited"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_pitch_assist_deg"], 0.0)

    def test_high_path_recovery_uses_faster_bounded_nose_down_slew_only(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 100.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_capture_max_descent_mps = 4.6
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.above_profile_capture_max_descent_mps = 5.8
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.max_pitch_command_rate_deg_s = 0.65
        config.intercept_capture_high_path_recovery_nose_down_rate_deg_s = 0.9
        distance_m = 12_000.0
        reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_m + 85.0,
            vertical_speed_mps=-2.0,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller = TwoPidApproachController(config)
        controller._last_pitch_cmd_deg = 2.0
        controller._last_sim_time_s = 0.0

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_nose_down_rate_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["final_pitch_relax_rate_deg_s"], 0.9)
        self.assertAlmostEqual(command.elevator_cmd_g, 1.82)

    def test_intercept_capture_prefers_latched_recovery_over_legacy_high_path_mode(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_offset_m = 100.0
        config.intercept_capture_start_distance_m = 20_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.above_profile_capture_target_vs_mps = -5.2
        config.above_profile_capture_max_descent_mps = 5.8
        config.intercept_capture_above_profile_capture_enabled = True
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 12_000.0
        reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_m + 85.0,
            vertical_speed_mps=-2.0,
            yaw_deg=75.074,
            heading_error_deg=4.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=2.0,
            glideslope_deviation_dots=2.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )

        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_pitch_bias_deg"], 0.0)

    def test_approach_high_path_recovery_preserves_latch_through_fast_descent(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_min_ias_mps = 66.0
        config.above_profile_capture_max_descent_mps = 5.8
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_apply_in_approach = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 12_000.0
        nominal_reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        high_state = make_state(
            sim_time_s=1.0,
            altitude_m=nominal_reference_m + 85.0,
            vertical_speed_mps=-2.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(high_state, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertIn("high_path_recovery", controller.last_guidance["vertical_guidance_mode"])

        fast_descent = make_state(
            sim_time_s=2.0,
            altitude_m=nominal_reference_m + 85.0,
            vertical_speed_mps=-6.1,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller.update(simulator_state_from_approach_state(fast_descent, ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.5)

    def test_approach_high_path_recovery_blends_in_after_phase_handoff(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_max_descent_mps = 6.0
        config.above_profile_capture_min_ias_mps = 60.0
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_apply_in_approach = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.intercept_capture_high_path_recovery_oversink_limit_mps = 10.0
        config.intercept_capture_high_path_recovery_approach_blend_distance_m = 1_000.0
        config.abort_on_unstable_approach = False
        config.max_pitch_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"

        def high_state(sim_time_s: float, distance_m: float) -> ApproachState:
            reference_m = (
                config.runway_elevation_m
                + config.threshold_crossing_height_m
                + config.geometric_profile_altitude_bias_m
                + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
            )
            return make_state(
                sim_time_s=sim_time_s,
                altitude_m=reference_m + 85.0,
                radio_altitude_m=500.0,
                vertical_speed_mps=-2.0,
                yaw_deg=75.074,
                heading_error_deg=0.0,
                lateral_deviation_m=0.0,
                distance_to_threshold_m=distance_m,
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.0,
                ground_speed_mps=80.0,
                indicated_airspeed_mps=80.0,
            )

        controller.update(simulator_state_from_approach_state(high_state(1.0, 9_000.0), ScenarioConfig()))
        entry_guidance = controller.last_guidance
        self.assertEqual(entry_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(entry_guidance["intercept_high_path_recovery_approach_blend_scale"], 0.0)
        self.assertAlmostEqual(entry_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)

        controller.update(simulator_state_from_approach_state(high_state(2.0, 8_000.0), ScenarioConfig()))
        full_guidance = controller.last_guidance
        self.assertAlmostEqual(full_guidance["intercept_high_path_recovery_approach_blend_scale"], 1.0)
        self.assertAlmostEqual(full_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.5)

    def test_high_path_recovery_activation_at_release_error_has_zero_initial_demand(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 10.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_max_descent_mps = 6.0
        config.above_profile_capture_min_ias_mps = 60.0
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_apply_in_approach = True
        config.intercept_capture_high_path_recovery_release_error_m = 10.0
        config.intercept_capture_high_path_recovery_target_vs_gain_per_m = 0.02
        config.intercept_capture_high_path_recovery_max_extra_descent_mps = 0.5
        config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m = 0.01
        config.intercept_capture_high_path_recovery_max_pitch_assist_deg = 0.35
        config.intercept_capture_high_path_recovery_oversink_limit_mps = 10.0
        config.abort_on_unstable_approach = False
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 9_000.0
        reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )

        def high_state(sim_time_s: float, high_path_error_m: float) -> ApproachState:
            return make_state(
                sim_time_s=sim_time_s,
                altitude_m=reference_m + high_path_error_m,
                radio_altitude_m=500.0,
                vertical_speed_mps=-2.0,
                yaw_deg=75.074,
                heading_error_deg=0.0,
                lateral_deviation_m=0.0,
                distance_to_threshold_m=distance_m,
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.0,
                ground_speed_mps=80.0,
                indicated_airspeed_mps=80.0,
            )

        controller.update(simulator_state_from_approach_state(high_state(1.0, 10.0), ScenarioConfig()))
        entry_guidance = controller.last_guidance
        self.assertEqual(entry_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(entry_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)
        self.assertAlmostEqual(entry_guidance["intercept_high_path_recovery_pitch_assist_deg"], 0.0)

        controller.update(simulator_state_from_approach_state(high_state(2.0, 20.0), ScenarioConfig()))
        growing_guidance = controller.last_guidance
        self.assertEqual(growing_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertGreater(growing_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)
        self.assertLess(growing_guidance["intercept_high_path_recovery_pitch_assist_deg"], 0.0)

    def test_high_path_recovery_hysteresis_retains_zero_demand_latch(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.above_profile_capture_distance_m = 15_000.0
        config.above_profile_capture_error_m = 10.0
        config.above_profile_capture_min_vs_mps = -6.0
        config.above_profile_capture_max_descent_mps = 6.0
        config.above_profile_capture_min_ias_mps = 60.0
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_apply_in_approach = True
        config.intercept_capture_high_path_recovery_release_error_m = 5.0
        config.intercept_capture_high_path_recovery_demand_start_error_m = 10.0
        config.intercept_capture_high_path_recovery_oversink_limit_mps = 10.0
        config.abort_on_unstable_approach = False
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 9_000.0
        reference_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )

        def high_state(sim_time_s: float, high_path_error_m: float) -> ApproachState:
            return make_state(
                sim_time_s=sim_time_s,
                altitude_m=reference_m + high_path_error_m,
                radio_altitude_m=500.0,
                vertical_speed_mps=-2.0,
                yaw_deg=75.074,
                heading_error_deg=0.0,
                lateral_deviation_m=0.0,
                distance_to_threshold_m=distance_m,
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.0,
                ground_speed_mps=80.0,
                indicated_airspeed_mps=80.0,
            )

        controller.update(simulator_state_from_approach_state(high_state(1.0, 10.0), ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)

        controller.update(simulator_state_from_approach_state(high_state(2.0, 7.0), ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 1.0)
        self.assertAlmostEqual(controller.last_guidance["intercept_high_path_recovery_extra_descent_mps"], 0.0)

        controller.update(simulator_state_from_approach_state(high_state(3.0, 4.0), ScenarioConfig()))
        self.assertEqual(controller.last_guidance["intercept_high_path_recovery_active"], 0.0)

    def test_small_auto_capture_offset_holds_intercept_until_release(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.intercept_capture_auto_offset_enabled = True
        config.intercept_capture_auto_offset_limit_m = 100.0
        config.intercept_capture_auto_offset_min_abs_m = 0.1
        config.intercept_capture_offset_m = 0.0
        config.intercept_capture_start_distance_m = 25_000.0
        config.intercept_capture_release_distance_m = 6_000.0
        config.intercept_require_geometric_glideslope = True
        config.max_pitch_command_rate_deg_s = 999.0
        distance_m = 12_000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + math.tan(math.radians(config.glideslope_nominal_deg)) * distance_m
        )
        state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m + 2.0,
            vertical_speed_mps=-3.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=distance_m,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
        )
        controller = TwoPidApproachController(config)
        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "intercept_capture_profile")
        self.assertGreater(abs(controller.last_guidance["intercept_capture_offset_m"]), 0.1)

    def test_legacy_controller_damps_large_offset_lateral_overshoot(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_hdef_dots = 1.2
        config.geometric_lateral_min_abs_lateral_m = 250.0
        config.geometric_lateral_lookahead_ratio = 0.06
        config.geometric_lateral_lookahead_min_m = 650.0
        config.geometric_lateral_lookahead_max_m = 1800.0
        config.geometric_lateral_max_correction_deg = 34.0
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_capture_m = 900.0
        config.large_offset_lateral_release_m = 160.0
        config.large_offset_lateral_release_heading_error_deg = 5.0
        config.large_offset_lateral_release_localizer_dots = 0.35
        config.large_offset_lateral_lookahead_ratio = 0.18
        config.large_offset_lateral_lookahead_min_m = 1800.0
        config.large_offset_lateral_lookahead_max_m = 5200.0
        config.large_offset_lateral_max_correction_deg = 18.0
        config.large_offset_lateral_roll_scale = 0.72
        config.large_offset_lateral_overshoot_scale = 0.32
        config.max_intercept_angle_deg = 34.0
        config.max_roll_command_deg = 10.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        far_left = make_state(
            localizer_deviation_dots=2.5,
            yaw_deg=75.0,
            heading_error_deg=0.0,
            lateral_deviation_m=-2213.0,
            distance_to_threshold_m=20850.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(simulator_state_from_approach_state(far_left, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "large_offset_capture")
        self.assertEqual(controller.last_guidance["large_offset_lateral_active"], 1.0)
        self.assertGreater(controller.last_guidance["lateral_intercept_angle_deg"], 0.0)
        self.assertGreater(controller.last_guidance["lateral_target_heading_deg"], far_left.runway_heading_deg)

        overshot_right = make_state(
            **{
                **asdict(far_left),
                "sim_time_s": 2.0,
                "yaw_deg": 93.0,
                "heading_error_deg": 17.9,
                "lateral_deviation_m": 320.0,
                "localizer_deviation_dots": -0.62,
                "distance_to_threshold_m": 15500.0,
            }
        )
        command = controller.update(simulator_state_from_approach_state(overshot_right, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "large_offset_overshoot_damp")
        self.assertEqual(controller.last_guidance["large_offset_lateral_active"], 1.0)
        self.assertEqual(controller.last_guidance["large_offset_lateral_overshoot_active"], 1.0)
        self.assertGreater(controller.last_guidance["large_offset_lateral_scale"], 0.32)
        self.assertLess(controller.last_guidance["large_offset_lateral_scale"], 1.0)
        self.assertLessEqual(
            abs(command.aileron_cmd_deg),
            10.0 * 0.72 * controller.last_guidance["large_offset_lateral_scale"] + 1e-6,
        )
        self.assertGreater(controller.last_guidance["lateral_target_heading_deg"], 68.0)
        self.assertLess(controller.last_guidance["lateral_target_heading_deg"], far_left.runway_heading_deg)

    def test_legacy_controller_keeps_large_offset_authority_after_wide_overshoot(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_hdef_dots = 0.08
        config.geometric_lateral_min_abs_lateral_m = 10.0
        config.geometric_lateral_lookahead_ratio = 0.04
        config.geometric_lateral_lookahead_min_m = 360.0
        config.geometric_lateral_lookahead_max_m = 1100.0
        config.geometric_lateral_max_correction_deg = 40.0
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_capture_m = 700.0
        config.large_offset_lateral_release_m = 45.0
        config.large_offset_lateral_release_heading_error_deg = 2.5
        config.large_offset_lateral_release_localizer_dots = 0.12
        config.large_offset_lateral_lookahead_ratio = 0.075
        config.large_offset_lateral_lookahead_min_m = 480.0
        config.large_offset_lateral_lookahead_max_m = 2800.0
        config.large_offset_lateral_max_correction_deg = 28.0
        config.large_offset_lateral_roll_scale = 0.78
        config.large_offset_lateral_overshoot_scale = 0.24
        config.max_intercept_angle_deg = 40.0
        config.max_roll_command_deg = 16.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        far_right = make_state(
            localizer_deviation_dots=-2.4,
            yaw_deg=67.0,
            heading_error_deg=-8.0,
            lateral_deviation_m=1540.0,
            distance_to_threshold_m=23600.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=76.0,
        )

        controller.update(simulator_state_from_approach_state(far_right, ScenarioConfig()))

        overshot_left = make_state(
            **{
                **asdict(far_right),
                "sim_time_s": 2.0,
                "localizer_deviation_dots": 0.9,
                "yaw_deg": 78.2,
                "heading_error_deg": 3.1,
                "lateral_deviation_m": -168.8,
                "distance_to_threshold_m": 5969.8,
            }
        )
        command = controller.update(simulator_state_from_approach_state(overshot_left, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "large_offset_overshoot_damp")
        self.assertEqual(controller.last_guidance["large_offset_lateral_overshoot_active"], 1.0)
        self.assertGreaterEqual(controller.last_guidance["large_offset_lateral_scale"], 0.9)
        self.assertGreater(abs(command.aileron_cmd_deg), 2.0)

    def test_large_offset_final_axis_handoff_is_explicit_and_bounded(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_capture_m = 900.0
        config.large_offset_lateral_release_m = 35.0
        config.large_offset_lateral_release_heading_error_deg = 4.0
        config.large_offset_lateral_release_localizer_dots = 0.2
        config.large_offset_lateral_lookahead_min_m = 1200.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 6500.0
        config.final_axis_convergence_min_lateral_m = 35.0
        config.final_axis_convergence_max_lateral_m = 110.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.055
        config.final_axis_convergence_max_correction_deg = 3.0
        config.final_axis_convergence_blend_weight = 0.72
        far = make_state(
            localizer_deviation_dots=2.5,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=-1200.0,
            distance_to_threshold_m=12000.0,
        )
        near = make_state(
            **{
                **asdict(far),
                "sim_time_s": 2.0,
                "localizer_deviation_dots": 0.8,
                "yaw_deg": 78.0,
                "heading_error_deg": 2.9,
                "lateral_deviation_m": -70.0,
                "distance_to_threshold_m": 5000.0,
            }
        )

        default_controller = TwoPidApproachController(config)
        default_controller.update(simulator_state_from_approach_state(far, ScenarioConfig()))
        default_controller.update(simulator_state_from_approach_state(near, ScenarioConfig()))
        self.assertEqual(default_controller.last_guidance["large_offset_lateral_active"], 1.0)
        self.assertEqual(default_controller.last_guidance["final_axis_convergence_active"], 0.0)
        self.assertEqual(default_controller.last_guidance["final_axis_convergence_reason"], "large_offset_active")

        config.large_offset_lateral_final_axis_handoff_enabled = True
        handoff_controller = TwoPidApproachController(config)
        handoff_controller.update(simulator_state_from_approach_state(far, ScenarioConfig()))
        command = handoff_controller.update(simulator_state_from_approach_state(near, ScenarioConfig()))

        self.assertEqual(handoff_controller.last_guidance["large_offset_lateral_active"], 1.0)
        self.assertEqual(handoff_controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(handoff_controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertLessEqual(abs(command.aileron_cmd_deg), config.max_roll_command_deg)

    def test_legacy_controller_final_lateral_relax_defaults_off(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=30.0,
            distance_to_threshold_m=100.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["final_lateral_relax_active"], 0.0)
        self.assertEqual(controller.last_guidance["final_course_hold_active"], 0.0)
        self.assertAlmostEqual(
            controller.last_guidance["lateral_roll_after_relax_cmd_deg"],
            controller.last_guidance["lateral_roll_raw_cmd_deg"],
        )
        self.assertAlmostEqual(command.aileron_cmd_deg, controller.last_guidance["lateral_roll_raw_cmd_deg"])

    def test_legacy_controller_final_course_hold_corrects_signed_heading_error(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.final_course_hold_enabled = True
        config.final_course_hold_distance_m = 1200.0
        config.final_course_hold_lateral_m = 120.0
        config.final_course_hold_hdef_dots = 0.6
        config.final_course_hold_heading_error_deg = 8.0
        config.final_course_hold_lateral_gain_deg_per_m = 0.0
        config.final_course_hold_heading_error_gain = 0.8
        config.final_course_hold_localizer_gain_deg_per_dot = 0.0
        config.final_course_hold_max_correction_deg = 6.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=20.0,
            distance_to_threshold_m=800.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_course_hold")
        self.assertEqual(controller.last_guidance["final_course_hold_active"], 1.0)
        self.assertGreater(controller.last_guidance["final_course_hold_heading_correction_deg"], 0.0)
        self.assertGreater(controller.last_guidance["lateral_target_heading_deg"], state.runway_heading_deg)
        self.assertGreater(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_final_course_hold_keeps_lateral_sign_consistent(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_course_hold_enabled = True
        config.final_course_hold_distance_m = 1200.0
        config.final_course_hold_lateral_m = 160.0
        config.final_course_hold_hdef_dots = 0.8
        config.final_course_hold_heading_error_deg = 8.0
        config.final_course_hold_lateral_gain_deg_per_m = 0.04
        config.final_course_hold_heading_error_gain = 0.0
        config.final_course_hold_localizer_gain_deg_per_dot = 0.0
        config.final_course_hold_max_correction_deg = 6.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=50.0,
            distance_to_threshold_m=800.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_course_hold")
        self.assertEqual(controller.last_guidance["final_course_hold_active"], 1.0)
        self.assertLess(controller.last_guidance["final_course_hold_lateral_correction_deg"], 0.0)
        self.assertLess(controller.last_guidance["lateral_target_heading_deg"], state.runway_heading_deg)
        self.assertLess(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_final_course_hold_can_preserve_stronger_geometric_capture(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_lateral_m = 1.0
        config.geometric_lateral_min_abs_hdef_dots = math.inf
        config.geometric_lateral_lookahead_ratio = 1.0
        config.geometric_lateral_lookahead_min_m = 1000.0
        config.geometric_lateral_lookahead_max_m = 1000.0
        config.geometric_lateral_max_correction_deg = 8.0
        config.geometric_lateral_localizer_trim_deg_per_dot = 0.0
        config.final_course_hold_enabled = True
        config.final_course_hold_distance_m = 1200.0
        config.final_course_hold_lateral_m = 160.0
        config.final_course_hold_hdef_dots = 0.8
        config.final_course_hold_heading_error_deg = 8.0
        config.final_course_hold_lateral_gain_deg_per_m = 0.02
        config.final_course_hold_heading_error_gain = 0.0
        config.final_course_hold_localizer_gain_deg_per_dot = 0.0
        config.final_course_hold_max_correction_deg = 8.0
        config.final_course_hold_preserve_converging_geometry = True
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=800.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_course_hold")
        self.assertEqual(controller.last_guidance["final_course_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_course_hold_preserved_geometry"], 1.0)
        self.assertLess(controller.last_guidance["final_course_hold_raw_intercept_angle_deg"], 0.0)
        self.assertLess(
            abs(controller.last_guidance["final_course_hold_raw_intercept_angle_deg"]),
            abs(controller.last_guidance["final_course_hold_pre_intercept_angle_deg"]),
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_course_hold_intercept_angle_deg"],
            controller.last_guidance["final_course_hold_pre_intercept_angle_deg"],
        )
        self.assertLess(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_final_course_hold_pushes_parallel_offset_to_centerline(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_release_m = 38.0
        config.large_offset_lateral_release_heading_error_deg = 1.8
        config.large_offset_lateral_release_localizer_dots = 0.12
        config.large_offset_lateral_lookahead_ratio = 0.075
        config.large_offset_lateral_lookahead_min_m = 560.0
        config.large_offset_lateral_lookahead_max_m = 3200.0
        config.large_offset_lateral_max_correction_deg = 26.0
        config.large_offset_lateral_roll_scale = 0.78
        config.large_offset_lateral_overshoot_scale = 0.24
        config.final_course_hold_enabled = True
        config.final_course_hold_distance_m = 7200.0
        config.final_course_hold_lateral_m = 180.0
        config.final_course_hold_hdef_dots = 0.95
        config.final_course_hold_heading_error_deg = 7.5
        config.final_course_hold_lateral_gain_deg_per_m = 0.072
        config.final_course_hold_heading_error_gain = 0.08
        config.final_course_hold_localizer_gain_deg_per_dot = 1.2
        config.final_course_hold_max_correction_deg = 6.2
        config.final_course_hold_blend_weight = 0.82
        config.final_course_hold_preserve_converging_geometry = True
        config.roll_heading_gain = 0.72
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller._large_offset_latched = True
        controller._large_offset_initial_sign = 1.0
        state = make_state(
            localizer_deviation_dots=0.346,
            glideslope_deviation_dots=-0.836,
            yaw_deg=78.6,
            heading_error_deg=3.5,
            lateral_deviation_m=-55.6,
            distance_to_threshold_m=5514.5,
            ground_speed_mps=78.9,
            indicated_airspeed_mps=75.1,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_course_hold")
        self.assertEqual(controller.last_guidance["final_course_hold_active"], 1.0)
        self.assertGreater(controller.last_guidance["final_course_hold_lateral_correction_deg"], 0.0)
        self.assertGreater(controller.last_guidance["final_course_hold_intercept_angle_deg"], 3.5)
        self.assertGreater(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_final_axis_convergence_corrects_parallel_offset_while_intercepting(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_course_hold_enabled = True
        config.final_course_hold_distance_m = 9000.0
        config.final_course_hold_lateral_m = 220.0
        config.final_course_hold_hdef_dots = 1.2
        config.final_course_hold_heading_error_deg = 8.0
        config.final_course_hold_lateral_gain_deg_per_m = 0.03
        config.final_course_hold_heading_error_gain = 0.04
        config.final_course_hold_localizer_gain_deg_per_dot = 0.5
        config.final_course_hold_max_correction_deg = 3.5
        config.final_course_hold_blend_weight = 0.7
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 7000.0
        config.final_axis_convergence_min_lateral_m = 12.0
        config.final_axis_convergence_max_lateral_m = 140.0
        config.final_axis_convergence_heading_error_deg = 5.0
        config.final_axis_convergence_gain_deg_per_m = 0.11
        config.final_axis_convergence_max_correction_deg = 7.5
        config.final_axis_convergence_blend_weight = 0.9
        controller = TwoPidApproachController(config)
        controller.phase = "INTERCEPT"
        state = make_state(
            localizer_deviation_dots=0.25,
            glideslope_deviation_dots=0.0,
            yaw_deg=77.1,
            heading_error_deg=2.0,
            lateral_deviation_m=-48.0,
            distance_to_threshold_m=4300.0,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=75.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_pre_source"], "final_course_hold")
        self.assertGreater(controller.last_guidance["final_axis_convergence_lateral_correction_deg"], 0.0)
        self.assertGreater(
            controller.last_guidance["final_axis_convergence_intercept_angle_deg"],
            controller.last_guidance["final_axis_convergence_pre_intercept_angle_deg"],
        )
        self.assertGreater(command.aileron_cmd_deg, 0.0)

    def test_final_axis_latch_can_gate_on_crab_relative_heading(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 7000.0
        config.final_axis_convergence_min_lateral_m = 0.0
        config.final_axis_convergence_max_lateral_m = 100.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 3.0
        config.final_axis_convergence_latch_enabled = True
        config.final_axis_convergence_latch_capture_lateral_m = 12.0
        config.final_axis_convergence_latch_capture_heading_error_deg = 2.0
        config.final_axis_convergence_latch_release_lateral_m = 28.0
        config.final_axis_convergence_latch_release_heading_error_deg = 3.5
        config.drift_compensation_enabled = False

        state = simulator_state_from_approach_state(
            make_state(
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.0,
                yaw_deg=70.3,
                heading_error_deg=-4.774,
                lateral_deviation_m=4.0,
                distance_to_threshold_m=4000.0,
                indicated_airspeed_mps=72.0,
                ground_speed_mps=72.0,
            ),
            ScenarioConfig(),
        )
        state.crosswind_mps = -6.0

        raw_controller = TwoPidApproachController(config)
        raw_controller.phase = "APPROACH"
        raw_controller.update(state)
        self.assertEqual(raw_controller.last_guidance["final_axis_convergence_centerline_latched"], 0.0)
        self.assertAlmostEqual(
            raw_controller.last_guidance["final_axis_convergence_heading_error_for_gate_deg"],
            -4.774,
            places=3,
        )

        config.final_axis_convergence_heading_crab_compensation_enabled = True
        crab_controller = TwoPidApproachController(config)
        crab_controller.phase = "APPROACH"
        crab_controller.update(state)

        self.assertEqual(crab_controller.last_guidance["final_axis_convergence_centerline_latched"], 1.0)
        self.assertAlmostEqual(
            crab_controller.last_guidance["final_axis_convergence_heading_crab_correction_deg"],
            math.degrees(math.asin(-6.0 / 72.0)),
            places=6,
        )
        self.assertLess(
            abs(crab_controller.last_guidance["final_axis_convergence_heading_error_for_gate_deg"]),
            0.01,
        )

    def test_legacy_controller_final_axis_can_override_heading_gate_near_threshold(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 7000.0
        config.final_axis_convergence_min_lateral_m = 12.0
        config.final_axis_convergence_max_lateral_m = 140.0
        config.final_axis_convergence_heading_error_deg = 5.0
        config.final_axis_convergence_gain_deg_per_m = 0.11
        config.final_axis_convergence_max_correction_deg = 7.5
        config.final_axis_convergence_blend_weight = 0.9
        state = make_state(
            localizer_deviation_dots=-0.3,
            glideslope_deviation_dots=0.0,
            yaw_deg=66.0,
            heading_error_deg=-9.0,
            lateral_deviation_m=42.0,
            distance_to_threshold_m=1600.0,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=75.0,
        )

        gated_controller = TwoPidApproachController(config)
        gated_controller.phase = "APPROACH"
        gated_controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(gated_controller.last_guidance["final_axis_convergence_active"], 0.0)
        self.assertEqual(gated_controller.last_guidance["final_axis_convergence_reason"], "heading_gate")

        config.final_axis_convergence_heading_gate_override_distance_m = 2500.0
        config.final_axis_convergence_heading_gate_override_min_lateral_m = 18.0
        config.final_axis_convergence_heading_gate_override_max_heading_error_deg = 12.0
        override_controller = TwoPidApproachController(config)
        override_controller.phase = "APPROACH"
        command = override_controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(override_controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(override_controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(override_controller.last_guidance["final_axis_convergence_reason"], "active")
        self.assertEqual(override_controller.last_guidance["final_axis_convergence_heading_gate_overridden"], 1.0)
        self.assertLess(override_controller.last_guidance["final_axis_convergence_lateral_correction_deg"], 0.0)
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_drift_compensation_adds_crosswind_bias_for_parallel_offset(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.roll_heading_gain = 0.66
        config.final_axis_convergence_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 10500.0
        config.drift_compensation_min_abs_lateral_m = 18.0
        config.drift_compensation_max_abs_lateral_m = 140.0
        config.drift_compensation_max_abs_heading_error_deg = 6.5
        config.drift_compensation_min_abs_crosswind_mps = 1.5
        config.drift_compensation_lateral_gain_deg_per_m = 0.018
        config.drift_compensation_crosswind_gain_deg_per_mps = 0.32
        config.drift_compensation_max_correction_deg = 5.2
        config.drift_compensation_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 320.0
        scenario.weather.wind_speed_kt = 12.0
        state = make_state(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.2,
            yaw_deg=73.6,
            heading_error_deg=-1.5,
            lateral_deviation_m=58.5,
            distance_to_threshold_m=6495.9,
            ground_speed_mps=82.7,
            indicated_airspeed_mps=80.7,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "drift_compensation")
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 1.0)
        self.assertLess(controller.last_guidance["drift_compensation_crosswind_correction_deg"], 0.0)
        self.assertLess(controller.last_guidance["drift_compensation_intercept_angle_deg"], -2.0)
        self.assertLess(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_drift_compensation_keeps_positive_crab_for_gear_case_wind(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 22000.0
        config.drift_compensation_min_abs_lateral_m = 6.0
        config.drift_compensation_max_abs_lateral_m = 120.0
        config.drift_compensation_max_abs_heading_error_deg = 12.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.016
        config.drift_compensation_crosswind_gain_deg_per_mps = 0.32
        config.drift_compensation_max_correction_deg = 3.2
        config.drift_compensation_blend_weight = 0.75
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 89.47444793383525
        scenario.weather.wind_speed_kt = 13.539191936215953
        state = make_state(
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.0,
            yaw_deg=79.0,
            heading_error_deg=3.9,
            lateral_deviation_m=-20.0,
            distance_to_threshold_m=13000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "drift_compensation")
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 1.0)
        self.assertGreater(controller.last_guidance["drift_compensation_crosswind_correction_deg"], 0.0)
        self.assertGreater(controller.last_guidance["drift_compensation_intercept_angle_deg"], 0.0)
        self.assertGreater(controller.last_guidance["lateral_target_heading_deg"], state.runway_heading_deg)
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_drift_compensation_uses_wind_triangle_crab_for_gear_case_wind(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = False
        config.final_axis_hold_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 22000.0
        config.drift_compensation_min_abs_lateral_m = 0.0
        config.drift_compensation_max_abs_lateral_m = 120.0
        config.drift_compensation_max_abs_heading_error_deg = 12.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.0
        config.drift_compensation_wind_triangle_enabled = True
        config.drift_compensation_wind_triangle_scale = 1.0
        config.drift_compensation_max_correction_deg = 4.0
        config.drift_compensation_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 89.47444793383525
        scenario.weather.wind_speed_kt = 13.539191936215953
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            yaw_deg=75.0,
            heading_error_deg=0.0,
            lateral_deviation_m=0.0,
            distance_to_threshold_m=13000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        simulator_state = simulator_state_from_approach_state(state, scenario)
        controller.update(simulator_state)

        expected_crab_deg = math.degrees(
            math.asin(simulator_state.crosswind_mps / simulator_state.indicated_airspeed_mps)
        )
        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "drift_compensation")
        self.assertAlmostEqual(
            controller.last_guidance["drift_compensation_wind_triangle_crab_deg"],
            expected_crab_deg,
            places=6,
        )
        self.assertAlmostEqual(
            controller.last_guidance["drift_compensation_crosswind_correction_deg"],
            expected_crab_deg,
            places=6,
        )

    def test_legacy_controller_drift_compensation_preserves_geometric_pull_on_parallel_plateau(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_lateral_m = 1.0
        config.geometric_lateral_min_abs_hdef_dots = math.inf
        config.geometric_lateral_lookahead_ratio = 1.0
        config.geometric_lateral_lookahead_min_m = 320.0
        config.geometric_lateral_lookahead_max_m = 320.0
        config.geometric_lateral_max_correction_deg = 20.0
        config.roll_heading_gain = 0.66
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 8.0
        config.final_axis_convergence_max_lateral_m = 100.0
        config.final_axis_convergence_heading_error_deg = 6.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 3.0
        config.final_axis_convergence_blend_weight = 0.9
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 18000.0
        config.drift_compensation_min_abs_lateral_m = 15.0
        config.drift_compensation_max_abs_lateral_m = 160.0
        config.drift_compensation_max_abs_heading_error_deg = 8.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.018
        config.drift_compensation_crosswind_gain_deg_per_mps = 0.32
        config.drift_compensation_max_correction_deg = 5.0
        config.drift_compensation_blend_weight = 0.7
        config.drift_compensation_preserve_geometric_intercept = True
        config.drift_compensation_preserve_geometric_min_abs_lateral_m = 35.0
        config.drift_compensation_preserve_geometric_max_intercept_deg = 9.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 320.0
        scenario.weather.wind_speed_kt = 12.0
        state = make_state(
            localizer_deviation_dots=-0.147,
            glideslope_deviation_dots=-0.24,
            yaw_deg=75.3,
            heading_error_deg=0.2,
            lateral_deviation_m=55.8,
            distance_to_threshold_m=6247.2,
            ground_speed_mps=79.3,
            indicated_airspeed_mps=79.3,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "drift_compensation")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 1.0)
        self.assertEqual(controller.last_guidance["drift_compensation_preserved_geometric"], 1.0)
        self.assertLessEqual(controller.last_guidance["drift_compensation_intercept_angle_deg"], -8.5)
        self.assertGreaterEqual(controller.last_guidance["drift_compensation_intercept_angle_deg"], -9.0)
        self.assertLess(command.aileron_cmd_deg, 0.0)

    def test_legacy_controller_final_axis_latch_holds_centerline_and_suppresses_drift(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 7000.0
        config.final_axis_convergence_min_lateral_m = 8.0
        config.final_axis_convergence_max_lateral_m = 100.0
        config.final_axis_convergence_heading_error_deg = 6.0
        config.final_axis_convergence_gain_deg_per_m = 0.05
        config.final_axis_convergence_max_correction_deg = 3.0
        config.final_axis_convergence_blend_weight = 0.85
        config.final_axis_convergence_latch_enabled = True
        config.final_axis_convergence_latch_capture_lateral_m = 5.0
        config.final_axis_convergence_latch_capture_heading_error_deg = 2.0
        config.final_axis_convergence_latch_release_lateral_m = 18.0
        config.final_axis_convergence_latch_release_heading_error_deg = 7.0
        config.final_axis_convergence_latch_suppress_drift = True
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 7000.0
        config.drift_compensation_min_abs_lateral_m = 1.0
        config.drift_compensation_max_abs_lateral_m = 100.0
        config.drift_compensation_max_abs_heading_error_deg = 6.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.02
        config.drift_compensation_crosswind_gain_deg_per_mps = 0.32
        config.drift_compensation_max_correction_deg = 4.0
        config.drift_compensation_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 320.0
        scenario.weather.wind_speed_kt = 12.0
        state = make_state(
            localizer_deviation_dots=-0.04,
            glideslope_deviation_dots=-0.15,
            yaw_deg=75.6,
            heading_error_deg=0.5,
            lateral_deviation_m=3.2,
            distance_to_threshold_m=2500.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=77.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_reason"], "active")
        self.assertEqual(controller.last_guidance["final_axis_convergence_centerline_latched"], 1.0)
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 0.0)
        self.assertEqual(controller.last_guidance["drift_compensation_reason"], "centerline_latch")
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_final_axis_priority_can_suppress_drift_before_centerline_latch(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 80.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.06
        config.final_axis_convergence_max_correction_deg = 4.0
        config.final_axis_convergence_blend_weight = 0.85
        config.final_axis_convergence_suppress_drift_enabled = True
        config.final_axis_convergence_suppress_drift_max_lateral_m = 55.0
        config.final_axis_convergence_suppress_drift_max_heading_error_deg = 8.0
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 9000.0
        config.drift_compensation_min_abs_lateral_m = 1.0
        config.drift_compensation_max_abs_lateral_m = 100.0
        config.drift_compensation_max_abs_heading_error_deg = 8.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.02
        config.drift_compensation_crosswind_gain_deg_per_mps = 0.32
        config.drift_compensation_max_correction_deg = 5.0
        config.drift_compensation_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 320.0
        scenario.weather.wind_speed_kt = 12.0
        state = make_state(
            localizer_deviation_dots=-0.08,
            glideslope_deviation_dots=-0.2,
            yaw_deg=71.5,
            heading_error_deg=-3.6,
            lateral_deviation_m=31.0,
            distance_to_threshold_m=6400.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 0.0)
        self.assertEqual(controller.last_guidance["drift_compensation_reason"], "final_axis_priority")
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_final_axis_can_add_bounded_wind_feedforward(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 80.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.06
        config.final_axis_convergence_max_correction_deg = 4.0
        config.final_axis_convergence_blend_weight = 0.85
        config.final_axis_convergence_suppress_drift_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 9000.0
        config.drift_compensation_min_abs_lateral_m = 1.0
        config.drift_compensation_max_abs_lateral_m = 100.0
        config.drift_compensation_max_abs_heading_error_deg = 8.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.0
        config.drift_compensation_crosswind_gain_deg_per_mps = 0.32
        config.drift_compensation_max_correction_deg = 5.0
        config.drift_compensation_final_axis_feedforward_enabled = True
        config.drift_compensation_final_axis_feedforward_weight = 0.5
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 320.0
        scenario.weather.wind_speed_kt = 12.0
        state = make_state(
            localizer_deviation_dots=-0.08,
            glideslope_deviation_dots=-0.2,
            yaw_deg=71.5,
            heading_error_deg=-3.6,
            lateral_deviation_m=31.0,
            distance_to_threshold_m=6400.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        guidance = controller.last_guidance
        self.assertEqual(guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(guidance["drift_compensation_active"], 1.0)
        self.assertEqual(guidance["drift_compensation_reason"], "final_axis_feedforward")
        self.assertLess(guidance["drift_compensation_crosswind_correction_deg"], 0.0)
        self.assertLess(
            guidance["lateral_intercept_angle_deg"],
            guidance["final_axis_convergence_intercept_angle_deg"],
        )
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_geometric_intercept_can_add_wind_crab_feedforward(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_enabled = True
        config.geometric_lateral_sign = -1.0
        config.geometric_lateral_min_abs_lateral_m = 1.0
        config.geometric_lateral_min_abs_hdef_dots = math.inf
        config.geometric_lateral_lookahead_ratio = 1.0
        config.geometric_lateral_lookahead_min_m = 1000.0
        config.geometric_lateral_lookahead_max_m = 1000.0
        config.geometric_lateral_max_correction_deg = 12.0
        config.final_axis_convergence_enabled = False
        config.final_axis_hold_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 9000.0
        config.drift_compensation_min_abs_lateral_m = 1.0
        config.drift_compensation_max_abs_lateral_m = 1500.0
        config.drift_compensation_max_abs_heading_error_deg = 12.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.0
        config.drift_compensation_wind_triangle_enabled = True
        config.drift_compensation_wind_triangle_scale = 1.0
        config.drift_compensation_max_correction_deg = 4.0
        config.drift_compensation_geometric_wind_feedforward_enabled = True
        controller = TwoPidApproachController(config)
        controller.phase = "INTERCEPT"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 320.0
        scenario.weather.wind_speed_kt = 12.0
        state = make_state(
            localizer_deviation_dots=-0.2,
            glideslope_deviation_dots=0.0,
            yaw_deg=74.0,
            heading_error_deg=-1.0,
            lateral_deviation_m=100.0,
            distance_to_threshold_m=6400.0,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, scenario))

        guidance = controller.last_guidance
        self.assertEqual(guidance["lateral_guidance_source"], "geometric_wind_feedforward")
        self.assertEqual(guidance["drift_compensation_reason"], "geometric_wind_feedforward")
        self.assertEqual(guidance["drift_compensation_geometric_wind_feedforward_active"], 1.0)
        self.assertAlmostEqual(
            guidance["lateral_intercept_angle_deg"],
            guidance["geometric_lateral_intercept_angle_deg"]
            + guidance["drift_compensation_crosswind_correction_deg"],
            places=6,
        )
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_final_axis_convergence_captures_loc_while_gs_is_unarmed(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 6500.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 80.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 1.8
        config.final_axis_convergence_blend_weight = 0.42
        controller = TwoPidApproachController(config)
        controller.phase = "INTERCEPT"
        state = make_state(
            localizer_deviation_dots=0.25,
            glideslope_deviation_dots=1.1,
            yaw_deg=75.5,
            heading_error_deg=0.5,
            lateral_deviation_m=-34.0,
            distance_to_threshold_m=3100.0,
            ground_speed_mps=69.0,
            indicated_airspeed_mps=72.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_reason"], "active")
        self.assertTrue(math.isfinite(command.aileron_cmd_deg))

    def test_legacy_controller_final_axis_convergence_enforces_minimum_intercept_for_parallel_offset(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 90.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 7.0
        config.final_axis_convergence_min_correction_lateral_m = 35.0
        config.final_axis_convergence_min_correction_deg = 4.5
        config.final_axis_convergence_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            lateral_deviation_m=56.0,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_min_correction_applied"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_intercept_angle_deg"],
            -4.5,
        )

    def test_legacy_controller_final_axis_closure_boost_for_stalled_parallel_offset(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 90.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 8.0
        config.final_axis_convergence_min_correction_lateral_m = 35.0
        config.final_axis_convergence_min_correction_deg = 4.5
        config.final_axis_convergence_blend_weight = 1.0
        config.final_axis_convergence_closure_boost_enabled = True
        config.final_axis_convergence_closure_boost_min_lateral_m = 35.0
        config.final_axis_convergence_closure_boost_max_heading_error_deg = 4.0
        config.final_axis_convergence_closure_boost_min_rate_mps = 0.5
        config.final_axis_convergence_closure_boost_deg = 2.2
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=57.8, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_closure_boost_applied"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            0.2,
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_intercept_angle_deg"],
            -6.7,
        )

    def test_legacy_controller_final_axis_closure_boost_blocks_diverging_parallel_offset(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 90.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 8.0
        config.final_axis_convergence_min_correction_lateral_m = 35.0
        config.final_axis_convergence_min_correction_deg = 4.5
        config.final_axis_convergence_blend_weight = 1.0
        config.final_axis_convergence_closure_boost_enabled = True
        config.final_axis_convergence_closure_boost_min_lateral_m = 35.0
        config.final_axis_convergence_closure_boost_max_heading_error_deg = 4.0
        config.final_axis_convergence_closure_boost_min_rate_mps = 0.5
        config.final_axis_convergence_closure_boost_min_allowed_rate_mps = -0.05
        config.final_axis_convergence_closure_boost_deg = 2.2
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=57.8, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_closure_boost_applied"], 0.0)
        self.assertEqual(
            controller.last_guidance["final_axis_convergence_closure_boost_blocked_reason"],
            "diverging_lateral_error",
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            -0.2,
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_intercept_angle_deg"],
            -4.5,
        )

    def test_legacy_controller_final_axis_crossing_latch_relaxes_after_centerline_crossing(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 90.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 8.0
        config.final_axis_convergence_min_correction_lateral_m = 30.0
        config.final_axis_convergence_min_correction_deg = 4.5
        config.final_axis_convergence_blend_weight = 1.0
        config.final_axis_convergence_latch_enabled = True
        config.final_axis_convergence_latch_capture_lateral_m = 4.0
        config.final_axis_convergence_latch_capture_heading_error_deg = 2.0
        config.final_axis_convergence_latch_release_lateral_m = 18.0
        config.final_axis_convergence_latch_release_heading_error_deg = 7.0
        config.final_axis_convergence_latch_crossing_enabled = True
        config.final_axis_convergence_latch_crossing_min_lateral_m = 10.0
        config.final_axis_convergence_latch_crossing_max_lateral_m = 90.0
        config.final_axis_convergence_latch_crossing_max_heading_error_deg = 6.0
        config.final_axis_convergence_latch_crossing_release_lateral_m = 90.0
        config.final_axis_convergence_latch_crossing_release_heading_error_deg = 10.0
        config.final_axis_convergence_latched_max_correction_deg = 2.0
        config.final_axis_convergence_latched_min_correction_deg = 0.0
        config.final_axis_convergence_latched_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.03,
            glideslope_deviation_dots=-0.4,
            yaw_deg=75.1,
            heading_error_deg=0.2,
            distance_to_threshold_m=5000.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=-12.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_centerline_latched"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_centerline_latch_reason"], "crossing")
        self.assertEqual(controller.last_guidance["final_axis_convergence_crossing_latch_applied"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_min_correction_applied"], 0.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_latched_constraints_applied"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_intercept_angle_deg"],
            -2.0,
        )

    def test_legacy_controller_final_axis_crossing_latch_ignores_same_side_parallel_offset(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 9000.0
        config.final_axis_convergence_min_lateral_m = 2.0
        config.final_axis_convergence_max_lateral_m = 90.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.04
        config.final_axis_convergence_max_correction_deg = 8.0
        config.final_axis_convergence_min_correction_lateral_m = 30.0
        config.final_axis_convergence_min_correction_deg = 4.5
        config.final_axis_convergence_blend_weight = 1.0
        config.final_axis_convergence_latch_enabled = True
        config.final_axis_convergence_latch_crossing_enabled = True
        config.final_axis_convergence_latch_crossing_min_lateral_m = 10.0
        config.final_axis_convergence_latch_crossing_max_lateral_m = 90.0
        config.final_axis_convergence_latch_crossing_max_heading_error_deg = 6.0
        config.final_axis_convergence_latched_max_correction_deg = 2.0
        config.final_axis_convergence_latched_min_correction_deg = 0.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=57.8, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_convergence")
        self.assertEqual(controller.last_guidance["final_axis_convergence_centerline_latched"], 0.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_crossing_latch_applied"], 0.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_min_correction_applied"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_intercept_angle_deg"],
            -4.5,
        )

    def test_legacy_controller_final_axis_hold_overrides_slow_parallel_offset(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 9000.0
        config.drift_compensation_min_abs_lateral_m = 10.0
        config.drift_compensation_max_abs_lateral_m = 90.0
        config.drift_compensation_max_abs_heading_error_deg = 5.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.02
        config.drift_compensation_max_correction_deg = 2.0
        config.drift_compensation_blend_weight = 1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 4.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 4.0
        config.final_axis_hold_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=57.9, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_reason"], "active")
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            0.1,
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_intercept_angle_deg"],
            -4.0,
        )

    def test_legacy_controller_drift_compensation_shapes_lateral_gain_near_threshold(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 9000.0
        config.drift_compensation_min_abs_lateral_m = 0.0
        config.drift_compensation_max_abs_lateral_m = 90.0
        config.drift_compensation_max_abs_heading_error_deg = 10.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.02
        config.drift_compensation_shape_start_distance_m = 6500.0
        config.drift_compensation_shape_full_distance_m = 4000.0
        config.drift_compensation_near_lateral_gain_deg_per_m = 0.06
        config.drift_compensation_max_correction_deg = 4.0
        config.drift_compensation_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"

        controller.update(
            simulator_state_from_approach_state(
                make_state(
                    sim_time_s=20.0,
                    lateral_deviation_m=-20.0,
                    distance_to_threshold_m=5250.0,
                    localizer_deviation_dots=-0.16,
                    glideslope_deviation_dots=-0.4,
                    yaw_deg=75.0,
                    heading_error_deg=0.0,
                    ground_speed_mps=82.0,
                    indicated_airspeed_mps=78.0,
                ),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "drift_compensation")
        self.assertAlmostEqual(
            controller.last_guidance["drift_compensation_lateral_gain_deg_per_m"],
            0.04,
        )
        self.assertAlmostEqual(
            controller.last_guidance["drift_compensation_lateral_correction_deg"],
            0.8,
        )

    def test_drift_compensation_in_intercept_requires_explicit_opt_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.intercept_localizer_arm_dots = 0.01
        config.final_axis_convergence_enabled = False
        config.final_course_hold_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 22_000.0
        config.drift_compensation_min_abs_lateral_m = 0.0
        config.drift_compensation_max_abs_lateral_m = 120.0
        config.drift_compensation_max_abs_heading_error_deg = 12.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.0
        config.drift_compensation_wind_triangle_enabled = True
        config.drift_compensation_wind_triangle_scale = 1.0
        config.drift_compensation_max_correction_deg = 4.0
        config.drift_compensation_blend_weight = 1.0
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 89.47444793383525
        scenario.weather.wind_speed_kt = 13.539191936215953
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=20.0,
                lateral_deviation_m=-25.0,
                localizer_deviation_dots=-0.16,
                glideslope_deviation_dots=-0.4,
                yaw_deg=75.0,
                heading_error_deg=0.0,
                distance_to_threshold_m=20_000.0,
                ground_speed_mps=72.0,
                indicated_airspeed_mps=74.0,
            ),
            scenario,
        )

        disabled_controller = TwoPidApproachController(config)
        disabled_controller.phase = "INTERCEPT"
        disabled_controller.update(state)
        self.assertFalse(disabled_controller.last_guidance["drift_compensation_active"])
        self.assertEqual(disabled_controller.last_guidance["drift_compensation_reason"], "not_ready")

        config.drift_compensation_intercept_enabled = True
        enabled_controller = TwoPidApproachController(config)
        enabled_controller.phase = "INTERCEPT"
        enabled_controller.update(state)
        self.assertTrue(enabled_controller.last_guidance["drift_compensation_active"])
        self.assertEqual(enabled_controller.last_guidance["lateral_guidance_source"], "drift_compensation")
        self.assertTrue(math.isfinite(enabled_controller.last_guidance["drift_compensation_wind_triangle_crab_deg"]))

    def test_final_axis_hold_cross_track_capture_blends_after_physical_crab(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_convergence_enabled = False
        config.final_course_hold_enabled = False
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 22000.0
        config.drift_compensation_min_abs_lateral_m = 0.0
        config.drift_compensation_max_abs_lateral_m = 120.0
        config.drift_compensation_max_abs_heading_error_deg = 12.0
        config.drift_compensation_min_abs_crosswind_mps = 1.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.05
        config.drift_compensation_wind_triangle_enabled = True
        config.drift_compensation_wind_triangle_scale = 1.0
        config.drift_compensation_max_correction_deg = 4.0
        config.drift_compensation_blend_weight = 1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_suppress_drift_enabled = False
        config.final_axis_hold_distance_m = 6500.0
        config.final_axis_hold_min_lateral_m = 4.0
        config.final_axis_hold_max_lateral_m = 45.0
        config.final_axis_hold_max_heading_error_deg = 10.0
        config.final_axis_hold_min_closure_rate_mps = 0.5
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_crosswind_gain_deg_per_mps = 0.0
        config.final_axis_hold_heading_damping_gain = 0.12
        config.final_axis_hold_max_correction_deg = 4.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 0.65
        config.final_axis_hold_preserve_stronger_existing = False
        config.final_axis_hold_near_centerline_enabled = False
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_max_distance_m = 6500.0
        config.final_axis_hold_cross_track_min_lateral_m = 10.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 10.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.5
        config.final_axis_hold_cross_track_min_intercept_deg = 3.5
        config.final_axis_hold_cross_track_max_intercept_deg = 4.0
        config.final_axis_hold_cross_track_blend_weight = 0.70
        config.final_axis_hold_cross_track_heading_damping_scale = 0.50
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        scenario = ScenarioConfig()
        scenario.weather.wind_dir_deg = 89.47444793383525
        scenario.weather.wind_speed_kt = 13.539191936215953
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=20.0,
                lateral_deviation_m=-25.0,
                localizer_deviation_dots=-0.16,
                glideslope_deviation_dots=-0.4,
                yaw_deg=75.0,
                heading_error_deg=0.0,
                distance_to_threshold_m=5000.0,
                ground_speed_mps=72.0,
                indicated_airspeed_mps=74.0,
            ),
            scenario,
        )

        controller.update(state)
        controller.update(
            simulator_state_from_approach_state(
                make_state(
                    sim_time_s=21.0,
                    lateral_deviation_m=-25.0,
                    localizer_deviation_dots=-0.16,
                    glideslope_deviation_dots=-0.4,
                    yaw_deg=75.0,
                    heading_error_deg=0.0,
                    distance_to_threshold_m=4928.0,
                    ground_speed_mps=72.0,
                    indicated_airspeed_mps=74.0,
                ),
                scenario,
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_cross_track_convergence_active"], 1.0)
        self.assertGreater(
            controller.last_guidance["final_axis_hold_intercept_angle_deg"],
            controller.last_guidance["drift_compensation_intercept_angle_deg"],
        )

    def test_legacy_controller_final_axis_hold_can_suppress_drift_priority(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.drift_compensation_enabled = True
        config.drift_compensation_distance_m = 9000.0
        config.drift_compensation_min_abs_lateral_m = 10.0
        config.drift_compensation_max_abs_lateral_m = 90.0
        config.drift_compensation_max_abs_heading_error_deg = 5.0
        config.drift_compensation_lateral_gain_deg_per_m = 0.02
        config.drift_compensation_max_correction_deg = 2.0
        config.drift_compensation_blend_weight = 1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_suppress_drift_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 4.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 4.0
        config.final_axis_hold_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=57.9, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_reason"], "active")
        self.assertEqual(controller.last_guidance["drift_compensation_active"], 0.0)
        self.assertEqual(controller.last_guidance["drift_compensation_reason"], "final_axis_hold_priority")
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_intercept_angle_deg"],
            -4.0,
        )

    def test_legacy_controller_final_axis_hold_cross_track_convergence_enforces_minimum_when_parallel(
        self,
    ) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 5.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.02
        config.final_axis_hold_heading_damping_gain = 0.6
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_min_lateral_m = 45.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 5.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.4
        config.final_axis_hold_cross_track_min_intercept_deg = 4.5
        config.final_axis_hold_cross_track_max_intercept_deg = 5.5
        config.final_axis_hold_cross_track_blend_weight = 1.0
        config.final_axis_hold_cross_track_heading_damping_scale = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=78.0,
            heading_error_deg=-2.9,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=57.9, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_cross_track_convergence_active"], 1.0)
        self.assertEqual(
            controller.last_guidance["final_axis_hold_cross_track_convergence_reason"],
            "active",
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_cross_track_convergence_required_deg"],
            -4.5,
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_intercept_angle_deg"],
            -4.5,
        )

    def test_final_axis_hold_requires_explicit_intercept_opt_in(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.intercept_localizer_arm_dots = 0.01
        config.intercept_glideslope_arm_dots = 0.01
        config.final_axis_convergence_enabled = False
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 6500.0
        config.final_axis_hold_min_lateral_m = 5.0
        config.final_axis_hold_max_lateral_m = 45.0
        config.final_axis_hold_max_heading_error_deg = 8.0
        config.final_axis_hold_min_closure_rate_mps = 0.8
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_max_correction_deg = 3.5
        config.final_axis_hold_blend_weight = 0.7
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_max_distance_m = 6500.0
        config.final_axis_hold_cross_track_min_lateral_m = 5.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 8.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.8
        config.final_axis_hold_cross_track_min_intercept_deg = 2.5
        config.final_axis_hold_cross_track_max_intercept_deg = 3.5
        config.final_axis_hold_cross_track_blend_weight = 0.7
        state = simulator_state_from_approach_state(
            make_state(
                sim_time_s=20.0,
                lateral_deviation_m=20.0,
                localizer_deviation_dots=-0.16,
                glideslope_deviation_dots=-0.4,
                yaw_deg=76.0,
                heading_error_deg=-1.0,
                distance_to_threshold_m=5100.0,
                ground_speed_mps=82.0,
                indicated_airspeed_mps=78.0,
            ),
            ScenarioConfig(),
        )

        disabled_controller = TwoPidApproachController(config)
        disabled_controller.phase = "INTERCEPT"
        disabled_controller.update(state)
        self.assertEqual(disabled_controller.last_guidance["final_axis_hold_active"], 0.0)
        self.assertEqual(disabled_controller.last_guidance["final_axis_hold_reason"], "not_ready")

        config.final_axis_hold_intercept_enabled = True
        enabled_controller = TwoPidApproachController(config)
        enabled_controller.phase = "INTERCEPT"
        enabled_controller.update(state)
        self.assertEqual(enabled_controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(enabled_controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(enabled_controller.last_guidance["final_axis_hold_reason"], "active")

    def test_legacy_controller_final_axis_hold_cross_track_convergence_waits_before_distance_gate(
        self,
    ) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 5.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.02
        config.final_axis_hold_heading_damping_gain = 0.6
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_max_distance_m = 3000.0
        config.final_axis_hold_cross_track_min_lateral_m = 45.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 5.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.4
        config.final_axis_hold_cross_track_min_intercept_deg = 4.5
        config.final_axis_hold_cross_track_max_intercept_deg = 5.5
        config.final_axis_hold_cross_track_blend_weight = 1.0
        config.final_axis_hold_cross_track_heading_damping_scale = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=78.0,
            heading_error_deg=-2.9,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=57.9, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_cross_track_convergence_active"], 0.0)
        self.assertEqual(
            controller.last_guidance["final_axis_hold_cross_track_convergence_reason"],
            "distance_gate",
        )

    def test_legacy_controller_final_axis_hold_cross_track_convergence_activates_inside_distance_gate(
        self,
    ) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 5.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.02
        config.final_axis_hold_heading_damping_gain = 0.6
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_max_distance_m = 3000.0
        config.final_axis_hold_cross_track_min_lateral_m = 45.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 5.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.4
        config.final_axis_hold_cross_track_min_intercept_deg = 4.5
        config.final_axis_hold_cross_track_max_intercept_deg = 5.5
        config.final_axis_hold_cross_track_blend_weight = 1.0
        config.final_axis_hold_cross_track_heading_damping_scale = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=78.0,
            heading_error_deg=-2.9,
            distance_to_threshold_m=2500.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=57.9, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_cross_track_convergence_active"], 1.0)
        self.assertEqual(
            controller.last_guidance["final_axis_hold_cross_track_convergence_reason"],
            "active",
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_cross_track_convergence_required_deg"],
            -4.5,
        )

    def test_legacy_controller_final_axis_hold_cross_track_convergence_waits_when_closing(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 5.0
        config.final_axis_hold_min_closure_rate_mps = math.inf
        config.final_axis_hold_lateral_gain_deg_per_m = 0.02
        config.final_axis_hold_heading_damping_gain = 0.2
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_min_lateral_m = 45.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 5.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.4
        config.final_axis_hold_cross_track_min_intercept_deg = 4.5
        config.final_axis_hold_cross_track_max_intercept_deg = 5.5
        config.final_axis_hold_cross_track_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=78.0,
            heading_error_deg=-2.9,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=54.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_cross_track_convergence_active"], 0.0)
        self.assertEqual(
            controller.last_guidance["final_axis_hold_cross_track_convergence_reason"],
            "closing_fast_gate",
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            4.0,
        )

    def test_legacy_controller_final_axis_hold_parallel_crab_overrides_weak_parallel_offset(
        self,
    ) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 5.0
        config.final_axis_hold_min_closure_rate_mps = math.inf
        config.final_axis_hold_lateral_gain_deg_per_m = 0.02
        config.final_axis_hold_heading_damping_gain = 0.0
        config.final_axis_hold_max_correction_deg = 9.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_cross_track_convergence_enabled = True
        config.final_axis_hold_cross_track_min_lateral_m = 45.0
        config.final_axis_hold_cross_track_max_heading_error_deg = 5.0
        config.final_axis_hold_cross_track_min_closure_rate_mps = 0.4
        config.final_axis_hold_cross_track_min_intercept_deg = 4.5
        config.final_axis_hold_cross_track_max_intercept_deg = 5.5
        config.final_axis_hold_cross_track_blend_weight = 1.0
        config.final_axis_hold_parallel_crab_enabled = True
        config.final_axis_hold_parallel_crab_min_lateral_m = 45.0
        config.final_axis_hold_parallel_crab_max_heading_error_deg = 4.0
        config.final_axis_hold_parallel_crab_min_closure_rate_mps = 0.4
        config.final_axis_hold_parallel_crab_min_intercept_deg = 7.0
        config.final_axis_hold_parallel_crab_max_intercept_deg = 8.5
        config.final_axis_hold_parallel_crab_lateral_gain_deg_per_m = 0.03
        config.final_axis_hold_parallel_crab_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=77.0,
            heading_error_deg=2.0,
            distance_to_threshold_m=3600.0,
            ground_speed_mps=83.0,
            indicated_airspeed_mps=75.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=55.4, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=55.3, **common),
                ScenarioConfig(),
            )
        )

        expected_required = -(7.0 + (55.3 - 45.0) * 0.03)
        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_cross_track_convergence_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_parallel_crab_active"], 1.0)
        self.assertEqual(
            controller.last_guidance["final_axis_hold_parallel_crab_reason"],
            "active",
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_parallel_crab_required_deg"],
            expected_required,
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_intercept_angle_deg"],
            expected_required,
        )

    def test_legacy_controller_final_axis_hold_parallel_crab_waits_when_closing_fast(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 5.0
        config.final_axis_hold_min_closure_rate_mps = math.inf
        config.final_axis_hold_lateral_gain_deg_per_m = 0.02
        config.final_axis_hold_heading_damping_gain = 0.0
        config.final_axis_hold_max_correction_deg = 9.0
        config.final_axis_hold_min_correction_deg = 0.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_parallel_crab_enabled = True
        config.final_axis_hold_parallel_crab_min_lateral_m = 45.0
        config.final_axis_hold_parallel_crab_max_heading_error_deg = 4.0
        config.final_axis_hold_parallel_crab_min_closure_rate_mps = 0.4
        config.final_axis_hold_parallel_crab_min_intercept_deg = 7.0
        config.final_axis_hold_parallel_crab_max_intercept_deg = 8.5
        config.final_axis_hold_parallel_crab_lateral_gain_deg_per_m = 0.03
        config.final_axis_hold_parallel_crab_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=77.0,
            heading_error_deg=2.0,
            distance_to_threshold_m=3600.0,
            ground_speed_mps=83.0,
            indicated_airspeed_mps=75.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=55.4, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=52.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_parallel_crab_active"], 0.0)
        self.assertEqual(
            controller.last_guidance["final_axis_hold_parallel_crab_reason"],
            "closing_fast_gate",
        )

    def test_legacy_controller_final_axis_hold_waits_when_lateral_closes_fast(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 4.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 4.0
        config.final_axis_hold_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.16,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=58.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=54.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 0.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_reason"], "closing_fast_gate")
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            4.0,
        )

    def test_legacy_controller_final_axis_hold_near_centerline_antidrift_when_diverging(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 4.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 4.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_near_centerline_enabled = True
        config.final_axis_hold_near_centerline_max_lateral_m = 24.0
        config.final_axis_hold_near_centerline_min_divergence_rate_mps = 0.1
        config.final_axis_hold_near_centerline_max_correction_deg = 2.0
        config.final_axis_hold_near_centerline_min_correction_deg = 0.6
        config.final_axis_hold_near_centerline_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.03,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=8.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=10.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "final_axis_hold")
        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_reason"], "near_centerline_antidrift")
        self.assertEqual(controller.last_guidance["final_axis_hold_near_centerline_active"], 1.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            -2.0,
        )
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_hold_intercept_angle_deg"],
            -0.6,
        )

    def test_legacy_controller_final_axis_hold_near_centerline_waits_when_closing(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_axis_hold_enabled = True
        config.final_axis_hold_distance_m = 9000.0
        config.final_axis_hold_min_lateral_m = 25.0
        config.final_axis_hold_max_lateral_m = 90.0
        config.final_axis_hold_max_heading_error_deg = 4.0
        config.final_axis_hold_min_closure_rate_mps = 0.4
        config.final_axis_hold_lateral_gain_deg_per_m = 0.05
        config.final_axis_hold_max_correction_deg = 6.0
        config.final_axis_hold_min_correction_deg = 4.0
        config.final_axis_hold_blend_weight = 1.0
        config.final_axis_hold_near_centerline_enabled = True
        config.final_axis_hold_near_centerline_max_lateral_m = 24.0
        config.final_axis_hold_near_centerline_min_divergence_rate_mps = 0.1
        config.final_axis_hold_near_centerline_max_correction_deg = 2.0
        config.final_axis_hold_near_centerline_min_correction_deg = 0.6
        config.final_axis_hold_near_centerline_blend_weight = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        common = dict(
            localizer_deviation_dots=-0.03,
            glideslope_deviation_dots=-0.4,
            yaw_deg=74.8,
            heading_error_deg=-0.3,
            distance_to_threshold_m=5100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=20.0, lateral_deviation_m=12.0, **common),
                ScenarioConfig(),
            )
        )
        controller.update(
            simulator_state_from_approach_state(
                make_state(sim_time_s=21.0, lateral_deviation_m=10.0, **common),
                ScenarioConfig(),
            )
        )

        self.assertEqual(controller.last_guidance["final_axis_hold_active"], 0.0)
        self.assertEqual(controller.last_guidance["final_axis_hold_reason"], "small_lateral_gate")
        self.assertEqual(controller.last_guidance["final_axis_hold_near_centerline_active"], 0.0)
        self.assertAlmostEqual(
            controller.last_guidance["final_axis_convergence_lateral_closure_rate_mps"],
            2.0,
        )

    def test_legacy_controller_final_axis_convergence_waits_during_large_offset_capture(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.large_offset_lateral_enabled = True
        config.large_offset_lateral_capture_m = 500.0
        config.large_offset_lateral_release_m = 30.0
        config.large_offset_lateral_release_heading_error_deg = 2.0
        config.large_offset_lateral_release_localizer_dots = 0.12
        config.final_axis_convergence_enabled = True
        config.final_axis_convergence_distance_m = 7000.0
        config.final_axis_convergence_min_lateral_m = 12.0
        config.final_axis_convergence_max_lateral_m = 180.0
        config.final_axis_convergence_heading_error_deg = 8.0
        config.final_axis_convergence_gain_deg_per_m = 0.11
        config.final_axis_convergence_max_correction_deg = 7.5
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller._large_offset_latched = True
        controller._large_offset_initial_sign = 1.0
        state = make_state(
            localizer_deviation_dots=0.7,
            glideslope_deviation_dots=0.0,
            yaw_deg=78.0,
            heading_error_deg=3.0,
            lateral_deviation_m=-80.0,
            distance_to_threshold_m=4300.0,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=75.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["final_axis_convergence_active"], 0.0)
        self.assertEqual(controller.last_guidance["final_axis_convergence_reason"], "large_offset_active")

    def test_legacy_controller_final_course_hold_shapes_near_threshold_pull(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.geometric_lateral_sign = -1.0
        config.final_course_hold_enabled = True
        config.final_course_hold_distance_m = 8000.0
        config.final_course_hold_lateral_m = 200.0
        config.final_course_hold_hdef_dots = 1.0
        config.final_course_hold_heading_error_deg = 8.0
        config.final_course_hold_lateral_gain_deg_per_m = 0.06
        config.final_course_hold_heading_error_gain = 0.02
        config.final_course_hold_localizer_gain_deg_per_dot = 1.0
        config.final_course_hold_max_correction_deg = 5.0
        config.final_course_hold_blend_weight = 0.75
        config.final_course_hold_shape_start_distance_m = 3500.0
        config.final_course_hold_shape_full_distance_m = 800.0
        config.final_course_hold_near_lateral_gain_deg_per_m = 0.14
        config.final_course_hold_near_localizer_gain_deg_per_dot = 2.0
        config.final_course_hold_near_max_correction_deg = 9.0
        config.final_course_hold_near_blend_weight = 0.95

        far_controller = TwoPidApproachController(config)
        far_controller.phase = "APPROACH"
        far_state = make_state(
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.0,
            yaw_deg=76.0,
            heading_error_deg=1.0,
            lateral_deviation_m=-30.0,
            distance_to_threshold_m=5000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )
        far_controller.update(simulator_state_from_approach_state(far_state, ScenarioConfig()))

        near_controller = TwoPidApproachController(config)
        near_controller.phase = "APPROACH"
        near_state = make_state(
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.0,
            yaw_deg=76.0,
            heading_error_deg=1.0,
            lateral_deviation_m=-30.0,
            distance_to_threshold_m=1200.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )
        near_controller.update(simulator_state_from_approach_state(near_state, ScenarioConfig()))

        self.assertEqual(far_controller.last_guidance["final_course_hold_shape_factor"], 0.0)
        self.assertGreater(near_controller.last_guidance["final_course_hold_shape_factor"], 0.0)
        self.assertGreater(
            near_controller.last_guidance["final_course_hold_intercept_angle_deg"],
            far_controller.last_guidance["final_course_hold_intercept_angle_deg"],
        )
        self.assertGreater(near_controller.last_guidance["final_course_hold_lateral_correction_deg"], 0.0)

    def test_legacy_controller_final_lateral_relax_reduces_aligned_final_roll(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.max_roll_command_rate_deg_s = 999.0
        config.final_lateral_relax_distance_m = 1000.0
        config.final_lateral_relax_lateral_m = 80.0
        config.final_lateral_relax_hdef_dots = 0.5
        config.final_lateral_relax_heading_error_deg = 8.0
        config.final_lateral_relax_min_scale = 0.4
        config.final_lateral_relax_max_roll_deg = 3.0
        config.final_lateral_relax_max_roll_rate_deg_s = 1.4
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=0.2,
            glideslope_deviation_dots=0.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=30.0,
            distance_to_threshold_m=500.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["final_lateral_relax_active"], 1.0)
        self.assertEqual(controller.last_guidance["final_lateral_relax_reason"], "active")
        self.assertLess(
            abs(controller.last_guidance["lateral_roll_after_relax_cmd_deg"]),
            abs(controller.last_guidance["lateral_roll_raw_cmd_deg"]),
        )
        self.assertLessEqual(abs(command.aileron_cmd_deg), config.final_lateral_relax_max_roll_deg)
        self.assertAlmostEqual(controller.last_guidance["final_lateral_relax_roll_rate_deg_s"], 1.4)

    def test_legacy_controller_keeps_localizer_lateral_guidance_when_geometry_disabled(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.geometric_lateral_enabled = False
        config.localizer_lateral_sign = 1.0
        config.localizer_intercept_deg_per_dot = 6.0
        config.max_roll_command_rate_deg_s = 999.0
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=-2.5,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=3400.0,
            distance_to_threshold_m=20000.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["lateral_guidance_source"], "localizer")
        self.assertEqual(controller.last_guidance["geometric_lateral_active"], 0.0)
        self.assertAlmostEqual(controller.last_guidance["lateral_intercept_angle_deg"], -15.0)

    def test_legacy_controller_enters_flare_near_ground(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        controller = TwoPidApproachController(config)
        # This test is about the flare law itself, not the preceding capture
        # gate.  Put the controller into its normal final-approach phase.
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=100.0,
            radio_altitude_m=10.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=-2.8,
            pitch_deg=0.5,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "FLARE")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "flare_vs_hold")
        self.assertEqual(command.throttle_left_norm, config.throttle_min)
        self.assertEqual(command.airbrake_cmd_mm, 0.0)

    def test_legacy_flare_recovers_from_preceding_nose_down_command(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.flare_radio_altitude_m = 15.0
        config.flare_min_pitch_command_deg = 0.35
        config.flare_pitch_recovery_rate_deg_s = 2.4
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller._last_pitch_cmd_deg = -2.0
        controller._last_sim_time_s = 1.8
        state = make_state(
            sim_time_s=2.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=100.0,
            radio_altitude_m=14.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=-2.8,
            pitch_deg=0.5,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "FLARE")
        self.assertEqual(controller.last_guidance["flare_pitch_recovery_rate_active"], 1.0)
        self.assertGreaterEqual(controller.last_guidance["pitch_raw_cmd_deg"], 0.35)
        # max_dt_s caps this first transition to 0.2 s: 2.4 deg/s gives a
        # bounded 0.48 deg recovery, rather than the normal 0.17 deg/s step.
        self.assertGreater(command.elevator_cmd_g, -1.6)

    def test_flare_roundout_profile_has_nose_up_recovery_guard(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "flare_roundout_v1"
            / "pid_ils_strict_flare_roundout_v1.json"
        )
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller._last_pitch_cmd_deg = -2.0
        controller._last_sim_time_s = 1.8
        state = make_state(
            sim_time_s=2.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=100.0,
            radio_altitude_m=11.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=-2.8,
            pitch_deg=0.5,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "FLARE")
        self.assertGreaterEqual(controller.last_guidance["pitch_raw_cmd_deg"], 0.35)
        self.assertEqual(controller.last_guidance["flare_pitch_recovery_rate_active"], 1.0)
        self.assertGreater(command.elevator_cmd_g, -1.6)

    def test_flare_roundout_v2_has_positive_pitch_before_touchdown(self) -> None:
        config = load_config(
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "flare_roundout_v2"
            / "pid_ils_strict_flare_roundout_v2.json"
        )
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        controller._last_pitch_cmd_deg = -1.5
        controller._last_sim_time_s = 1.8

        for sim_time_s, radio_altitude_m, vertical_speed_mps in (
            (2.0, 25.0, -4.0),
            (2.2, 12.0, -3.0),
            (2.4, 5.0, -2.5),
        ):
            state = make_state(
                sim_time_s=sim_time_s,
                localizer_deviation_dots=0.0,
                glideslope_deviation_dots=0.0,
                lateral_deviation_m=0.0,
                heading_error_deg=0.0,
                yaw_deg=75.074,
                distance_to_threshold_m=0.0,
                radio_altitude_m=radio_altitude_m,
                ground_speed_mps=78.0,
                indicated_airspeed_mps=78.0,
                vertical_speed_mps=vertical_speed_mps,
                pitch_deg=0.0,
            )
            controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "FLARE")
        self.assertGreater(controller.last_guidance["flare_target_vs_mps"], -1.0)
        self.assertGreater(controller._last_pitch_cmd_deg, 0.0)

    def test_legacy_controller_does_not_flare_too_far_before_threshold_when_gated(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.flare_max_distance_to_threshold_m = 750.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=1200.0,
            radio_altitude_m=20.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=-2.8,
            pitch_deg=0.5,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")
        self.assertNotEqual(controller.last_guidance["vertical_guidance_mode"], "flare_vs_hold")

    def test_legacy_controller_rollout_commands_idle_and_spoilers(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=0.0,
            radio_altitude_m=0.5,
            ground_speed_mps=65.0,
            indicated_airspeed_mps=65.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())
        sim_state.weight_on_wheels = 1

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "ROLLOUT")
        self.assertEqual(controller.last_guidance["vertical_guidance_mode"], "rollout")
        self.assertEqual(command.throttle_left_norm, 0.0)
        self.assertEqual(command.airbrake_cmd_mm, config.rollout_airbrake_cmd_mm)

    def test_legacy_controller_does_not_rollout_too_far_before_threshold_when_gated(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.rollout_max_distance_before_threshold_m = 150.0
        config.flare_max_distance_to_threshold_m = 750.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = make_state(
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.074,
            distance_to_threshold_m=1000.0,
            radio_altitude_m=0.5,
            ground_speed_mps=65.0,
            indicated_airspeed_mps=65.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())
        sim_state.weight_on_wheels = 1

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")
        self.assertNotEqual(controller.last_guidance["vertical_guidance_mode"], "rollout")
        self.assertLess(command.airbrake_cmd_mm, config.rollout_airbrake_cmd_mm)

    def test_quality_detector_flags_pre_threshold_wow_outside_tolerance(self) -> None:
        records = [
            {"state": {"weight_on_wheels": False, "distance_to_threshold_m": 1000.0}},
            {"state": {"weight_on_wheels": True, "distance_to_threshold_m": 500.0}},
            {"state": {"weight_on_wheels": False, "distance_to_threshold_m": 0.0}},
        ]

        self.assertIs(_first_wow_before_threshold(records, 2), records[1])

    def test_quality_detector_allows_wow_inside_threshold_tolerance(self) -> None:
        records = [
            {"state": {"weight_on_wheels": True, "distance_to_threshold_m": 50.0}},
            {"state": {"weight_on_wheels": False, "distance_to_threshold_m": 0.0}},
        ]

        self.assertIsNone(_first_wow_before_threshold(records, 1))

    def test_signed_distance_preserves_before_and_after_threshold_positions(self) -> None:
        scenario = {
            "approach": {
                "threshold_lat_deg": 55.0,
                "threshold_lon_deg": 37.0,
                "runway_heading_deg": 0.0,
            }
        }

        before_threshold = _signed_distance_to_threshold_m(
            {"lat_deg": 54.999, "lon_deg": 37.0}, scenario
        )
        after_threshold = _signed_distance_to_threshold_m(
            {"lat_deg": 55.001, "lon_deg": 37.0}, scenario
        )

        self.assertGreater(before_threshold, 100.0)
        self.assertLess(after_threshold, -100.0)

    def test_threshold_quality_uses_airborne_sample_before_geographic_threshold(self) -> None:
        scenario = {
            "approach": {
                "threshold_lat_deg": 55.0,
                "threshold_lon_deg": 37.0,
                "runway_heading_deg": 0.0,
            }
        }
        before = {
            "state": {
                "lat_deg": 54.99999,
                "lon_deg": 37.0,
                "distance_to_threshold_m": 1.2,
                "weight_on_wheels": False,
            }
        }
        after = {
            "state": {
                "lat_deg": 55.0003,
                "lon_deg": 37.0,
                "distance_to_threshold_m": 0.0,
                "weight_on_wheels": False,
            }
        }

        self.assertIs(_closest_airborne_prethreshold([before, after], scenario), before)

    def test_collector_stops_after_near_threshold_touchdown_even_before_threshold_seen(self) -> None:
        self.assertTrue(_touchdown_stop_candidate(130.0, 547.0, 0.3, 1, 120.0))
        self.assertFalse(_touchdown_stop_candidate(130.0, 1200.0, 0.3, 1, 120.0))
        self.assertFalse(_touchdown_stop_candidate(130.0, 547.0, 40.0, 1, 120.0))
        self.assertFalse(_touchdown_stop_candidate(90.0, 547.0, 0.3, 1, 120.0))

    def test_quality_detector_records_post_spawn_energy_state(self) -> None:
        scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
        records = [
            {
                "seq": 42,
                "phase": "APPROACH",
                "state": {
                    "distance_to_threshold_m": 22250.0,
                    "radio_altitude_m": 1100.0,
                    "baro_altitude_m": 1280.0,
                    "ias_mps": 77.0,
                    "ground_speed_mps": 80.0,
                    "vertical_speed_mps": -3.0,
                    "pitch_deg": 2.0,
                    "roll_deg": -1.0,
                    "heading_deg": 75.0,
                    "weight_on_wheels": False,
                },
                "errors": {"real_geometric_error_m": -12.0, "heading_deg": 1.5},
            }
        ]

        post_spawn = _post_spawn_state(records, scenario)

        self.assertIsNotNone(post_spawn)
        assert post_spawn is not None
        self.assertEqual(post_spawn["record_seq"], 42)
        self.assertAlmostEqual(post_spawn["expected_distance_to_threshold_m"], 22224.0)
        self.assertAlmostEqual(post_spawn["distance_error_abs_m"], 26.0)
        self.assertAlmostEqual(post_spawn["ias_kt"], 149.67568)
        self.assertLess(post_spawn["ias_error_abs_kt"], 1.0)
        self.assertAlmostEqual(post_spawn["vertical_speed_mps"], -3.0)

    def test_quality_detector_skips_startup_speed_transient(self) -> None:
        scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
        records = [
            {
                "seq": 1,
                "phase": "STARTUP_STABILIZE",
                "state": {"ias_mps": 30.0, "weight_on_wheels": False},
                "errors": {},
            },
            {
                "seq": 2,
                "phase": "INTERCEPT",
                "state": {
                    "distance_to_threshold_m": 22_000.0,
                    "ias_mps": 76.0,
                    "ground_speed_mps": 78.0,
                    "weight_on_wheels": False,
                },
                "errors": {},
            },
        ]

        post_spawn = _post_spawn_state(records, scenario)

        self.assertIsNotNone(post_spawn)
        assert post_spawn is not None
        self.assertEqual(post_spawn["record_seq"], 2)
        self.assertEqual(post_spawn["selection_reason"], "first_stable_airborne_packet")
        self.assertEqual(post_spawn["transient_records_skipped"], 1)
        self.assertGreater(post_spawn["ias_kt"], 140.0)

    def test_quality_detector_prefers_collector_admission_packet(self) -> None:
        from scripts.check_xppython_collection import _admitted_post_spawn_state

        scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
        selected_packet = {
            "sequence": 42,
            "phase": "STARTUP_STABILIZE",
            "distance_to_threshold_m": 22_200.0,
            "ias_mps": 77.0,
            "ground_speed_mps": 80.0,
            "vertical_speed_mps": -3.5,
            "pitch_deg": 2.0,
            "roll_deg": 0.5,
            "heading_deg": 75.0,
            "heading_error_deg": 0.2,
            "weight_on_wheels": False,
        }
        with tempfile.TemporaryDirectory() as tmp:
            scenario_dir = Path(tmp)
            (scenario_dir / "post_spawn_attempts.json").write_text(
                json.dumps(
                    [
                        {
                            "post_spawn_precheck": {
                                "ok": True,
                                "selected_packet": selected_packet,
                                "packet_selection": {"selected_packet_index": 3},
                                "stability": {
                                    "tail_packet_count": 6,
                                    "max_abs_vertical_speed_mps": 4.0,
                                    "max_abs_pitch_deg": 2.5,
                                },
                                "telemetry": {
                                    "packets": [
                                        {"phase": "STARTUP_STABILIZE", "ias_mps": 76.7},
                                        {"phase": "STARTUP_STABILIZE", "ias_mps": 76.8},
                                        {"phase": "STARTUP_STABILIZE", "ias_mps": 76.9},
                                        {"phase": "STARTUP_STABILIZE", "ias_mps": 77.0},
                                        {"phase": "STARTUP_STABILIZE", "ias_mps": 76.8},
                                        {"phase": "STARTUP_STABILIZE", "ias_mps": 76.9},
                                    ]
                                },
                            }
                        }
                    ]
                ),
                encoding="utf-8",
            )
            post_spawn = _admitted_post_spawn_state(scenario_dir, scenario)

        self.assertIsNotNone(post_spawn)
        assert post_spawn is not None
        self.assertEqual(post_spawn["selection_reason"], "collector_admission_selected_packet")
        self.assertEqual(post_spawn["record_seq"], 42)
        self.assertEqual(post_spawn["transient_records_skipped"], 3)
        self.assertAlmostEqual(post_spawn["distance_error_abs_m"], 24.0)
        self.assertEqual(post_spawn["ias_quality_source"], "stable_handoff_tail")
        self.assertAlmostEqual(post_spawn["ias_kt"], 149.481296)
        self.assertAlmostEqual(post_spawn["window_min_ias_kt"], 149.092528)
        self.assertAlmostEqual(post_spawn["ias_error_abs_kt"], 0.907472)

    def test_quality_detector_uses_admission_tail_for_vertical_speed(self) -> None:
        from scripts.check_xppython_collection import _post_spawn_abs_vertical_speed_for_quality

        value, source = _post_spawn_abs_vertical_speed_for_quality(
            {
                "collector_admission": True,
                "vertical_speed_mps": -8.8,
                "window_max_abs_vertical_speed_mps": 3.2,
            }
        )

        self.assertEqual(value, 3.2)
        self.assertEqual(source, "collector_admission_tail")

    def test_quality_detector_post_spawn_energy_state_exposes_bad_start(self) -> None:
        scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
        records = [
            {
                "seq": 99,
                "phase": "APPROACH",
                "state": {
                    "distance_to_threshold_m": 17000.0,
                    "radio_altitude_m": 800.0,
                    "baro_altitude_m": 980.0,
                    "ias_mps": 38.0,
                    "ground_speed_mps": 80.0,
                    "vertical_speed_mps": -13.5,
                    "pitch_deg": 1.0,
                    "roll_deg": 0.0,
                    "weight_on_wheels": False,
                },
                "errors": {"real_geometric_error_m": -100.0, "heading_deg": 0.0},
            }
        ]

        post_spawn = _post_spawn_state(records, scenario)

        self.assertIsNotNone(post_spawn)
        assert post_spawn is not None
        self.assertGreater(post_spawn["distance_error_abs_m"], 5000.0)
        self.assertLess(post_spawn["ias_kt"], 85.0)
        self.assertGreater(post_spawn["ias_error_abs_kt"], 65.0)
        self.assertLess(post_spawn["vertical_speed_mps"], -12.0)

    def test_quality_detector_accepts_loc_invalid_with_geometric_lateral_window(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario_dir = Path(tmp)
            (scenario_dir / "scenario.json").write_text(
                json.dumps({"faults": {"enabled": ["loc_invalid"]}}),
                encoding="utf-8",
            )
            lines = []
            for index in range(121):
                distance_m = max(0.0, 12000.0 - index * 100.0)
                lines.append(
                    "seq={seq:06d} phase=APPROACH src=127.0.0.1:50000 "
                    "vdef=+0.000 hdef=+nan pitch_cmd=-1.000 roll_cmd=+0.200 "
                    "thr=0.15 airbr=0.0 sbr_cmd=0.00 vg=geometric fg=0 lig=0 "
                    "ref=200m gerr=+0m ra=27.0m baro=210.0m ias=75.0m/s "
                    "gs=76.0m/s vs=-2.5m/s pitch=1.0 roll=0.0 hdg=75.1 "
                    "hdg_err=+0.2 wow=0 latdev=+9.0m dist={dist:.1f}m".format(
                        seq=index + 1,
                        dist=distance_m,
                    )
                )
            (scenario_dir / "controller_stdout.txt").write_text("\n".join(lines), encoding="utf-8")

            report = check_scenario(scenario_dir, geometric_bias_m=0.0)

        self.assertTrue(report["accepted"])
        self.assertNotIn("threshold_localizer_out_of_window", report["flags"])
        self.assertAlmostEqual(report["threshold"]["lateral_deviation_m"], 9.0)

    def test_quality_detector_rejects_loc_invalid_outside_geometric_lateral_window(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario_dir = Path(tmp)
            (scenario_dir / "scenario.json").write_text(
                json.dumps({"faults": {"enabled": ["loc_invalid"]}}),
                encoding="utf-8",
            )
            lines = []
            for index in range(121):
                distance_m = max(0.0, 12000.0 - index * 100.0)
                lines.append(
                    "seq={seq:06d} phase=APPROACH src=127.0.0.1:50000 "
                    "vdef=+0.000 hdef=+nan pitch_cmd=-1.000 roll_cmd=+0.200 "
                    "thr=0.15 airbr=0.0 sbr_cmd=0.00 vg=geometric fg=0 lig=0 "
                    "ref=200m gerr=+0m ra=27.0m baro=210.0m ias=75.0m/s "
                    "gs=76.0m/s vs=-2.5m/s pitch=1.0 roll=0.0 hdg=75.1 "
                    "hdg_err=+0.2 wow=0 latdev=+31.0m dist={dist:.1f}m".format(
                        seq=index + 1,
                        dist=distance_m,
                    )
                )
            (scenario_dir / "controller_stdout.txt").write_text("\n".join(lines), encoding="utf-8")

            report = check_scenario(scenario_dir, geometric_bias_m=0.0)

        self.assertFalse(report["accepted"])
        self.assertIn("threshold_lateral_deviation_out_of_window", report["flags"])

    def test_quality_detector_rejects_valid_loc_when_lateral_deviation_is_large(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario_dir = Path(tmp)
            (scenario_dir / "scenario.json").write_text(json.dumps({"faults": {"enabled": []}}), encoding="utf-8")
            lines = []
            for index in range(121):
                distance_m = max(0.0, 12000.0 - index * 100.0)
                lines.append(
                    "seq={seq:06d} phase=APPROACH src=127.0.0.1:50000 "
                    "vdef=+0.000 hdef=+0.200 pitch_cmd=-1.000 roll_cmd=+0.200 "
                    "thr=0.15 airbr=0.0 sbr_cmd=0.00 vg=geometric fg=0 lig=0 "
                    "ref=200m gerr=+0m ra=27.0m baro=210.0m ias=75.0m/s "
                    "gs=76.0m/s vs=-2.5m/s pitch=1.0 roll=0.0 hdg=75.1 "
                    "hdg_err=+0.2 wow=0 latdev=+67.8m dist={dist:.1f}m".format(
                        seq=index + 1,
                        dist=distance_m,
                    )
                )
            (scenario_dir / "controller_stdout.txt").write_text("\n".join(lines), encoding="utf-8")

            report = check_scenario(scenario_dir, geometric_bias_m=0.0)

        self.assertFalse(report["accepted"])
        self.assertIn("threshold_lateral_deviation_out_of_window", report["flags"])
        self.assertNotIn("threshold_localizer_out_of_window", report["flags"])

    def test_collect_post_spawn_precheck_accepts_comparable_energy(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            config_path = Path(tmp) / "controller.json"
            config_path.write_text(
                json.dumps({"udp": {"state_bind_ip": "0.0.0.0", "state_bind_port": 50121}}),
                encoding="utf-8",
            )
            scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
            packet = {
                "sequence": 10,
                "distance_to_threshold_m": 22224.0,
                "radio_altitude_m": 1100.0,
                "ias_mps": 77.0,
                "ground_speed_mps": 79.0,
                "vertical_speed_mps": -2.0,
                "pitch_deg": 1.0,
                "roll_deg": 0.0,
                "weight_on_wheels": False,
            }
            with patch(
                "scripts.collect_xppython_scenarios.probe_telemetry",
                return_value={"ok": True, "bind": "0.0.0.0:50121", "last_packet": packet},
            ):
                result = _post_spawn_precheck(
                    scenario,
                    config_path,
                    timeout_s=1.0,
                    min_packets=1,
                    max_ias_error_kt=35.0,
                    min_ias_kt=110.0,
                    max_abs_vs_mps=10.0,
                    max_distance_error_m=2500.0,
                )

            self.assertTrue(result["ok"])
            self.assertEqual(result["violations"], [])
            self.assertLess(result["checks"]["ias_error_abs_kt"], 1.0)

    def test_spawn_plugin_version_contract_rejects_stale_runtime(self) -> None:
        contract = spawn_plugin_version_contract(
            {"ok": True, "version": "vudp-20260629"},
            "vudp-20260710-spawn-stable",
        )

        self.assertFalse(contract["ok"])
        self.assertEqual(contract["reason"], "spawn_plugin_version_mismatch")
        self.assertEqual(contract["actual_version"], "vudp-20260629")

    def test_expected_spawn_plugin_version_reads_source_constant(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            source_path = Path(tmp) / "spawn.py"
            source_path.write_text('PLUGIN_VERSION = "test-version"\n', encoding="utf-8")

            self.assertEqual(expected_spawn_plugin_version(source_path), "test-version")

    def test_collect_post_spawn_precheck_rejects_low_ias_start(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            config_path = Path(tmp) / "controller.json"
            config_path.write_text(
                json.dumps({"udp": {"state_bind_ip": "0.0.0.0", "state_bind_port": 50121}}),
                encoding="utf-8",
            )
            scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
            packet = {
                "sequence": 11,
                "distance_to_threshold_m": 22224.0,
                "radio_altitude_m": 1100.0,
                "ias_mps": 48.7,
                "ground_speed_mps": 79.0,
                "vertical_speed_mps": -2.0,
                "pitch_deg": 1.0,
                "roll_deg": 0.0,
                "weight_on_wheels": False,
            }
            with patch(
                "scripts.collect_xppython_scenarios.probe_telemetry",
                return_value={"ok": True, "bind": "0.0.0.0:50121", "last_packet": packet},
            ):
                result = _post_spawn_precheck(
                    scenario,
                    config_path,
                    timeout_s=1.0,
                    min_packets=1,
                    max_ias_error_kt=35.0,
                    min_ias_kt=110.0,
                    max_abs_vs_mps=10.0,
                    max_distance_error_m=2500.0,
                )

            self.assertFalse(result["ok"])
            self.assertIn("post_spawn_ias_mismatch", result["violations"])
            self.assertLess(result["checks"]["ias_kt"], 110.0)

    def test_collect_post_spawn_precheck_selects_best_packet_from_probe_window(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            config_path = Path(tmp) / "controller.json"
            config_path.write_text(
                json.dumps({"udp": {"state_bind_ip": "0.0.0.0", "state_bind_port": 50121}}),
                encoding="utf-8",
            )
            scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
            valid_packet = {
                "sequence": 20,
                "distance_to_threshold_m": 22224.0,
                "radio_altitude_m": 1100.0,
                "ias_mps": 77.0,
                "ground_speed_mps": 79.0,
                "vertical_speed_mps": -2.0,
                "pitch_deg": 1.0,
                "roll_deg": 0.0,
                "weight_on_wheels": False,
            }
            stale_packet = {
                "sequence": 21,
                "distance_to_threshold_m": 7200.0,
                "radio_altitude_m": 1100.0,
                "ias_mps": 0.9,
                "ground_speed_mps": 79.0,
                "vertical_speed_mps": 0.0,
                "pitch_deg": 0.0,
                "roll_deg": 0.0,
                "weight_on_wheels": False,
            }
            with patch(
                "scripts.collect_xppython_scenarios.probe_telemetry",
                return_value={
                    "ok": True,
                    "bind": "0.0.0.0:50121",
                    "last_packet": stale_packet,
                    "packets": [valid_packet, stale_packet],
                },
            ):
                result = _post_spawn_precheck(
                    scenario,
                    config_path,
                    timeout_s=1.0,
                    min_packets=1,
                    max_ias_error_kt=35.0,
                    min_ias_kt=110.0,
                    max_abs_vs_mps=10.0,
                    max_distance_error_m=2500.0,
                )

            self.assertTrue(result["ok"])
            self.assertEqual(result["violations"], [])
            self.assertEqual(result["checks"]["sequence"], 20)
            self.assertEqual(result["packet_selection"]["selected_packet_index"], 0)
            self.assertLess(result["checks"]["ias_error_abs_kt"], 1.0)

    def test_collect_post_spawn_precheck_rejects_unstable_tail_after_valid_packet(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            config_path = Path(tmp) / "controller.json"
            config_path.write_text(
                json.dumps({"udp": {"state_bind_ip": "0.0.0.0", "state_bind_port": 50121}}),
                encoding="utf-8",
            )
            scenario = {"spawn_distance_nm": 12.0, "initial_speed_kt": 150.0}
            stable_packet = {
                "sequence": 30,
                "distance_to_threshold_m": 22224.0,
                "ias_mps": 77.0,
                "vertical_speed_mps": -2.0,
                "pitch_deg": 1.0,
                "weight_on_wheels": False,
            }
            unstable_packet = {**stable_packet, "sequence": 31, "vertical_speed_mps": -11.0, "pitch_deg": 8.0}
            with patch(
                "scripts.collect_xppython_scenarios.probe_telemetry",
                return_value={"ok": True, "bind": "0.0.0.0:50121", "packets": [stable_packet, unstable_packet]},
            ):
                result = _post_spawn_precheck(
                    scenario,
                    config_path,
                    timeout_s=1.0,
                    min_packets=2,
                    max_ias_error_kt=35.0,
                    min_ias_kt=110.0,
                    max_abs_vs_mps=10.0,
                    max_distance_error_m=2500.0,
                    max_abs_pitch_deg=6.0,
                )

            self.assertFalse(result["ok"])
            self.assertIn("post_spawn_tail_vertical_speed_unstable", result["violations"])
            self.assertIn("post_spawn_tail_pitch_unstable", result["violations"])
            self.assertEqual(result["stability"]["tail_packet_count"], 2)

    def test_collect_health_check_reports_first_minute_warning_without_abort_semantics(self) -> None:
        snapshot = _controller_snapshot_from_pairs(
            {
                "seq": "77",
                "phase": "INTERCEPT",
                "dist": "18000m",
                "ra": "900m",
                "ias": "75.0m/s",
                "gs": "76.0m/s",
                "vs": "-4.0m/s",
                "hdef": "-2.500",
                "gerr": "+40m",
                "lg": "geometry",
                "li": "+24.0",
                "lti": "-15.0",
                "gli": "+24.0",
                "glk": "2400",
                "fch": "1",
                "fchr": "active",
                "fchc": "+3.2",
                "fchb": "0.55",
                "fax": "1",
                "faxr": "active",
                "faxc": "+4.1",
                "faxb": "0.82",
                "faxp": "+2.9",
                "flr": "1",
                "flrs": "0.37",
                "fpr": "1",
                "hdg_err": "-18.0",
                "wow": "0",
            },
            elapsed_after_spawn_s=60.4,
        )

        report = _health_check_report(
            snapshot,
            min_distance_m=2500.0,
            max_abs_hdef=1.2,
            max_abs_gerr_m=85.0,
            min_ias_mps=58.0,
            max_ias_mps=92.0,
            max_abs_vs_mps=14.0,
        )

        self.assertFalse(report["ok"])
        self.assertIn("hdef_abs_ge_1.2_dot", report["warnings"])
        self.assertAlmostEqual(report["snapshot"]["ias_kt"], 75.0 * 1.94384)
        self.assertTrue(report["snapshot"]["final_lateral_relax_active"])
        self.assertAlmostEqual(report["snapshot"]["final_lateral_relax_scale"], 0.37)
        self.assertTrue(report["snapshot"]["final_pitch_relax_active"])
        self.assertEqual(report["snapshot"]["phase"], "INTERCEPT")
        self.assertEqual(report["snapshot"]["lateral_guidance_source"], "geometry")
        self.assertAlmostEqual(report["snapshot"]["geometric_lateral_lookahead_m"], 2400.0)
        self.assertTrue(report["snapshot"]["final_course_hold_active"])
        self.assertEqual(report["snapshot"]["final_course_hold_reason"], "active")
        self.assertAlmostEqual(report["snapshot"]["final_course_hold_intercept_angle_deg"], 3.2)
        self.assertAlmostEqual(report["snapshot"]["final_course_hold_blend_weight"], 0.55)
        self.assertTrue(report["snapshot"]["final_axis_convergence_active"])
        self.assertEqual(report["snapshot"]["final_axis_convergence_reason"], "active")
        self.assertAlmostEqual(report["snapshot"]["final_axis_convergence_intercept_angle_deg"], 4.1)
        self.assertAlmostEqual(report["snapshot"]["final_axis_convergence_blend_weight"], 0.82)
        self.assertAlmostEqual(report["snapshot"]["final_axis_convergence_pre_intercept_angle_deg"], 2.9)

    def test_collect_health_check_accepts_stable_first_minute_snapshot(self) -> None:
        report = _health_check_report(
            {
                "elapsed_after_spawn_s": 61.0,
                "distance_to_threshold_m": 16000.0,
                "localizer_dots": 0.45,
                "geometric_error_m": -20.0,
                "ias_mps": 76.0,
                "vertical_speed_mps": -3.6,
                "weight_on_wheels": False,
            },
            min_distance_m=2500.0,
            max_abs_hdef=1.2,
            max_abs_gerr_m=85.0,
            min_ias_mps=58.0,
            max_ias_mps=92.0,
            max_abs_vs_mps=14.0,
        )

        self.assertTrue(report["ok"])
        self.assertEqual(report["warnings"], [])

    def test_early_reject_allows_large_lateral_progress_despite_saturated_localizer(self) -> None:
        reason = _early_reject_reason(
            elapsed_after_spawn_s=60.0,
            distance_m=16000.0,
            radio_altitude_m=800.0,
            ground_speed_mps=78.0,
            wow=0,
            hdef_dots=-2.5,
            gerr_m=5.0,
            lateral_deviation_m=1200.0,
            initial_lateral_deviation_m=2000.0,
            ias_mps=78.0,
            vertical_speed_mps=-4.0,
            early_reject_after_s=60.0,
            early_reject_min_distance_m=2500.0,
            early_reject_max_abs_hdef=1.2,
            early_reject_max_abs_gerr_m=85.0,
            early_reject_min_ias_mps=58.0,
            early_reject_max_ias_mps=92.0,
            early_reject_max_abs_vs_mps=14.0,
            early_reject_large_lateral_min_start_m=1000.0,
            early_reject_large_lateral_min_progress_ratio=0.30,
        )

        self.assertIsNone(reason)

    def test_early_reject_stops_explicit_lateral_divergence(self) -> None:
        reason = _early_reject_reason(
            elapsed_after_spawn_s=60.0,
            distance_m=19000.0,
            radio_altitude_m=1000.0,
            ground_speed_mps=78.0,
            wow=0,
            hdef_dots=0.1,
            gerr_m=-20.0,
            lateral_deviation_m=112.0,
            initial_lateral_deviation_m=-13.0,
            ias_mps=79.0,
            vertical_speed_mps=-4.0,
            early_reject_after_s=60.0,
            early_reject_min_distance_m=3000.0,
            early_reject_max_distance_m=22000.0,
            early_reject_max_abs_hdef=1.2,
            early_reject_max_abs_gerr_m=85.0,
            early_reject_min_ias_mps=58.0,
            early_reject_max_ias_mps=92.0,
            early_reject_max_abs_vs_mps=14.0,
            early_reject_max_abs_latdev_m=75.0,
            early_reject_large_lateral_min_start_m=0.0,
            early_reject_large_lateral_min_progress_ratio=0.0,
        )

        self.assertEqual(reason, "early_reject:latdev_abs_ge_75_m")

    def test_premature_low_radio_altitude_rejects_unsafe_final_terrain_contact(self) -> None:
        reason = _premature_low_ra_reason(
            elapsed_after_spawn_s=180.0,
            distance_m=1020.0,
            radio_altitude_m=19.0,
            ground_speed_mps=71.0,
            wow=0,
            min_distance_m=800.0,
            max_radio_altitude_m=30.0,
        )

        self.assertEqual(reason, "premature_low_radio_altitude:ra_le_30_m_at_dist_ge_800_m")

    def test_premature_low_radio_altitude_keeps_valid_final_and_disables_cleanly(self) -> None:
        valid_final = _premature_low_ra_reason(
            elapsed_after_spawn_s=180.0,
            distance_m=650.0,
            radio_altitude_m=21.0,
            ground_speed_mps=71.0,
            wow=0,
            min_distance_m=800.0,
            max_radio_altitude_m=30.0,
        )
        disabled = _premature_low_ra_reason(
            elapsed_after_spawn_s=180.0,
            distance_m=1020.0,
            radio_altitude_m=19.0,
            ground_speed_mps=71.0,
            wow=0,
            min_distance_m=0.0,
            max_radio_altitude_m=30.0,
        )

        self.assertIsNone(valid_final)
        self.assertIsNone(disabled)

    def test_early_reject_keeps_saturated_localizer_when_large_lateral_progress_is_weak(self) -> None:
        reason = _early_reject_reason(
            elapsed_after_spawn_s=60.0,
            distance_m=16000.0,
            radio_altitude_m=800.0,
            ground_speed_mps=78.0,
            wow=0,
            hdef_dots=-2.5,
            gerr_m=5.0,
            lateral_deviation_m=1700.0,
            initial_lateral_deviation_m=2000.0,
            ias_mps=78.0,
            vertical_speed_mps=-4.0,
            early_reject_after_s=60.0,
            early_reject_min_distance_m=2500.0,
            early_reject_max_abs_hdef=1.2,
            early_reject_max_abs_gerr_m=85.0,
            early_reject_min_ias_mps=58.0,
            early_reject_max_ias_mps=92.0,
            early_reject_max_abs_vs_mps=14.0,
            early_reject_large_lateral_min_start_m=1000.0,
            early_reject_large_lateral_min_progress_ratio=0.30,
        )

        self.assertEqual(reason, "early_reject:hdef_abs_ge_1.2_dot")

    def test_midcourse_reject_catches_stalled_lateral_and_roll_saturation(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=175.0,
            distance_m=7200.0,
            radio_altitude_m=420.0,
            ground_speed_mps=79.0,
            wow=0,
            lateral_deviation_m=155.0,
            heading_error_deg=-7.0,
            gerr_m=12.0,
            vertical_speed_mps=-4.0,
            roll_cmd_deg=-16.8,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=100.0,
            midcourse_reject_max_abs_heading_error_deg=12.0,
            midcourse_reject_max_abs_gerr_m=85.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
        )

        self.assertEqual(reason, "midcourse_reject:latdev_abs_ge_100_m,roll_cmd_abs_ge_16_deg")

    def test_midcourse_reject_allows_converged_midcourse_state(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=175.0,
            distance_m=7200.0,
            radio_altitude_m=420.0,
            ground_speed_mps=79.0,
            wow=0,
            lateral_deviation_m=35.0,
            heading_error_deg=-1.5,
            gerr_m=8.0,
            vertical_speed_mps=-3.0,
            roll_cmd_deg=1.2,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=100.0,
            midcourse_reject_max_abs_heading_error_deg=12.0,
            midcourse_reject_max_abs_gerr_m=85.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
        )

        self.assertIsNone(reason)

    def test_midcourse_reject_catches_parallel_lateral_miss_on_final(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=230.0,
            distance_m=4800.0,
            radio_altitude_m=260.0,
            ground_speed_mps=79.0,
            wow=0,
            lateral_deviation_m=-61.0,
            heading_error_deg=2.4,
            gerr_m=-7.0,
            vertical_speed_mps=-4.0,
            ias_mps=78.0,
            pitch_cmd_deg=-2.0,
            roll_cmd_deg=0.8,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=0.0,
            midcourse_reject_max_abs_heading_error_deg=0.0,
            midcourse_reject_max_abs_gerr_m=85.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
            midcourse_reject_parallel_max_distance_m=6500.0,
            midcourse_reject_parallel_min_abs_latdev_m=55.0,
            midcourse_reject_parallel_max_abs_heading_error_deg=4.0,
        )

        self.assertEqual(
            reason,
            "midcourse_reject:parallel_latdev_abs_ge_55_m_heading_abs_le_4_deg",
        )

    def test_midcourse_reject_allows_large_lateral_when_still_intercepting(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=230.0,
            distance_m=4800.0,
            radio_altitude_m=260.0,
            ground_speed_mps=79.0,
            wow=0,
            lateral_deviation_m=-61.0,
            heading_error_deg=7.0,
            gerr_m=-7.0,
            vertical_speed_mps=-4.0,
            ias_mps=78.0,
            pitch_cmd_deg=-2.0,
            roll_cmd_deg=3.0,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=0.0,
            midcourse_reject_max_abs_heading_error_deg=0.0,
            midcourse_reject_max_abs_gerr_m=85.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
            midcourse_reject_parallel_max_distance_m=6500.0,
            midcourse_reject_parallel_min_abs_latdev_m=55.0,
            midcourse_reject_parallel_max_abs_heading_error_deg=4.0,
        )

        self.assertIsNone(reason)

    def test_midcourse_reject_allows_active_large_offset_recovery(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=211.0,
            distance_m=6460.0,
            radio_altitude_m=317.0,
            ground_speed_mps=83.0,
            wow=0,
            lateral_deviation_m=-74.5,
            heading_error_deg=-1.3,
            gerr_m=-3.0,
            vertical_speed_mps=-7.7,
            ias_mps=74.3,
            pitch_cmd_deg=2.2,
            roll_cmd_deg=3.6,
            lateral_guidance_source="large_offset_overshoot_damp",
            lateral_intercept_angle_deg=3.9,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=0.0,
            midcourse_reject_max_abs_heading_error_deg=0.0,
            midcourse_reject_max_abs_gerr_m=85.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
            midcourse_reject_parallel_max_distance_m=6500.0,
            midcourse_reject_parallel_min_abs_latdev_m=55.0,
            midcourse_reject_parallel_max_abs_heading_error_deg=4.0,
        )

        self.assertIsNone(reason)

    def test_midcourse_reject_catches_signed_high_above_profile_and_pitch_saturation(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=175.0,
            distance_m=5200.0,
            radio_altitude_m=270.0,
            ground_speed_mps=82.0,
            wow=0,
            lateral_deviation_m=18.0,
            heading_error_deg=1.4,
            gerr_m=-62.0,
            vertical_speed_mps=-5.5,
            ias_mps=82.5,
            pitch_cmd_deg=-10.9,
            roll_cmd_deg=1.1,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=100.0,
            midcourse_reject_max_abs_heading_error_deg=12.0,
            midcourse_reject_max_abs_gerr_m=0.0,
            midcourse_reject_min_gerr_m=-55.0,
            midcourse_reject_max_gerr_m=45.0,
            midcourse_reject_max_ias_mps=84.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_pitch_cmd_deg=10.5,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
        )

        self.assertEqual(reason, "midcourse_reject:gerr_le_-55_m,pitch_cmd_abs_ge_10.5_deg")

    def test_midcourse_reject_catches_speed_and_signed_vertical_rate(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=175.0,
            distance_m=5200.0,
            radio_altitude_m=270.0,
            ground_speed_mps=87.0,
            wow=0,
            lateral_deviation_m=18.0,
            heading_error_deg=1.4,
            gerr_m=-20.0,
            vertical_speed_mps=1.8,
            ias_mps=86.0,
            pitch_cmd_deg=1.0,
            roll_cmd_deg=1.1,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=100.0,
            midcourse_reject_max_abs_heading_error_deg=12.0,
            midcourse_reject_max_abs_gerr_m=0.0,
            midcourse_reject_min_gerr_m=-55.0,
            midcourse_reject_max_gerr_m=45.0,
            midcourse_reject_max_ias_mps=84.0,
            midcourse_reject_max_vs_mps=1.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_pitch_cmd_deg=10.5,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
        )

        self.assertEqual(reason, "midcourse_reject:ias_ge_84_mps,vs_ge_1_mps")

    def test_midcourse_reject_waits_until_inside_midcourse_distance(self) -> None:
        reason = _midcourse_reject_reason(
            elapsed_after_spawn_s=175.0,
            distance_m=12000.0,
            radio_altitude_m=650.0,
            ground_speed_mps=79.0,
            wow=0,
            lateral_deviation_m=350.0,
            heading_error_deg=28.0,
            gerr_m=8.0,
            vertical_speed_mps=-3.0,
            roll_cmd_deg=16.8,
            midcourse_reject_after_s=120.0,
            midcourse_reject_min_distance_m=2500.0,
            midcourse_reject_max_distance_m=9000.0,
            midcourse_reject_max_abs_latdev_m=100.0,
            midcourse_reject_max_abs_heading_error_deg=12.0,
            midcourse_reject_max_abs_gerr_m=85.0,
            midcourse_reject_min_gerr_m=-55.0,
            midcourse_reject_max_abs_vs_mps=12.0,
            midcourse_reject_max_abs_pitch_cmd_deg=10.5,
            midcourse_reject_max_abs_roll_cmd_deg=16.0,
        )

        self.assertIsNone(reason)

    def test_export_controller_stdout_preserves_lateral_guidance_diagnostics(self) -> None:
        line = (
            "seq=000077 phase=INTERCEPT src=127.0.0.1:50121 vdef=-0.500 hdef=-2.500 "
            "pitch_cmd=+0.500 roll_cmd=+2.814 rudder_cmd=-0.360 thr=0.18 airbr=0.0 sbr_cmd=0.00 "
            "vg=intercept_capture_profile fg=0 lig=0 hpra=1 hpre=+0.5 hppa=-0.35 hprol=0 hprr=1 ice=+24m ico=+80m icvs=-4.2 icxd=+1.1 ivd=-0.42 icsg=1 igosg=1 igose=+1.25 igosr=-5.00 igosp=+0.84 igvg=1 igvr=-6.20 igvt=-5.00 igvl=1 igvo=+1.20 igve=-4.0 igvs=0.10 igvh=1 igvc=0 siden=1 sida=1 sidr=active sidp=+0.50 sids=+5.0 side=+0.4 sidc=0 gssign=+1 gsgain=1.25 gseff=0.69 gserr=-0.45 gscorr=-0.56 gsvt=-4.10 gsvils=-4.25 gsvgeo=-4.05 gsbc=0.08 gsbe=0.12 lpg=1 lpgp=0.75 ref=990m gerr=-2m "
            "lg=geometry dca=1 dcr=active dkg=0.050 dcl=-1.25 dcc=+1.40 dct=+1.50 dci=+0.25 li=+30.0 lti=-15.0 gli=+30.0 glk=2000 "
            "fch=1 fchr=active fchc=+2.8 fchb=0.44 "
            "fax=1 faxr=active faxc=+3.6 faxb=0.78 faxp=+2.2 faxlat=+4.6 faxl=1 faxlr=capture faxlc=1 "
            "flr=1 flrs=0.42 fpr=0 frr=1 frrr=2.40 flp=+0.35 "
            "ra=785.5m baro=994.2m ias=77.1m/s gs=79.2m/s vs=-5.8m/s "
            "pitch=+0.4 roll=+1.9 p=+0.12 q=-0.34 r=+0.56 nz=+1.02 ax=-0.44 ay=+0.33 hdg=55.1 hdg_err=-20.0 wow=0 latdev=-913.5m "
            "yp=-0.125 cyp=-0.125 trim=+0.018 ovj=1 ovp=1 "
            "lat=55.90000 lon=37.40000 dist=15721.2m\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "controller_stdout.txt"
            path.write_text(line, encoding="utf-8")

            records = parse_controller_stdout(path, geometric_bias_m=0.0)

        self.assertEqual(len(records), 1)
        guidance = records[0]["guidance"]
        self.assertEqual(guidance["vertical_mode"], "intercept_capture_profile")
        self.assertAlmostEqual(guidance["intercept_capture_error_m"], 24.0)
        self.assertAlmostEqual(guidance["intercept_capture_offset_m"], 80.0)
        self.assertAlmostEqual(guidance["intercept_capture_target_vs_mps"], -4.2)
        self.assertAlmostEqual(guidance["intercept_capture_extra_descent_mps"], 1.1)
        self.assertAlmostEqual(guidance["intercept_vertical_damping_deg"], -0.42)
        self.assertTrue(guidance["intercept_capture_sink_guard_active"])
        self.assertTrue(guidance["intercept_geometric_oversink_guard_active"])
        self.assertAlmostEqual(guidance["intercept_geometric_oversink_guard_excess_mps"], 1.25)
        self.assertAlmostEqual(guidance["intercept_geometric_oversink_guard_reference_vs_mps"], -5.0)
        self.assertAlmostEqual(guidance["intercept_geometric_oversink_guard_pitch_floor_deg"], 0.84)
        self.assertTrue(guidance["intercept_geometric_vs_governor_active"])
        self.assertAlmostEqual(guidance["intercept_geometric_vs_governor_requested_vs_mps"], -6.2)
        self.assertAlmostEqual(guidance["intercept_geometric_vs_governor_target_vs_mps"], -5.0)
        self.assertTrue(guidance["intercept_geometric_vs_governor_rate_limited"])
        self.assertAlmostEqual(guidance["intercept_geometric_vs_governor_oversink_mps"], 1.2)
        self.assertAlmostEqual(guidance["intercept_geometric_vs_governor_altitude_error_m"], -4.0)
        self.assertAlmostEqual(guidance["intercept_geometric_vs_governor_altitude_error_scale"], 0.1)
        self.assertTrue(guidance["intercept_geometric_vs_governor_hold_approach"])
        self.assertFalse(guidance["intercept_geometric_vs_governor_vs_stable_for_approach"])
        self.assertTrue(guidance["system_id_pitch_pulse_enabled"])
        self.assertTrue(guidance["system_id_pitch_pulse_active"])
        self.assertEqual(guidance["system_id_pitch_pulse_reason"], "active")
        self.assertAlmostEqual(guidance["system_id_pitch_pulse_delta_deg"], 0.5)
        self.assertAlmostEqual(guidance["system_id_pitch_pulse_stable_elapsed_s"], 5.0)
        self.assertAlmostEqual(guidance["system_id_pitch_pulse_elapsed_s"], 0.4)
        self.assertFalse(guidance["system_id_pitch_pulse_completed"])
        self.assertTrue(guidance["intercept_high_path_recovery_nose_down_rate_active"])
        self.assertAlmostEqual(guidance["glideslope_vertical_sign"], 1.0)
        self.assertAlmostEqual(guidance["glideslope_vs_error_gain_active"], 1.25)
        self.assertAlmostEqual(guidance["glideslope_vs_gain_effective"], 0.69)
        self.assertAlmostEqual(guidance["glideslope_shaped_error_dots"], -0.45)
        self.assertAlmostEqual(guidance["glideslope_vs_error_correction_mps"], -0.56)
        self.assertAlmostEqual(guidance["glideslope_target_vs_mps"], -4.1)
        self.assertAlmostEqual(guidance["glideslope_ils_target_vs_mps"], -4.25)
        self.assertAlmostEqual(guidance["glideslope_geometric_target_vs_mps"], -4.05)
        self.assertAlmostEqual(guidance["glideslope_ils_blend_configured"], 0.08)
        self.assertAlmostEqual(guidance["glideslope_ils_blend_effective"], 0.12)
        self.assertTrue(guidance["low_path_geometry_blend_guard_active"])
        self.assertAlmostEqual(guidance["low_path_geometry_blend_guard_progress"], 0.75)
        self.assertEqual(guidance["lateral_guidance_source"], "geometry")
        self.assertTrue(guidance["drift_compensation_active"])
        self.assertEqual(guidance["drift_compensation_reason"], "active")
        self.assertAlmostEqual(guidance["drift_compensation_lateral_gain_deg_per_m"], 0.05)
        self.assertAlmostEqual(guidance["drift_compensation_lateral_correction_deg"], -1.25)
        self.assertAlmostEqual(guidance["drift_compensation_crosswind_correction_deg"], 1.4)
        self.assertAlmostEqual(guidance["drift_compensation_wind_triangle_crab_deg"], 1.5)
        self.assertAlmostEqual(guidance["drift_compensation_intercept_angle_deg"], 0.25)
        self.assertAlmostEqual(guidance["lateral_intercept_angle_deg"], 30.0)
        self.assertAlmostEqual(guidance["localizer_intercept_angle_deg"], -15.0)
        self.assertAlmostEqual(guidance["geometric_lateral_intercept_angle_deg"], 30.0)
        self.assertAlmostEqual(guidance["geometric_lateral_lookahead_m"], 2000.0)
        self.assertTrue(guidance["final_course_hold_active"])
        self.assertEqual(guidance["final_course_hold_reason"], "active")
        self.assertAlmostEqual(guidance["final_course_hold_intercept_angle_deg"], 2.8)
        self.assertAlmostEqual(guidance["final_course_hold_blend_weight"], 0.44)
        self.assertTrue(guidance["final_axis_convergence_active"])
        self.assertEqual(guidance["final_axis_convergence_reason"], "active")
        self.assertAlmostEqual(guidance["final_axis_convergence_intercept_angle_deg"], 3.6)
        self.assertAlmostEqual(guidance["final_axis_convergence_blend_weight"], 0.78)
        self.assertAlmostEqual(guidance["final_axis_convergence_pre_intercept_angle_deg"], 2.2)
        self.assertAlmostEqual(guidance["final_axis_convergence_lateral_correction_deg"], 4.6)
        self.assertTrue(guidance["final_axis_convergence_centerline_latched"])
        self.assertEqual(guidance["final_axis_convergence_centerline_latch_reason"], "capture")
        self.assertTrue(guidance["final_axis_convergence_latched_constraints_applied"])
        self.assertTrue(guidance["final_lateral_relax_active"])
        self.assertAlmostEqual(guidance["final_lateral_relax_scale"], 0.42)
        self.assertFalse(guidance["final_pitch_relax_active"])
        self.assertTrue(guidance["flare_pitch_recovery_rate_active"])
        self.assertAlmostEqual(guidance["flare_pitch_recovery_rate_deg_s"], 2.4)
        self.assertAlmostEqual(guidance["flare_min_pitch_command_deg"], 0.35)
        self.assertAlmostEqual(records[0]["command"]["rudder_cmd_deg"], -0.36)
        self.assertAlmostEqual(records[0]["state"]["lateral_deviation_m"], -913.5)
        self.assertAlmostEqual(records[0]["state"]["p_deg_s"], 0.12)
        self.assertAlmostEqual(records[0]["state"]["q_deg_s"], -0.34)
        self.assertAlmostEqual(records[0]["state"]["r_deg_s"], 0.56)
        self.assertAlmostEqual(records[0]["state"]["normal_accel_g"], 1.02)
        self.assertAlmostEqual(records[0]["state"]["longitudinal_accel_mps2"], -0.44)
        self.assertAlmostEqual(records[0]["state"]["lateral_accel_mps2"], 0.33)
        feedback = records[0]["actuator_feedback"]
        self.assertAlmostEqual(feedback["yoke_pitch_ratio"], -0.125)
        self.assertAlmostEqual(feedback["cockpit_yoke_pitch_ratio"], -0.125)
        self.assertAlmostEqual(feedback["elevator_trim_ratio"], 0.018)
        self.assertTrue(feedback["override_joystick"])
        self.assertTrue(feedback["override_joystick_pitch"])

    def test_collection_snapshot_preserves_vertical_guidance_diagnostics(self) -> None:
        snapshot = _controller_snapshot_from_pairs(
            {
                "vg": "intercept_geometric_glideslope",
                "fg": "1",
                "lig": "0",
                "apc": "1",
                "apct": "-2.8",
                "ice": "+24m",
                "ico": "+80m",
                "icvs": "-4.2",
                "icvl": "+0.6",
                "icva": "-1.5",
                "icvp": "-4.8",
                "icxd": "+1.1",
                "ivd": "-0.42",
                "icsg": "1",
                "igosg": "1",
                "igose": "+1.25",
                "igosr": "-5.00",
                "igosp": "+0.84",
                "igvg": "1",
                "igvr": "-6.20",
                "igvt": "-5.00",
                "igvl": "1",
                "igvo": "+1.20",
                "igve": "-4.0",
                "igvs": "0.10",
                "igvh": "1",
                "igvc": "0",
                "gssign": "+1",
                "gsgain": "1.25",
                "gseff": "0.69",
                "gsea": "1",
                "gsae": "1.41",
                "gses": "0.84",
                "gserr": "+0.375",
                "gscorr": "+0.47",
                "gsvt": "-4.10",
                "gsvils": "-6.25",
                "gsvgeo": "-2.75",
                "gsbc": "1.00",
                "gsbe": "0.08",
                "lpg": "1",
                "lpgp": "1.00",
                "rpd": "1",
                "rpe": "-38m",
                "rpt": "-2.6",
                "eg": "lead",
                "egr": "-0.8",
                "egp": "-48m",
                "ref": "970m",
                "gref": "930m",
                "gerr": "-21m",
                "p": "+0.12",
                "q": "-0.34",
                "r": "+0.56",
                "nz": "+1.02",
                "ax": "-0.44",
                "ay": "+0.33",
            },
            elapsed_after_spawn_s=42.0,
        )

        self.assertEqual(snapshot["vertical_guidance_mode"], "intercept_geometric_glideslope")
        self.assertTrue(snapshot["final_below_profile_guard_active"])
        self.assertFalse(snapshot["low_ias_guard_active"])
        self.assertTrue(snapshot["above_profile_capture_active"])
        self.assertAlmostEqual(snapshot["above_profile_capture_target_vs_mps"], -2.8)
        self.assertAlmostEqual(snapshot["intercept_capture_error_m"], 24.0)
        self.assertAlmostEqual(snapshot["intercept_capture_offset_m"], 80.0)
        self.assertAlmostEqual(snapshot["intercept_capture_target_vs_mps"], -4.2)
        self.assertAlmostEqual(snapshot["intercept_capture_vs_lead_correction_mps"], 0.6)
        self.assertAlmostEqual(snapshot["intercept_capture_vertical_accel_mps2"], -1.5)
        self.assertAlmostEqual(snapshot["intercept_capture_predicted_vs_mps"], -4.8)
        self.assertAlmostEqual(snapshot["intercept_capture_extra_descent_mps"], 1.1)
        self.assertAlmostEqual(snapshot["intercept_vertical_damping_deg"], -0.42)
        self.assertTrue(snapshot["intercept_capture_sink_guard_active"])
        self.assertTrue(snapshot["intercept_geometric_oversink_guard_active"])
        self.assertAlmostEqual(snapshot["intercept_geometric_oversink_guard_excess_mps"], 1.25)
        self.assertAlmostEqual(snapshot["intercept_geometric_oversink_guard_reference_vs_mps"], -5.0)
        self.assertAlmostEqual(snapshot["intercept_geometric_oversink_guard_pitch_floor_deg"], 0.84)
        self.assertTrue(snapshot["intercept_geometric_vs_governor_active"])
        self.assertAlmostEqual(snapshot["intercept_geometric_vs_governor_requested_vs_mps"], -6.2)
        self.assertAlmostEqual(snapshot["intercept_geometric_vs_governor_target_vs_mps"], -5.0)
        self.assertTrue(snapshot["intercept_geometric_vs_governor_rate_limited"])
        self.assertAlmostEqual(snapshot["intercept_geometric_vs_governor_oversink_mps"], 1.2)
        self.assertAlmostEqual(snapshot["intercept_geometric_vs_governor_altitude_error_m"], -4.0)
        self.assertAlmostEqual(snapshot["intercept_geometric_vs_governor_altitude_error_scale"], 0.1)
        self.assertTrue(snapshot["intercept_geometric_vs_governor_hold_approach"])
        self.assertFalse(snapshot["intercept_geometric_vs_governor_vs_stable_for_approach"])
        self.assertAlmostEqual(snapshot["glideslope_target_vs_mps"], -4.1)
        self.assertAlmostEqual(snapshot["glideslope_ils_target_vs_mps"], -6.25)
        self.assertAlmostEqual(snapshot["glideslope_geometric_target_vs_mps"], -2.75)
        self.assertAlmostEqual(snapshot["glideslope_ils_blend_configured"], 1.0)
        self.assertAlmostEqual(snapshot["glideslope_ils_blend_effective"], 0.08)
        self.assertTrue(snapshot["low_path_geometry_blend_guard_active"])
        self.assertAlmostEqual(snapshot["low_path_geometry_blend_guard_progress"], 1.0)
        self.assertAlmostEqual(snapshot["glideslope_vertical_sign"], 1.0)
        self.assertAlmostEqual(snapshot["glideslope_vs_error_gain_active"], 1.25)
        self.assertAlmostEqual(snapshot["glideslope_vs_gain_effective"], 0.69)
        self.assertTrue(snapshot["glideslope_vs_gain_error_schedule_active"])
        self.assertAlmostEqual(snapshot["glideslope_vs_gain_error_abs_mps"], 1.41)
        self.assertAlmostEqual(snapshot["glideslope_vs_gain_error_scale"], 0.84)
        self.assertAlmostEqual(snapshot["glideslope_shaped_error_dots"], 0.375)
        self.assertAlmostEqual(snapshot["glideslope_vs_error_correction_mps"], 0.47)
        self.assertTrue(snapshot["real_profile_vs_damper_active"])
        self.assertAlmostEqual(snapshot["real_profile_vs_damper_error_m"], -38.0)
        self.assertAlmostEqual(snapshot["real_profile_vs_damper_target_vs_mps"], -2.6)
        self.assertEqual(snapshot["above_profile_energy_guard_reason"], "lead")
        self.assertAlmostEqual(snapshot["above_profile_energy_guard_error_rate_mps"], -0.8)
        self.assertAlmostEqual(snapshot["above_profile_energy_guard_projected_error_m"], -48.0)
        self.assertAlmostEqual(snapshot["reference_altitude_m"], 970.0)
        self.assertAlmostEqual(snapshot["geometric_reference_altitude_m"], 930.0)
        self.assertAlmostEqual(snapshot["p_deg_s"], 0.12)
        self.assertAlmostEqual(snapshot["q_deg_s"], -0.34)
        self.assertAlmostEqual(snapshot["r_deg_s"], 0.56)
        self.assertAlmostEqual(snapshot["normal_accel_g"], 1.02)
        self.assertAlmostEqual(snapshot["longitudinal_accel_mps2"], -0.44)
        self.assertAlmostEqual(snapshot["lateral_accel_mps2"], 0.33)

    def test_legacy_controller_recovers_from_stale_rollout_on_new_spawn(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        controller = TwoPidApproachController(config)
        controller.phase = "ROLLOUT"
        state = make_state(
            localizer_deviation_dots=-0.5,
            glideslope_deviation_dots=-0.5,
            lateral_deviation_m=500.0,
            heading_error_deg=-20.0,
            yaw_deg=55.0,
            distance_to_threshold_m=22000.0,
            radio_altitude_m=1100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=82.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())
        sim_state.weight_on_wheels = 0

        command = controller.update(sim_state)

        self.assertIn(controller.phase, {"INTERCEPT", "APPROACH"})
        self.assertNotEqual(controller.last_guidance["vertical_guidance_mode"], "rollout")
        self.assertLess(command.airbrake_cmd_mm, config.rollout_airbrake_cmd_mm)

    def test_legacy_controller_ignores_false_weight_on_wheels_when_airborne(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        controller = TwoPidApproachController(config)
        state = make_state(
            localizer_deviation_dots=-0.5,
            glideslope_deviation_dots=-0.5,
            lateral_deviation_m=500.0,
            heading_error_deg=-20.0,
            yaw_deg=55.0,
            distance_to_threshold_m=22000.0,
            radio_altitude_m=1100.0,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=82.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())
        sim_state.weight_on_wheels = 1

        command = controller.update(sim_state)

        self.assertNotEqual(controller.phase, "ROLLOUT")
        self.assertNotEqual(controller.last_guidance["vertical_guidance_mode"], "rollout")
        self.assertLess(command.airbrake_cmd_mm, config.rollout_airbrake_cmd_mm)

    def test_legacy_controller_guards_against_sinking_below_geometric_glideslope(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        # The frozen live profile disables this guard by default.  Exercise
        # the guard law explicitly rather than depending on that profile.
        config.final_below_profile_guard_error_m = 10.0
        controller = TwoPidApproachController(config)
        distance_m = 12000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m - 80.0,
            radio_altitude_m=500.0,
            localizer_deviation_dots=1.5,
            glideslope_deviation_dots=-2.0,
            lateral_deviation_m=500.0,
            heading_error_deg=-12.0,
            yaw_deg=63.0,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=84.0,
            indicated_airspeed_mps=84.0,
            vertical_speed_mps=-4.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "INTERCEPT")
        self.assertEqual(controller.last_guidance["final_below_profile_guard_active"], 1.0)
        self.assertGreaterEqual(
            controller.last_guidance["geometric_target_vs_mps"],
            config.final_below_profile_min_vs_mps,
        )
        self.assertEqual(command.airbrake_cmd_mm, 0.0)
        self.assertGreater(command.elevator_cmd_g, 0.0)

    def test_legacy_controller_can_guard_low_ias_during_early_approach(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.approach_low_ias_guard_min_distance_m = 8000.0
        config.low_ias_guard_mps = 70.0
        config.low_ias_guard_min_throttle = 0.55
        config.low_ias_guard_min_pitch_deg = 3.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 12000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m,
            radio_altitude_m=700.0,
            localizer_deviation_dots=0.05,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=10.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=60.0,
            vertical_speed_mps=-4.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["low_ias_guard_active"], 1.0)
        self.assertGreaterEqual(command.throttle_left_norm, config.low_ias_guard_min_throttle)
        self.assertGreaterEqual(command.elevator_cmd_g, config.low_ias_guard_min_pitch_deg)
        self.assertEqual(command.airbrake_cmd_mm, 0.0)

    def test_legacy_controller_can_force_late_descent_when_above_geometric_profile(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.final_above_profile_guard_distance_m = 6000.0
        config.final_above_profile_guard_error_m = 40.0
        config.final_above_profile_target_vs_mps = -6.0
        config.geometric_profile_vs_gain = 0.0
        config.max_glideslope_descent_mps = 8.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 4000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 80.0,
            radio_altitude_m=300.0,
            localizer_deviation_dots=0.05,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=10.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=82.0,
            vertical_speed_mps=-2.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["final_above_profile_guard_active"], 1.0)
        self.assertIn("final_above_guard", controller.last_guidance["vertical_guidance_mode"])
        self.assertLessEqual(
            controller.last_guidance["glideslope_target_vs_mps"],
            config.final_above_profile_target_vs_mps,
        )

    def test_final_above_profile_guard_can_ramp_its_descent_request(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.final_above_profile_guard_distance_m = 6000.0
        config.final_above_profile_guard_error_m = 40.0
        config.final_above_profile_target_vs_mps = -6.0
        config.final_above_profile_guard_blend_width_m = 40.0
        config.geometric_profile_vs_gain = 0.0
        config.max_glideslope_descent_mps = 8.0
        distance_m = 4000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )

        def guarded_target(above_path_m: float) -> float:
            controller = TwoPidApproachController(config)
            controller.phase = "APPROACH"
            state = make_state(
                altitude_m=reference_altitude_m + above_path_m,
                radio_altitude_m=300.0,
                localizer_deviation_dots=0.05,
                glideslope_deviation_dots=0.0,
                lateral_deviation_m=10.0,
                heading_error_deg=0.0,
                yaw_deg=75.079,
                distance_to_threshold_m=distance_m,
                ground_speed_mps=82.0,
                indicated_airspeed_mps=82.0,
                vertical_speed_mps=-2.0,
            )
            controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))
            self.assertEqual(controller.last_guidance["final_above_profile_guard_active"], 1.0)
            return controller.last_guidance["glideslope_target_vs_mps"]

        near_threshold_target = guarded_target(50.0)
        full_guard_target = guarded_target(80.0)

        self.assertGreater(near_threshold_target, config.final_above_profile_target_vs_mps)
        self.assertAlmostEqual(full_guard_target, config.final_above_profile_target_vs_mps, places=6)
        self.assertLess(full_guard_target, near_threshold_target)
        self.assertGreater(full_guard_target - near_threshold_target, -3.0)

    def test_approach_oversink_guard_is_opt_in_and_high_path_only(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.max_pitch_command_rate_deg_s = 999.0
        config.approach_geometric_oversink_guard_enabled = True
        config.approach_geometric_oversink_guard_distance_m = 6000.0
        config.approach_geometric_oversink_guard_high_path_error_m = 8.0
        config.approach_geometric_oversink_guard_margin_mps = 0.35
        config.approach_geometric_oversink_guard_gain_deg_per_mps = 0.65
        config.approach_geometric_oversink_guard_max_pitch_deg = 1.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 4000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 15.0,
            radio_altitude_m=300.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=82.0,
            indicated_airspeed_mps=82.0,
            vertical_speed_mps=-6.0,
            q_deg_s=0.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["approach_geometric_oversink_guard_active"], 1.0)
        self.assertGreater(controller.last_guidance["approach_geometric_oversink_guard_pitch_floor_deg"], 0.0)
        self.assertGreaterEqual(
            command.elevator_cmd_g,
            controller.last_guidance["approach_geometric_oversink_guard_pitch_floor_deg"],
        )

    def test_legacy_controller_can_dump_energy_when_high_and_shallow(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.speed_target_mps = 78.0
        config.speed_base_throttle = 0.35
        config.above_profile_energy_guard_distance_m = 9000.0
        config.above_profile_energy_guard_error_m = 20.0
        config.above_profile_energy_guard_min_vs_mps = -1.0
        config.above_profile_energy_guard_min_ias_mps = 70.0
        config.above_profile_energy_guard_max_throttle = 0.08
        config.above_profile_energy_guard_airbrake_cmd_mm = 14.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 7000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 70.0,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.05,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=10.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=0.3,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        command = controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["above_profile_energy_guard_active"], 1.0)
        self.assertLessEqual(command.throttle_left_norm, config.above_profile_energy_guard_max_throttle)
        self.assertGreaterEqual(command.airbrake_cmd_mm, config.above_profile_energy_guard_airbrake_cmd_mm)

    def test_energy_guard_yields_to_speed_priority_when_configured(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.speed_target_mps = 79.0
        config.speed_base_throttle = 0.35
        config.above_profile_energy_guard_distance_m = 9000.0
        config.above_profile_energy_guard_error_m = 20.0
        config.above_profile_energy_guard_min_vs_mps = -1.0
        config.above_profile_energy_guard_min_ias_mps = 66.0
        config.above_profile_energy_guard_max_speed_deficit_mps = 2.0
        config.above_profile_energy_guard_max_throttle = 0.08
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 7000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 70.0,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.05,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=10.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=75.0,
            indicated_airspeed_mps=75.0,
            vertical_speed_mps=0.3,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["above_profile_energy_guard_active"], 0.0)
        self.assertEqual(controller.last_guidance["above_profile_energy_guard_reason"], "speed_priority")
        self.assertGreater(command.throttle_left_norm, config.above_profile_energy_guard_max_throttle)

    def test_energy_guard_pitch_override_uses_bounded_final_slew(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.max_pitch_command_rate_deg_s = 1.0
        config.above_profile_energy_guard_distance_m = 9000.0
        config.above_profile_energy_guard_error_m = 20.0
        config.above_profile_energy_guard_min_vs_mps = -1.0
        config.above_profile_energy_guard_min_ias_mps = 70.0
        config.above_profile_energy_guard_pitch_ceiling_deg = -3.0
        config.above_profile_energy_guard_max_pitch_rate_deg_s = 2.0
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 7000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        nominal_state = make_state(
            sim_time_s=1.0,
            altitude_m=reference_altitude_m,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=0.0,
        )
        previous = controller.update(simulator_state_from_approach_state(nominal_state, ScenarioConfig()))

        high_state = make_state(
            sim_time_s=2.0,
            altitude_m=reference_altitude_m + 70.0,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=0.0,
        )
        command = controller.update(simulator_state_from_approach_state(high_state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["above_profile_energy_guard_active"], 1.0)
        self.assertLessEqual(
            abs(command.elevator_cmd_g - previous.elevator_cmd_g),
            config.above_profile_energy_guard_max_pitch_rate_deg_s * config.max_dt_s + 1e-9,
        )
        self.assertEqual(
            controller.last_guidance["above_profile_energy_guard_pitch_rate_deg_s"],
            config.above_profile_energy_guard_max_pitch_rate_deg_s,
        )

    def test_above_profile_capture_keeps_its_bounded_pitch_demand_over_energy_guard(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.max_pitch_command_rate_deg_s = 999.0
        config.above_profile_capture_distance_m = 9000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -7.0
        config.above_profile_capture_target_vs_mps = -6.7
        config.above_profile_capture_max_descent_mps = 7.2
        config.above_profile_capture_pitch_ceiling_deg = -4.0
        config.intercept_capture_above_profile_capture_enabled = True
        config.above_profile_energy_guard_distance_m = 9000.0
        config.above_profile_energy_guard_error_m = 20.0
        config.above_profile_energy_guard_min_vs_mps = -1.0
        config.above_profile_energy_guard_min_ias_mps = 70.0
        config.above_profile_energy_guard_pitch_ceiling_deg = -2.5
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 7000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 70.0,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=0.0,
        )

        command = controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["above_profile_capture_active"], 1.0)
        self.assertEqual(controller.last_guidance["above_profile_energy_guard_active"], 1.0)
        self.assertLessEqual(command.elevator_cmd_g, config.above_profile_capture_pitch_ceiling_deg)
        self.assertLess(command.elevator_cmd_g, config.above_profile_energy_guard_pitch_ceiling_deg)

    def test_disabling_approach_high_path_recovery_does_not_enable_legacy_capture(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.max_pitch_command_rate_deg_s = 999.0
        config.intercept_capture_high_path_recovery_enabled = True
        config.intercept_capture_high_path_recovery_apply_in_approach = False
        config.intercept_capture_above_profile_capture_enabled = False
        config.above_profile_capture_distance_m = 9000.0
        config.above_profile_capture_error_m = 20.0
        config.above_profile_capture_min_vs_mps = -7.0
        config.above_profile_capture_min_ias_mps = 70.0
        distance_m = 7000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 70.0,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=0.0,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=0.0,
        )
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["above_profile_capture_active"], 0.0)
        self.assertNotIn("above_profile_capture", controller.last_guidance["vertical_guidance_mode"])

    def test_energy_guard_yields_when_ils_requires_less_descent(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        config.above_profile_energy_guard_distance_m = 9000.0
        config.above_profile_energy_guard_error_m = 20.0
        config.above_profile_energy_guard_min_vs_mps = -1.0
        config.above_profile_energy_guard_min_ias_mps = 70.0
        config.above_profile_energy_guard_require_ils_alignment = True
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        distance_m = 7000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + config.geometric_profile_altitude_bias_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m + 70.0,
            radio_altitude_m=450.0,
            localizer_deviation_dots=0.0,
            glideslope_deviation_dots=-0.4,
            lateral_deviation_m=0.0,
            heading_error_deg=0.0,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=78.0,
            vertical_speed_mps=0.0,
        )

        controller.update(simulator_state_from_approach_state(state, ScenarioConfig()))

        self.assertEqual(controller.last_guidance["above_profile_energy_guard_active"], 0.0)
        self.assertEqual(controller.last_guidance["above_profile_energy_guard_reason"], "ils_conflict")

    def test_legacy_controller_can_arm_approach_from_geometric_glideslope_when_ils_is_pegged_low(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        controller = TwoPidApproachController(config)
        distance_m = 8000.0
        reference_altitude_m = (
            config.runway_elevation_m
            + config.threshold_crossing_height_m
            + distance_m * math.tan(math.radians(config.glideslope_nominal_deg))
        )
        state = make_state(
            altitude_m=reference_altitude_m - 20.0,
            radio_altitude_m=380.0,
            localizer_deviation_dots=0.05,
            glideslope_deviation_dots=-2.5,
            lateral_deviation_m=20.0,
            heading_error_deg=0.2,
            yaw_deg=75.079,
            distance_to_threshold_m=distance_m,
            ground_speed_mps=80.0,
            indicated_airspeed_mps=80.0,
            vertical_speed_mps=-2.0,
        )
        sim_state = simulator_state_from_approach_state(state, ScenarioConfig())

        controller.update(sim_state)

        self.assertEqual(controller.phase, "APPROACH")

    def test_smooth_lateral_director_localizer_sign_matches_legacy_controller(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        director = SmoothLateralDirector(
            localizer_blend_dots=0.45,
            runway_capture_lateral_m=120.0,
            command_rate_limit_deg_s=999.0,
        )
        state = make_state(
            localizer_deviation_dots=0.2,
            lateral_deviation_m=20.0,
            yaw_deg=75.074,
            heading_error_deg=0.0,
            distance_to_threshold_m=9000.0,
        )

        _roll, diag = director.update("APPROACH", state, 0.0, config)

        self.assertEqual(diag["lateral_guidance_source"], "localizer")
        self.assertGreater(diag["lateral_target_heading_deg"], state.runway_heading_deg)

    def test_smooth_lateral_director_stays_on_localizer_during_final_capture(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        director = SmoothLateralDirector(
            localizer_blend_dots=0.45,
            runway_capture_lateral_m=120.0,
            approach_localizer_blend_dots=1.20,
            approach_runway_capture_lateral_m=450.0,
            approach_localizer_deg_per_dot=16.0,
            approach_localizer_max_correction_deg=12.0,
            approach_geometry_max_correction_deg=8.0,
            command_rate_limit_deg_s=999.0,
        )
        state = make_state(
            localizer_deviation_dots=-0.64,
            lateral_deviation_m=225.0,
            yaw_deg=71.0,
            heading_error_deg=-4.074,
            distance_to_threshold_m=10000.0,
        )

        _roll, diag = director.update("APPROACH", state, 0.0, config)

        self.assertEqual(diag["lateral_guidance_source"], "localizer")
        self.assertLess(abs(diag["lateral_heading_error_deg"]), 12.0)
        self.assertGreater(diag["geometric_target_heading_deg"], 60.0)

    def test_scenario_sampler_is_reproducible(self) -> None:
        cfg = ScenarioSamplerConfig(count=3, seed=7)
        first = [scenario.to_dict() for scenario in sample_scenarios(cfg)]
        second = [scenario.to_dict() for scenario in sample_scenarios(cfg)]
        self.assertEqual(first, second)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "scenarios.json"
            write_scenarios(sample_scenarios(cfg), out)
            self.assertTrue(out.exists())

    def test_glideslope_sampler_excludes_rollout_faults(self) -> None:
        cfg = ScenarioSamplerConfig(
            count=25,
            seed=29,
            allowed_faults=tuple(GLIDESLOPE_TUNING_FAULTS),
            include_fault_probability=1.0,
            max_faults_per_run=3,
        )
        scenarios = sample_scenarios(cfg)
        allowed = set(GLIDESLOPE_TUNING_FAULTS)
        blocked = {
            "reverse_fault",
            "brake_degradation",
            "brake_asymmetry",
            "runway_low_friction",
            "hydroplaning_risk",
            "command_link_timeout",
        }

        for scenario in scenarios:
            enabled = set(scenario.faults.enabled)
            self.assertTrue(enabled)
            self.assertLessEqual(enabled, allowed)
            self.assertFalse(enabled & blocked)

    def test_xppython_spawn_payload_maps_scenario_fields(self) -> None:
        scenario = sample_scenarios(
            ScenarioSamplerConfig(
                count=1,
                seed=101,
                allowed_faults=tuple(GLIDESLOPE_TUNING_FAULTS),
                include_fault_probability=1.0,
            )
        )[0]
        payload = scenario_to_spawn_payload(scenario.to_dict())
        spawn = payload["scenario"]

        self.assertEqual(payload["action"], "spawn")
        self.assertEqual(spawn["name"], scenario.name)
        self.assertEqual(spawn["initial_speed_kt"], scenario.initial_speed_kt)
        self.assertEqual(spawn["approach"]["runway"], scenario.approach.runway)
        self.assertEqual(spawn["approach"]["nav1_freq_hz_10khz"], scenario.approach.nav1_freq_hz_10khz)
        self.assertEqual(spawn["weather"]["wind_speed_kt"], scenario.weather.wind_speed_kt)
        self.assertEqual(spawn["faults"]["enabled"], scenario.faults.enabled)

    def test_xppython_spawn_payload_preserves_initial_trim_overrides(self) -> None:
        payload = scenario_to_spawn_payload(
            {
                "name": "trimmed_spawn",
                "initial_pitch_deg": 4.0,
                "initial_roll_deg": -0.5,
                "initial_vertical_speed_mps": -2.0,
                "post_spawn_velocity_lock_s": 3.0,
            }
        )

        spawn = payload["scenario"]
        self.assertEqual(spawn["initial_pitch_deg"], 4.0)
        self.assertEqual(spawn["initial_roll_deg"], -0.5)
        self.assertEqual(spawn["initial_vertical_speed_mps"], -2.0)
        self.assertEqual(spawn["post_spawn_velocity_lock_s"], 3.0)

    def test_xppython_spawn_payload_uses_zero_altitude_bias_when_omitted(self) -> None:
        spawn = scenario_to_spawn_payload({"name": "no_hidden_spawn_altitude_bias"})["scenario"]

        self.assertEqual(spawn["spawn_altitude_bias_m"], 0.0)

    def test_xppython_spawn_payload_preserves_explicit_altitude_bias(self) -> None:
        spawn = scenario_to_spawn_payload(
            {"name": "explicit_spawn_altitude_bias", "spawn_altitude_bias_m": 37.5}
        )["scenario"]

        self.assertEqual(spawn["spawn_altitude_bias_m"], 37.5)

    def test_xpcx_adapter_sendctrl_shape_with_mock_client(self) -> None:
        class Client:
            def __init__(self) -> None:
                self.ctrl = None
                self.drefs = []
                self.posi = None

            def sendCTRL(self, **kwargs):
                self.ctrl = kwargs

            def sendDREF(self, ref, value):
                self.drefs.append((ref, value))

            def sendPOSI(self, *args):
                self.posi = args

        client = Client()
        adapter = XPlaneConnectXAdapter(client=client)
        command, _reference = BaselineApproachController().update(make_state())
        adapter.apply_command(command)
        self.assertIn("lat_control", client.ctrl)
        self.assertIn("flaps", client.ctrl)
        self.assertEqual(client.ctrl["throttle"], 0.0)
        self.assertTrue(any("override_throttles" in ref for ref, _value in client.drefs))
        adapter.load_scenario(ScenarioConfig())
        self.assertEqual(len(client.posi), 6)
        self.assertTrue(any("local_vx" in ref for ref, _value in client.drefs))
        self.assertTrue(any(ref == "sim/cockpit2/radios/actuators/nav1_frequency_hz" and value == 10810.0 for ref, value in client.drefs))
        self.assertTrue(any(ref == "sim/cockpit2/radios/actuators/nav1_course_deg_mag_pilot" and abs(value - 75.074) < 0.001 for ref, value in client.drefs))
        self.assertTrue(any(ref == "sim/cockpit/switches/HSI_selector" and value == 0.0 for ref, value in client.drefs))

    def test_xpcx_adapter_sendctrl_does_not_open_reverse_thrust(self) -> None:
        class Client:
            def __init__(self) -> None:
                self.ctrl = None
                self.drefs = []

            def sendCTRL(self, **kwargs):
                self.ctrl = kwargs

            def sendDREF(self, ref, value):
                self.drefs.append((ref, value))

        client = Client()
        adapter = XPlaneConnectXAdapter(client=client)
        adapter.apply_command(ApproachCommand(throttle_norm=0.42, flaps_cmd=0.5))

        self.assertEqual(client.ctrl["throttle"], 0.0)
        self.assertIn(("sim/cockpit2/engine/actuators/throttle_ratio_all", 0.42), client.drefs)
        self.assertIn(("sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all", 0.42), client.drefs)

        client.ctrl = None
        client.drefs.clear()
        adapter._neutralize_controls(flaps=0.25, throttle=0.31)

        self.assertEqual(client.ctrl["throttle"], 0.0)
        self.assertIn(("sim/cockpit2/engine/actuators/throttle_ratio_all", 0.31), client.drefs)
        self.assertIn(("sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all", 0.31), client.drefs)

    def test_xpcx_adapter_uses_explicit_snapshot_pose_when_present(self) -> None:
        scenario = ScenarioConfig(
            spawn_lat_deg=55.9,
            spawn_lon_deg=37.3,
            spawn_alt_m=1234.0,
            spawn_heading_deg=66.0,
            spawn_distance_nm=99.0,
            lateral_offset_nm=9.0,
            altitude_error_m=-999.0,
        )
        adapter = XPlaneConnectXAdapter(client=object())

        lat, lon, alt_m, heading = adapter._scenario_pose(scenario)

        self.assertEqual(lat, 55.9)
        self.assertEqual(lon, 37.3)
        self.assertEqual(alt_m, 1234.0)
        self.assertEqual(heading, 66.0)

    def test_xpcx_adapter_can_require_ready_aircraft_before_replay_load(self) -> None:
        class Client:
            def getDREFs(self, refs):
                values = {ref: 0.0 for ref in refs}
                values.update(
                    {
                        "sim/flightmodel/weight/m_fuel_total": 35000.0,
                        "sim/cockpit2/engine/indicators/N1_percent[0]": 8.0,
                        "sim/cockpit2/engine/indicators/N1_percent[1]": 8.0,
                        "sim/flightmodel/engine/ENGN_running[0]": 0.0,
                        "sim/flightmodel/engine/ENGN_running[1]": 0.0,
                        "sim/flightmodel2/engines/engine_is_burning_fuel[0]": 0.0,
                        "sim/flightmodel2/engines/engine_is_burning_fuel[1]": 0.0,
                    }
                )
                return [values[ref] for ref in refs]

            def sendDREF(self, ref, value):
                raise AssertionError("load_scenario should fail before writing DREFs")

        adapter = XPlaneConnectXAdapter(client=Client())
        scenario = ScenarioConfig(require_engines_ready_before_load=True)

        with self.assertRaisesRegex(RuntimeError, "already-running aircraft"):
            adapter.load_scenario(scenario)

    def test_xpcx_adapter_uses_geometric_threshold_distance_not_ils_dme(self) -> None:
        class Client:
            def getDREFs(self, refs):
                scenario = ScenarioConfig()
                lat, lon, alt = scenario.approach.spawn_position(12.0, 1.5)
                values = {
                    "sim/flightmodel/position/latitude": lat,
                    "sim/flightmodel/position/longitude": lon,
                    "sim/flightmodel/position/elevation": alt,
                    "sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot": 3000.0,
                    "sim/flightmodel/position/indicated_airspeed": 145.0,
                    "sim/flightmodel2/position/true_airspeed": 75.0,
                    "sim/flightmodel/position/groundspeed": 75.0,
                    "sim/flightmodel/position/vh_ind": -3.0,
                    "sim/flightmodel/position/true_theta": 0.0,
                    "sim/flightmodel/position/true_phi": 0.0,
                    "sim/flightmodel/position/true_psi": 55.0,
                    "sim/flightmodel/position/P": 0.0,
                    "sim/flightmodel/position/Q": 0.0,
                    "sim/flightmodel/position/R": 0.0,
                    "sim/flightmodel/forces/g_nrml": 1.0,
                    "sim/flightmodel/position/alpha": 0.0,
                    "sim/cockpit2/radios/indicators/hsi_hdef_dots_pilot": 0.0,
                    "sim/cockpit2/radios/indicators/hsi_vdef_dots_pilot": 0.0,
                    "sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot": 0.0,
                    "sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot": 0.0,
                    "sim/cockpit2/radios/indicators/hsi_flag_glideslope_pilot": 0.0,
                    "sim/cockpit2/radios/indicators/nav1_flag_glideslope": 0.0,
                    "sim/cockpit/radios/nav1_CDI": 1.0,
                    "sim/cockpit/radios/nav1_slope_degt": 3.0,
                    "sim/cockpit2/radios/indicators/hsi_dme_distance_nm_pilot": 2.0,
                    "sim/cockpit2/radios/indicators/fms_gross_weight": 180000.0,
                    "sim/flightmodel/weight/m_fuel_total": 30000.0,
                    "sim/cockpit2/controls/flap_system_deploy_ratio": 1.0,
                    "sim/cockpit2/controls/flap_config": 7.0,
                    "sim/cockpit/switches/gear_handle_status": 1.0,
                    "sim/cockpit2/engine/actuators/throttle_ratio_all": 0.2,
                    "sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all": 0.2,
                    "sim/flightmodel2/engines/thrust_reverser_deploy_ratio[0]": 0.0,
                    "sim/flightmodel2/engines/thrust_reverser_deploy_ratio[1]": 0.0,
                    "sim/cockpit2/annunciators/reverser_deployed": 0.0,
                    "sim/flightmodel2/engines/throttle_used_ratio": 0.2,
                    "sim/flightmodel2/engines/throttle_used_ratio[0]": 0.2,
                    "sim/flightmodel2/engines/throttle_used_ratio[1]": 0.2,
                    "sim/cockpit2/engine/indicators/N1_percent": 35.0,
                    "sim/cockpit2/engine/indicators/N1_percent[0]": 35.0,
                    "sim/cockpit2/engine/indicators/N1_percent[1]": 35.0,
                    "sim/flightmodel/engine/ENGN_running[0]": 1.0,
                    "sim/flightmodel/engine/ENGN_running[1]": 1.0,
                    "sim/flightmodel2/engines/engine_is_burning_fuel[0]": 1.0,
                    "sim/flightmodel2/engines/engine_is_burning_fuel[1]": 1.0,
                    "sim/cockpit2/engine/indicators/thrust_n": 1000.0,
                    "sim/cockpit2/engine/indicators/thrust_n[0]": 500.0,
                    "sim/cockpit2/engine/indicators/thrust_n[1]": 500.0,
                    "sim/cockpit2/autopilot/autothrottle_on": 0.0,
                    "sim/cockpit2/autopilot/autothrottle_arm": 0.0,
                    "sim/cockpit2/controls/speedbrake_ratio": 0.0,
                    "sim/cockpit2/annunciators/stall_warning": 0.0,
                    "sim/flightmodel/failures/stallwarning": 0.0,
                    "sim/flightmodel/failures/over_vne": 0.0,
                    "sim/cockpit/warnings/annunciators/master_warning": 0.0,
                    "sim/cockpit/warnings/annunciators/master_caution": 0.0,
                    "sim/cockpit/warnings/annunciators/glideslope": 0.0,
                }
                return [values[ref] for ref in refs]

        state = XPlaneConnectXAdapter(client=Client()).read_state(ScenarioConfig())
        self.assertGreater(state.distance_to_threshold_m, 20000.0)
        self.assertAlmostEqual(state.raw["hsi_dme_distance_m"], 2.0 * 1852.0)

    def test_xpcx_adapter_forward_throttle_keeps_reverse_closed(self) -> None:
        class Client:
            def __init__(self) -> None:
                self.sent: list[tuple[str, float]] = []

            def sendDREF(self, ref: str, value: float) -> None:
                self.sent.append((ref, value))

        client = Client()
        adapter = XPlaneConnectXAdapter(client=client)

        adapter._apply_throttle(0.52)

        self.assertIn(("sim/cockpit2/engine/actuators/throttle_ratio_all", 0.52), client.sent)
        self.assertIn(("sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all", 0.52), client.sent)
        self.assertIn(("sim/cockpit2/engine/actuators/reverse_lockout[0]", 2.0), client.sent)
        self.assertIn(("sim/cockpit2/engine/actuators/reverse_lockout[1]", 2.0), client.sent)

    def test_xpcx_adapter_sets_scenario_fuel_tanks_and_pumps(self) -> None:
        class Client:
            def __init__(self) -> None:
                self.sent: list[tuple[str, float]] = []

            def sendDREF(self, ref: str, value: float) -> None:
                self.sent.append((ref, value))

        client = Client()
        adapter = XPlaneConnectXAdapter(client=client)

        adapter._set_fuel(35000.0)

        sent = dict(client.sent)
        self.assertAlmostEqual(sent["sim/flightmodel/weight/m_fuel[0]"], 13300.0)
        self.assertAlmostEqual(sent["sim/flightmodel/weight/m_fuel[1]"], 8400.0)
        self.assertAlmostEqual(sent["sim/flightmodel/weight/m_fuel[2]"], 13300.0)
        self.assertEqual(sent["sim/cockpit2/fuel/fuel_tank_selector"], 4.0)
        self.assertEqual(sent["sim/cockpit2/fuel/fuel_tank_selector_left"], 4.0)
        self.assertEqual(sent["sim/cockpit2/fuel/fuel_tank_selector_right"], 4.0)
        self.assertEqual(sent["sim/cockpit2/fuel/fuel_tank_pump_on[0]"], 1.0)
        self.assertEqual(sent["sim/cockpit2/engine/actuators/fuel_pump_on[0]"], 1.0)
        self.assertEqual(sent["sim/cockpit2/fuel/fuel_totalizer_init_kg"], 35000.0)
        self.assertEqual(sent["sim/cockpit2/fuel/fuel_totalizer_sum_kg"], 0.0)

    def test_controller_prefers_cockpit_ils_glideslope(self) -> None:
        controller = BaselineApproachController()
        controller.config.vertical_guidance_source = "ils_preferred"
        state = make_state(
            glideslope_deviation_dots=1.0,
            vertical_error_m=0.0,
            raw={
                "hsi_flag_glideslope": 0.0,
                "nav1_flag_glideslope": 0.0,
            },
        )
        guidance, source = controller._glideslope_guidance_dots(state)
        self.assertEqual(source, "ils")
        self.assertAlmostEqual(guidance, -1.0)

    def test_controller_falls_back_to_geometry_when_ils_flagged(self) -> None:
        controller = BaselineApproachController()
        controller.config.vertical_guidance_source = "ils_preferred"
        state = make_state(
            glideslope_deviation_dots=1.0,
            distance_to_threshold_m=10000.0,
            vertical_error_m=50.0,
            raw={
                "hsi_flag_glideslope": 1.0,
                "nav1_flag_glideslope": 1.0,
            },
        )
        guidance, source = controller._glideslope_guidance_dots(state)
        self.assertEqual(source, "geometric")
        self.assertLess(guidance, 0.0)

    def test_run_logger_and_analyzer_write_metrics(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario = ScenarioConfig()
            logger = RunLogger(tmp, scenario)
            state = make_state(
                distance_to_threshold_m=50.0,
                lateral_deviation_m=1.0,
                heading_error_deg=1.0,
                localizer_deviation_dots=0.1,
                glideslope_deviation_dots=0.1,
            )
            controller = BaselineApproachController()
            command, reference = controller.update(state)
            logger.log_tick(state, reference, command, {"phase": reference.phase}, {"read_ms": 1.0})
            metrics = logger.close()
            self.assertEqual(metrics["records"], 1)
            self.assertTrue((logger.run_dir / "report.md").exists())
            analyzed = analyze_run(logger.run_dir)
            self.assertIn("loc_rms_dots", analyzed)
            self.assertTrue((logger.run_dir / "report.md").exists())

    def test_run_logger_comfort_metrics_track_smooth_final(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario = ScenarioConfig()
            logger = RunLogger(tmp, scenario)
            reference = ReferenceState(
                phase="APPROACH",
                target_heading_deg=75.074,
                reference_altitude_m=800.0,
                vertical_error_m=0.0,
                lateral_error_m=0.0,
                vapp_mps=72.0,
                stabilized=True,
            )
            logger.log_tick(
                make_state(
                    sim_time_s=1.0,
                    distance_to_threshold_m=6000.0,
                    lateral_deviation_m=8.0,
                    heading_error_deg=1.0,
                    localizer_deviation_dots=0.1,
                    glideslope_deviation_dots=0.1,
                    p_deg_s=1.0,
                    q_deg_s=0.5,
                    normal_accel_g=1.01,
                ),
                reference,
                ApproachCommand(pitch_cmd_deg=1.0, roll_cmd_deg=1.0, throttle_norm=0.25),
                {"diagnostics": {"glideslope_error": 0.1, "geometric_glideslope_error": 0.1}},
                {"read_ms": 1.0},
            )
            logger.log_tick(
                make_state(
                    sim_time_s=2.0,
                    distance_to_threshold_m=90.0,
                    lateral_deviation_m=5.0,
                    heading_error_deg=1.0,
                    localizer_deviation_dots=0.1,
                    glideslope_deviation_dots=0.1,
                    p_deg_s=1.2,
                    q_deg_s=0.6,
                    normal_accel_g=1.02,
                ),
                reference,
                ApproachCommand(pitch_cmd_deg=1.5, roll_cmd_deg=2.0, throttle_norm=0.26),
                {"diagnostics": {"glideslope_error": 0.1, "geometric_glideslope_error": 0.1}},
                {"read_ms": 1.0},
            )
            metrics = logger.close()
            self.assertTrue(metrics["passenger_comfort_pass"])
            self.assertTrue(metrics["approach_quality_pass"])
            self.assertTrue(metrics["accepted_smooth_approach"])
            self.assertLessEqual(metrics["comfort"]["roll_command_rate_max_abs_deg_s"], 5.0)
            self.assertLessEqual(metrics["final_speed_error_max_abs_kt"], 10.0)
            self.assertEqual(metrics["approach_quality"]["final_speed_within_vapp_10kt_ratio"], 1.0)
            self.assertEqual(metrics["approach_quality"]["final_guidance_gs_within_0_5dot_ratio"], 1.0)
            self.assertEqual(metrics["approach_quality"]["final_lateral_within_30m_ratio"], 1.0)
            self.assertEqual(metrics["approach_quality"]["final_heading_within_3deg_ratio"], 1.0)
            self.assertEqual(metrics["approach_quality"]["final_vertical_error_within_20m_ratio"], 1.0)
            self.assertEqual(metrics["approach_quality"]["final_fully_stable_ratio"], 1.0)
            self.assertTrue(metrics["quality_gates"]["final_vertical_error_rms_le_20m"])
            self.assertTrue(metrics["quality_gates"]["final_fully_stable_95pct"])
            self.assertLessEqual(metrics["comfort"]["normal_accel_rate_max_abs_g_s"], 0.08)
            self.assertLess(metrics["command_tracking"]["pitch_tracking_error_rms_deg"], 3.0)
            self.assertLess(metrics["command_tracking"]["roll_tracking_error_rms_deg"], 5.0)

    def test_run_logger_flags_unstable_final_ratios(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario = ScenarioConfig()
            logger = RunLogger(tmp, scenario)
            reference = ReferenceState(
                phase="APPROACH",
                target_heading_deg=75.074,
                reference_altitude_m=800.0,
                vertical_error_m=0.0,
                lateral_error_m=0.0,
                vapp_mps=72.0,
                stabilized=True,
            )
            samples = [
                (1.0, 6000.0, 8.0, 1.0, 0.2, 72.0, -3.0),
                (2.0, 5000.0, 55.0, 5.0, 0.8, 88.0, -0.2),
                (3.0, 90.0, 6.0, 1.0, 0.2, 72.0, -3.0),
            ]
            for sim_time_s, distance_m, lateral_m, heading_deg, gs_dots, ias_mps, vs_mps in samples:
                logger.log_tick(
                    make_state(
                        sim_time_s=sim_time_s,
                        distance_to_threshold_m=distance_m,
                        lateral_deviation_m=lateral_m,
                        heading_error_deg=heading_deg,
                        localizer_deviation_dots=0.1,
                        glideslope_deviation_dots=gs_dots,
                        indicated_airspeed_mps=ias_mps,
                        vertical_speed_mps=vs_mps,
                        p_deg_s=1.0,
                        q_deg_s=0.5,
                        normal_accel_g=1.01,
                    ),
                    reference,
                    ApproachCommand(pitch_cmd_deg=0.5, roll_cmd_deg=1.0, throttle_norm=0.25),
                    {"diagnostics": {"glideslope_error": gs_dots, "geometric_glideslope_error": gs_dots}},
                    {"read_ms": 1.0},
                )
            metrics = logger.close()
            self.assertFalse(metrics["approach_quality_pass"])
            self.assertLess(metrics["approach_quality"]["final_speed_within_vapp_10kt_ratio"], 0.95)
            self.assertLess(metrics["approach_quality"]["final_guidance_gs_within_0_5dot_ratio"], 0.95)
            self.assertLess(metrics["approach_quality"]["final_lateral_within_30m_ratio"], 0.95)
            self.assertLess(metrics["approach_quality"]["final_fully_stable_ratio"], 0.95)
            report = (logger.run_dir / "report.md").read_text(encoding="utf-8")
            self.assertIn("Final in-band ratios", report)
            self.assertIn("Final fully stable ratio", report)
            self.assertIn("Final vertical error RMS/max", report)

    def test_analyzer_uses_wall_time_fallback_for_command_rate_metrics(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            state1 = asdict(make_state(sim_time_s=100.0, pitch_deg=0.0, roll_deg=0.0))
            state2 = asdict(make_state(sim_time_s=100.001, pitch_deg=0.0, roll_deg=0.0))
            reference = asdict(
                ReferenceState(
                    phase="INTERCEPT",
                    target_heading_deg=75.074,
                    reference_altitude_m=800.0,
                    vertical_error_m=0.0,
                    lateral_error_m=0.0,
                    vapp_mps=72.0,
                    stabilized=False,
                )
            )
            records = [
                {
                    "t": 10.0,
                    "state": state1,
                    "reference": reference,
                    "command": asdict(ApproachCommand(pitch_cmd_deg=0.0, roll_cmd_deg=0.0, throttle_norm=0.25)),
                    "pid": {"diagnostics": {}},
                },
                {
                    "t": 11.0,
                    "state": state2,
                    "reference": reference,
                    "command": asdict(ApproachCommand(pitch_cmd_deg=1.0, roll_cmd_deg=1.0, throttle_norm=0.25)),
                    "pid": {"diagnostics": {}},
                },
            ]
            (run_dir / "telemetry.jsonl").write_text(
                "\n".join(json.dumps(record) for record in records) + "\n",
                encoding="utf-8",
            )
            metrics = analyze_run(run_dir)
            self.assertAlmostEqual(metrics["comfort"]["pitch_command_rate_max_abs_deg_s"], 1.0)
            self.assertAlmostEqual(metrics["comfort"]["roll_command_rate_max_abs_deg_s"], 1.0)
            self.assertAlmostEqual(metrics["timing_quality"]["rate_dt_mean_s"], 1.0)
            report = (run_dir / "report.md").read_text(encoding="utf-8")
            self.assertIn("Rate metric dt", report)

    def test_run_logger_records_first_approach_entry(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            scenario = ScenarioConfig()
            logger = RunLogger(tmp, scenario)
            intercept = ReferenceState(
                phase="INTERCEPT",
                target_heading_deg=75.074,
                reference_altitude_m=900.0,
                vertical_error_m=0.0,
                lateral_error_m=250.0,
                vapp_mps=72.0,
                stabilized=False,
            )
            approach = ReferenceState(
                phase="APPROACH",
                target_heading_deg=75.074,
                reference_altitude_m=800.0,
                vertical_error_m=0.0,
                lateral_error_m=90.0,
                vapp_mps=72.0,
                stabilized=True,
            )
            logger.log_tick(
                make_state(
                    sim_time_s=1.0,
                    distance_to_threshold_m=8000.0,
                    lateral_deviation_m=250.0,
                    heading_error_deg=11.0,
                    glideslope_deviation_dots=0.7,
                ),
                intercept,
                ApproachCommand(pitch_cmd_deg=0.0, roll_cmd_deg=1.0, throttle_norm=0.25),
                {
                    "diagnostics": {
                        "glideslope_error": 0.7,
                        "managed_speed_target_kt": 150.0,
                        "phase_gate_failed": ["lateral", "heading"],
                    }
                },
                {"read_ms": 1.0},
            )
            logger.log_tick(
                make_state(
                    sim_time_s=2.0,
                    distance_to_threshold_m=7000.0,
                    lateral_deviation_m=90.0,
                    heading_error_deg=4.0,
                    glideslope_deviation_dots=0.4,
                ),
                approach,
                ApproachCommand(pitch_cmd_deg=0.2, roll_cmd_deg=1.5, throttle_norm=0.25),
                {"diagnostics": {"glideslope_error": 0.4, "managed_speed_target_kt": 144.0}},
                {"read_ms": 1.0},
            )
            metrics = logger.close()
            self.assertEqual(metrics["phase_counts"]["INTERCEPT"], 1)
            self.assertEqual(metrics["phase_counts"]["APPROACH"], 1)
            self.assertEqual(metrics["first_approach_state"]["phase"], "APPROACH")
            self.assertAlmostEqual(metrics["first_approach_state"]["distance_to_threshold_m"], 7000.0)
            self.assertTrue(metrics["quality_gates"]["entered_approach_phase"])
            self.assertTrue(metrics["quality_gates"]["approach_entry_lateral_le_200m"])
            self.assertEqual(metrics["phase_gate_fail_counts"]["lateral"], 1)
            self.assertEqual(metrics["phase_gate_fail_counts"]["heading"], 1)
            self.assertAlmostEqual(metrics["phase_gate_blocked_ratio"], 0.5)
            report = (logger.run_dir / "report.md").read_text(encoding="utf-8")
            self.assertIn("First final/APPROACH entry", report)
            self.assertIn("Phase-gate fail counts", report)

    def test_tuning_recommendations_identify_lateral_and_pitch_blockers(self) -> None:
        recommendations = tuning_recommendations(
            {
                "quality_gates": {
                    "threshold_crossed": False,
                    "entered_approach_phase": True,
                },
                "lateral_rms_m": 460.0,
                "final_lateral_rms_m": math.nan,
                "guidance_gs_rms_dots": 0.56,
                "final_guidance_gs_rms_dots": math.nan,
                "speed_error_max_abs_kt": 9.0,
                "final_speed_error_max_abs_kt": math.nan,
                "approach_quality": {
                    "final_guidance_gs_within_0_5dot_ratio": 0.8,
                    "final_speed_within_vapp_10kt_ratio": 1.0,
                },
                "saturation_ratio": 0.0,
                "warning_count": 0,
                "comfort": {
                    "max_pitch_rate_deg_s": 7.2,
                    "pitch_command_rate_max_abs_deg_s": 2.5,
                    "max_roll_rate_deg_s": 1.5,
                    "max_bank_deg": 3.7,
                    "normal_accel_error_rms_g": 0.01,
                },
            }
        )
        text = "\n".join(recommendations)
        self.assertIn("Lateral capture", text)
        self.assertIn("Glideslope tracking", text)
        self.assertIn("Aircraft pitch rate", text)


class ScenarioContractTests(unittest.TestCase):
    def test_default_scenario_json_loads(self) -> None:
        scenario = ScenarioConfig.from_json(Path(__file__).resolve().parents[1] / "config" / "uuee06c_a330_scenario.json")
        self.assertEqual(scenario.approach.runway, "06C")
        self.assertEqual(scenario.target_endpoint, "threshold")

    def test_legacy_xpcx_tuned_scenario_is_safer_than_original_spawn(self) -> None:
        root = Path(__file__).resolve().parents[1]
        original = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_scenario.json")
        tuned = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_scenario.json")
        tuned_v2 = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        self.assertLess(tuned.lateral_offset_nm, original.lateral_offset_nm)
        self.assertGreaterEqual(tuned.initial_speed_kt, 140.0)
        self.assertLess(tuned.flaps_ratio, original.flaps_ratio)
        self.assertLess(tuned_v2.lateral_offset_nm, tuned.lateral_offset_nm)
        self.assertGreater(tuned_v2.initial_speed_kt, tuned.initial_speed_kt)

    def test_tuned_v2_setup_audit_blocks_approach_at_spawn(self) -> None:
        root = Path(__file__).resolve().parents[1]
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        audit = audit_legacy_xpcx_setup(scenario, config, raw_config["plugin"])
        self.assertFalse(audit.approach_arms_at_spawn)
        self.assertTrue(audit.pass_setup_gate)
        self.assertGreater(audit.intercept_buffer_distance_m, 7000.0)
        self.assertGreater(audit.intercept_buffer_lateral_m, 300.0)
        self.assertAlmostEqual(audit.final_speed_target_kt, audit.spawn_vapp_kt)
        self.assertTrue(audit.intercept_prediction["gate_reached"])
        self.assertLess(audit.intercept_prediction["gate_record"]["distance_to_threshold_m"], config.intercept_max_distance_m)
        self.assertGreater(audit.intercept_prediction["gate_record"]["distance_to_threshold_m"], 11000.0)
        self.assertLess(abs(audit.intercept_prediction["gate_record"]["lateral_deviation_m"]), 60.0)
        self.assertLess(audit.intercept_prediction["max_bank_deg"], 10.0)
        self.assertLessEqual(audit.intercept_prediction["max_roll_rate_deg_s"], 5.0)

    def test_setup_audit_flags_immediate_approach_risk(self) -> None:
        root = Path(__file__).resolve().parents[1]
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        bad = ScenarioConfig.from_dict(
            {
                **scenario.to_dict(),
                "name": "bad_immediate_approach",
                "spawn_distance_nm": 5.0,
                "lateral_offset_nm": 0.02,
                "intercept_angle_deg": 2.0,
            }
        )
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        audit = audit_legacy_xpcx_setup(bad, config, raw_config["plugin"])
        self.assertTrue(audit.approach_arms_at_spawn)
        self.assertFalse(audit.pass_setup_gate)
        self.assertIn("Final/APPROACH can arm immediately", "\n".join(audit.recommendations))

    def test_phase_gate_replay_finds_first_allowed_entry(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            records = [
                {
                    "state": asdict(
                        make_state(
                            distance_to_threshold_m=13000.0,
                            lateral_deviation_m=300.0,
                            heading_error_deg=12.0,
                            localizer_deviation_dots=0.5,
                            glideslope_deviation_dots=0.3,
                        )
                    ),
                    "reference": {"phase": "INTERCEPT"},
                },
                {
                    "state": asdict(
                        make_state(
                            distance_to_threshold_m=9000.0,
                            lateral_deviation_m=50.0,
                            heading_error_deg=5.0,
                            localizer_deviation_dots=0.4,
                            glideslope_deviation_dots=0.2,
                        )
                    ),
                    "reference": {"phase": "INTERCEPT"},
                },
            ]
            (run_dir / "telemetry.jsonl").write_text(
                "\n".join(json.dumps(record) for record in records) + "\n",
                encoding="utf-8",
            )
            replay = replay_final_entry_gates(run_dir, config)
            self.assertEqual(replay["first_allowed_final_entry"]["record_index"], 1)
            self.assertEqual(replay["closest_final_entry_candidate"]["record_index"], 1)
            self.assertTrue((run_dir / "phase_gate_replay.json").exists())

    def test_phase_gate_replay_reports_closest_miss(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            (run_dir / "report.md").write_text("# Run analysis: FAIL\n", encoding="utf-8")
            record = {
                "state": asdict(
                    make_state(
                        distance_to_threshold_m=14500.0,
                        lateral_deviation_m=242.0,
                        heading_error_deg=-8.3,
                        localizer_deviation_dots=0.55,
                        glideslope_deviation_dots=1.0,
                    )
                ),
                "reference": {"phase": "APPROACH"},
            }
            (run_dir / "telemetry.jsonl").write_text(json.dumps(record) + "\n", encoding="utf-8")
            replay = replay_final_entry_gates(run_dir, config)
            self.assertIsNone(replay["first_allowed_final_entry"])
            closest = replay["closest_final_entry_candidate"]
            self.assertIn("distance", closest["failed_reasons"])
            self.assertIn("lateral", closest["failed_reasons"])
            report = (run_dir / "report.md").read_text(encoding="utf-8")
            self.assertIn("Final-entry gate replay", report)
            self.assertIn("Closest candidate", report)
            self.assertTrue((run_dir / "phase_gate_replay.md").exists())
            replay_final_entry_gates(run_dir, config)
            report_after_second_replay = (run_dir / "report.md").read_text(encoding="utf-8")
            self.assertEqual(report_after_second_replay.count("Final-entry gate replay"), 1)

    def test_phase_gate_replay_forecasts_run_longer_when_lateral_converges(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            records = []
            for index, (distance_m, lateral_m) in enumerate(
                [(16000.0, 500.0), (15000.0, 300.0), (14500.0, 210.0)]
            ):
                records.append(
                    {
                        "state": asdict(
                            make_state(
                                sim_time_s=float(index),
                                distance_to_threshold_m=distance_m,
                                lateral_deviation_m=lateral_m,
                                heading_error_deg=5.0,
                                localizer_deviation_dots=0.4,
                                glideslope_deviation_dots=0.2,
                            )
                        ),
                        "reference": {"phase": "INTERCEPT"},
                    }
                )
            (run_dir / "telemetry.jsonl").write_text(
                "\n".join(json.dumps(record) for record in records) + "\n",
                encoding="utf-8",
            )
            replay = replay_final_entry_gates(run_dir, config)
            self.assertIsNone(replay["first_allowed_final_entry"])
            forecast = replay["final_entry_forecast"]
            self.assertTrue(forecast["projected_pass_lateral"])
            self.assertLessEqual(forecast["projected_lateral_abs_m"], config.intercept_lateral_arm_m)
            self.assertIn("Run the live episode longer", "\n".join(replay["recommendations"]))

    def test_phase_gate_replay_forecasts_lateral_tuning_needed(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        with tempfile.TemporaryDirectory() as tmp:
            run_dir = Path(tmp)
            records = []
            for index, (distance_m, lateral_m) in enumerate(
                [(15000.0, 226.0), (14000.0, 235.0), (12791.0, 242.0)]
            ):
                records.append(
                    {
                        "state": asdict(
                            make_state(
                                sim_time_s=float(index),
                                distance_to_threshold_m=distance_m,
                                lateral_deviation_m=lateral_m,
                                heading_error_deg=8.0,
                                localizer_deviation_dots=0.55,
                                glideslope_deviation_dots=1.0,
                            )
                        ),
                        "reference": {"phase": "INTERCEPT"},
                    }
                )
            (run_dir / "telemetry.jsonl").write_text(
                "\n".join(json.dumps(record) for record in records) + "\n",
                encoding="utf-8",
            )
            replay = replay_final_entry_gates(run_dir, config)
            forecast = replay["final_entry_forecast"]
            self.assertFalse(forecast["projected_pass_lateral"])
            self.assertIn("lateral", forecast["projected_failed_reasons"])
            self.assertIn("Tune lateral intercept", "\n".join(replay["recommendations"]))


class LegacyXpcxAdapterTests(unittest.TestCase):
    def test_xpcx_adapter_rejects_single_position_spike(self) -> None:
        scenario = ScenarioConfig.from_json(
            Path(__file__).resolve().parents[1] / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json"
        )
        good_lat, good_lon, good_alt = scenario.approach.spawn_position(12.0, 0.05)

        class Client:
            def __init__(self) -> None:
                self.calls = 0

            def getDREFs(self, refs):
                self.calls += 1
                lat = good_lat if self.calls == 1 else 68.1189575
                lon = good_lon if self.calls == 1 else 37.0448913
                values = {ref: math.nan for ref in refs}
                defaults = {
                    DEFAULT_DREFS["latitude_deg"]: lat,
                    DEFAULT_DREFS["longitude_deg"]: lon,
                    DEFAULT_DREFS["altitude_m"]: good_alt,
                    DEFAULT_DREFS["radio_altitude_ft"]: 3500.0,
                    DEFAULT_DREFS["indicated_airspeed_kias"]: 152.0,
                    DEFAULT_DREFS["true_airspeed_mps"]: 78.0,
                    DEFAULT_DREFS["ground_speed_mps"]: 82.0,
                    DEFAULT_DREFS["vertical_speed_mps"]: -4.5,
                    DEFAULT_DREFS["pitch_deg"]: 0.0,
                    DEFAULT_DREFS["roll_deg"]: 0.0,
                    DEFAULT_DREFS["yaw_deg"]: 70.0,
                    DEFAULT_DREFS["p_deg_s"]: 0.0,
                    DEFAULT_DREFS["q_deg_s"]: 0.0,
                    DEFAULT_DREFS["r_deg_s"]: 0.0,
                    DEFAULT_DREFS["normal_accel_g"]: 1.0,
                    DEFAULT_DREFS["hsi_hdef_dots"]: 0.2,
                    DEFAULT_DREFS["hsi_vdef_dots"]: -0.5,
                    DEFAULT_DREFS["nav1_hdef_dots"]: 0.2,
                    DEFAULT_DREFS["nav1_vdef_dots"]: -0.5,
                    DEFAULT_DREFS["hsi_dme_nm"]: 12.0,
                    DEFAULT_DREFS["fuel_total_kg"]: 30000.0,
                    DEFAULT_DREFS["flap_ratio"]: 0.75,
                    DEFAULT_DREFS["flap_config"]: 6.0,
                    DEFAULT_DREFS["gear_handle"]: 1.0,
                    DEFAULT_DREFS["throttle_ratio_all"]: 0.2,
                    DEFAULT_DREFS["speedbrake_ratio"]: 0.0,
                    DEFAULT_DREFS["stall_warning"]: 0.0,
                    DEFAULT_DREFS["stall_warning_flightmodel"]: 0.0,
                    DEFAULT_DREFS["overspeed_warning"]: 0.0,
                }
                values.update(defaults)
                return [values[ref] for ref in refs]

        adapter = XPlaneConnectXAdapter(client=Client(), use_subscriptions=False)
        first = adapter.read_state(scenario)
        second = adapter.read_state(scenario)

        self.assertGreater(first.distance_to_threshold_m, 20000.0)
        self.assertGreater(second.distance_to_threshold_m, 20000.0)
        self.assertLess(second.distance_to_threshold_m, first.distance_to_threshold_m)
        self.assertEqual(second.raw["position_spike_rejected"], 1.0)

    def test_xpcx_adapter_rejects_single_navigation_and_accel_spike(self) -> None:
        scenario = ScenarioConfig.from_json(
            Path(__file__).resolve().parents[1] / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json"
        )
        lat, lon, alt = scenario.approach.spawn_position(12.0, 0.05)

        class Client:
            def __init__(self) -> None:
                self.calls = 0

            def getDREFs(self, refs):
                self.calls += 1
                values = {ref: math.nan for ref in refs}
                hdef = 0.2 if self.calls == 1 else 66.0
                vdef = -0.5 if self.calls == 1 else 67.0
                normal_accel = 1.02 if self.calls == 1 else 68.0
                pitch = 1.0 if self.calls == 1 else 69.0
                roll = 2.0 if self.calls == 1 else 80.0
                defaults = {
                    DEFAULT_DREFS["latitude_deg"]: lat,
                    DEFAULT_DREFS["longitude_deg"]: lon,
                    DEFAULT_DREFS["altitude_m"]: alt,
                    DEFAULT_DREFS["radio_altitude_ft"]: 3500.0,
                    DEFAULT_DREFS["indicated_airspeed_kias"]: 152.0,
                    DEFAULT_DREFS["true_airspeed_mps"]: 78.0,
                    DEFAULT_DREFS["ground_speed_mps"]: 82.0,
                    DEFAULT_DREFS["vertical_speed_mps"]: -4.5,
                    DEFAULT_DREFS["pitch_deg"]: pitch,
                    DEFAULT_DREFS["roll_deg"]: roll,
                    DEFAULT_DREFS["yaw_deg"]: 70.0,
                    DEFAULT_DREFS["p_deg_s"]: 0.0,
                    DEFAULT_DREFS["q_deg_s"]: 0.0,
                    DEFAULT_DREFS["r_deg_s"]: 0.0,
                    DEFAULT_DREFS["normal_accel_g"]: normal_accel,
                    DEFAULT_DREFS["hsi_hdef_dots"]: hdef,
                    DEFAULT_DREFS["hsi_vdef_dots"]: vdef,
                    DEFAULT_DREFS["nav1_hdef_dots"]: hdef,
                    DEFAULT_DREFS["nav1_vdef_dots"]: vdef,
                    DEFAULT_DREFS["hsi_dme_nm"]: 12.0,
                    DEFAULT_DREFS["fuel_total_kg"]: 30000.0,
                    DEFAULT_DREFS["flap_ratio"]: 0.75,
                    DEFAULT_DREFS["flap_config"]: 6.0,
                    DEFAULT_DREFS["gear_handle"]: 1.0,
                    DEFAULT_DREFS["throttle_ratio_all"]: 0.2,
                    DEFAULT_DREFS["speedbrake_ratio"]: 0.0,
                    DEFAULT_DREFS["stall_warning"]: 0.0,
                    DEFAULT_DREFS["stall_warning_flightmodel"]: 0.0,
                    DEFAULT_DREFS["overspeed_warning"]: 0.0,
                }
                values.update(defaults)
                return [values[ref] for ref in refs]

        adapter = XPlaneConnectXAdapter(client=Client(), use_subscriptions=False)
        first = adapter.read_state(scenario)
        second = adapter.read_state(scenario)

        self.assertAlmostEqual(first.localizer_deviation_dots, 0.2)
        self.assertAlmostEqual(first.glideslope_deviation_dots, -0.5)
        self.assertAlmostEqual(first.normal_accel_g, 1.02)
        self.assertAlmostEqual(first.pitch_deg, 1.0)
        self.assertAlmostEqual(first.roll_deg, 2.0)
        self.assertAlmostEqual(second.localizer_deviation_dots, 0.2)
        self.assertAlmostEqual(second.glideslope_deviation_dots, -0.5)
        self.assertAlmostEqual(second.normal_accel_g, 1.02)
        self.assertAlmostEqual(second.pitch_deg, 1.0)
        self.assertAlmostEqual(second.roll_deg, 2.0)
        self.assertEqual(second.raw["hsi_hdef_dots_spike_rejected"], 1.0)
        self.assertEqual(second.raw["hsi_vdef_dots_spike_rejected"], 1.0)
        self.assertEqual(second.raw["normal_accel_spike_rejected"], 1.0)
        self.assertEqual(second.raw["pitch_deg_spike_rejected"], 1.0)
        self.assertEqual(second.raw["roll_deg_spike_rejected"], 1.0)

    def test_legacy_xpcx_state_preserves_old_controller_inputs(self) -> None:
        scenario = ScenarioConfig()
        state = make_state(
            altitude_m=1075.0,
            localizer_deviation_dots=-2.5,
            glideslope_deviation_dots=-0.4,
            heading_error_deg=-20.0,
            yaw_deg=55.0,
        )
        sim_state = simulator_state_from_approach_state(state, scenario)
        self.assertAlmostEqual(sim_state.baro_altitude_m, 1075.0)
        self.assertAlmostEqual(sim_state.localizer_deviation_dots, -2.5)
        self.assertAlmostEqual(sim_state.glideslope_deviation_dots, -0.4)
        self.assertAlmostEqual(sim_state.heading_error_deg, -20.0)

    def test_legacy_xpcx_gates_explain_intercept_hold(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        scenario = ScenarioConfig()
        state = make_state(
            altitude_m=1075.0,
            localizer_deviation_dots=-2.5,
            glideslope_deviation_dots=-0.4,
            heading_error_deg=-20.0,
            yaw_deg=55.0,
        )
        sim_state = simulator_state_from_approach_state(state, scenario)
        loc_captured, gs_ready = legacy_phase_gates(sim_state, config)
        self.assertFalse(loc_captured)
        self.assertTrue(gs_ready)
        reference, diagnostics = reference_from_legacy("INTERCEPT", state, sim_state, config, flap_cmd=1.0)
        self.assertEqual(reference.phase, "INTERCEPT")
        self.assertGreater(diagnostics.altitude_error_m, 0.0)
        self.assertAlmostEqual(reference.reference_altitude_m, config.intercept_altitude_m)

    def test_legacy_xpcx_tuned_gate_waits_for_aligned_final_entry(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        scenario = ScenarioConfig()
        too_wide = simulator_state_from_approach_state(
            make_state(
                localizer_deviation_dots=0.2,
                glideslope_deviation_dots=0.2,
                heading_error_deg=5.0,
                yaw_deg=70.0,
                lateral_deviation_m=300.0,
                distance_to_threshold_m=9000.0,
            ),
            scenario,
        )
        too_far = simulator_state_from_approach_state(
            make_state(
                localizer_deviation_dots=0.2,
                glideslope_deviation_dots=0.2,
                heading_error_deg=5.0,
                yaw_deg=70.0,
                lateral_deviation_m=40.0,
                distance_to_threshold_m=15000.0,
            ),
            scenario,
        )
        aligned = simulator_state_from_approach_state(
            make_state(
                localizer_deviation_dots=0.2,
                glideslope_deviation_dots=0.2,
                heading_error_deg=5.0,
                yaw_deg=70.0,
                lateral_deviation_m=40.0,
                distance_to_threshold_m=9000.0,
            ),
            scenario,
        )
        self.assertFalse(legacy_phase_gates(too_wide, config)[0])
        self.assertFalse(legacy_phase_gates(too_far, config)[0])
        self.assertTrue(legacy_phase_gates(aligned, config)[0])
        too_wide_diag = legacy_phase_gate_diagnostics(too_wide, config)
        too_far_diag = legacy_phase_gate_diagnostics(too_far, config)
        aligned_diag = legacy_phase_gate_diagnostics(aligned, config)
        self.assertIn("lateral", too_wide_diag["failed"])
        self.assertIn("distance", too_far_diag["failed"])
        self.assertEqual(aligned_diag["failed"], ())

    def test_two_pid_controller_holds_intercept_until_final_entry_gate(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        scenario = ScenarioConfig()
        controller = TwoPidApproachController(config)
        too_far = simulator_state_from_approach_state(
            make_state(
                sim_time_s=1.0,
                localizer_deviation_dots=0.1,
                glideslope_deviation_dots=0.1,
                heading_error_deg=2.0,
                yaw_deg=73.0,
                lateral_deviation_m=80.0,
                distance_to_threshold_m=15000.0,
            ),
            scenario,
        )
        too_wide = simulator_state_from_approach_state(
            make_state(
                sim_time_s=2.0,
                localizer_deviation_dots=0.1,
                glideslope_deviation_dots=0.1,
                heading_error_deg=2.0,
                yaw_deg=73.0,
                lateral_deviation_m=130.0,
                distance_to_threshold_m=9000.0,
            ),
            scenario,
        )
        aligned = simulator_state_from_approach_state(
            make_state(
                sim_time_s=3.0,
                localizer_deviation_dots=0.1,
                glideslope_deviation_dots=0.1,
                heading_error_deg=2.0,
                yaw_deg=73.0,
                lateral_deviation_m=40.0,
                distance_to_threshold_m=9000.0,
            ),
            scenario,
        )
        controller.update(too_far)
        self.assertEqual(controller.phase, "INTERCEPT")
        controller.update(too_wide)
        self.assertEqual(controller.phase, "INTERCEPT")
        controller.update(aligned)
        self.assertEqual(controller.phase, "APPROACH")

    def test_legacy_xpcx_command_mapping_uses_airbrake_mm_ratio(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        command = approach_command_from_legacy(
            ControlCommand(elevator_cmd_g=3.0, aileron_cmd_deg=-2.0, throttle_left_norm=0.2, throttle_right_norm=0.4, airbrake_cmd_mm=27.5),
            config,
            flap_cmd=0.75,
        )
        self.assertAlmostEqual(command.pitch_cmd_deg, 3.0)
        self.assertAlmostEqual(command.roll_cmd_deg, -2.0)
        self.assertAlmostEqual(command.throttle_norm, 0.3)
        self.assertAlmostEqual(command.speedbrake_ratio, 0.5)
        self.assertAlmostEqual(command.flaps_cmd, 0.75)

    def test_legacy_flaps_schedule_matches_udp_bridge_config(self) -> None:
        raw = {
            "managed_flaps": True,
            "managed_flaps_schedule": [
                {"max_kias": 145.0, "ratio": 1.0},
                {"max_kias": 165.0, "ratio": 0.75},
                {"max_kias": 185.0, "ratio": 0.5},
            ],
        }
        self.assertAlmostEqual(legacy_flaps_command(120.0 * 0.514444, raw), 1.0)
        self.assertAlmostEqual(legacy_flaps_command(160.0 * 0.514444, raw), 0.75)
        self.assertAlmostEqual(legacy_flaps_command(180.0 * 0.514444, raw), 0.5)

    def test_managed_speed_target_decelerates_to_vapp_on_final(self) -> None:
        plugin_config = {
            "managed_speed_target": True,
            "final_speed_target_additive_kt": 0.0,
            "intercept_speed_target_additive_kt": 10.0,
            "intercept_speed_limit_kt": 160.0,
            "speed_decel_start_m": 11000.0,
            "final_speed_distance_m": 6500.0,
        }
        far = managed_speed_target_mps(
            "INTERCEPT",
            make_state(distance_to_threshold_m=14000.0, vapp_mps=146.0 * 0.514444, vapp_kt=146.0),
            plugin_config,
        )
        mid = managed_speed_target_mps(
            "INTERCEPT",
            make_state(distance_to_threshold_m=8750.0, vapp_mps=146.0 * 0.514444, vapp_kt=146.0),
            plugin_config,
        )
        final = managed_speed_target_mps(
            "APPROACH",
            make_state(distance_to_threshold_m=5000.0, vapp_mps=146.0 * 0.514444, vapp_kt=146.0),
            plugin_config,
        )
        self.assertAlmostEqual(far / 0.514444, 156.0)
        self.assertAlmostEqual(mid / 0.514444, 151.0)
        self.assertAlmostEqual(final / 0.514444, 146.0)

    def test_udp_controller_final_speed_schedule_is_opt_in_and_smooth(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json")
        controller = TwoPidApproachController(config)
        controller.phase = "APPROACH"
        state = simulator_state_from_approach_state(
            make_state(distance_to_threshold_m=5000.0),
            ScenarioConfig(),
        )

        target, active, progress = controller._scheduled_speed_target_mps(state)
        self.assertEqual(target, config.speed_target_mps)
        self.assertFalse(active)
        self.assertEqual(progress, 0.0)

        config.final_speed_target_mps = 72.0
        config.final_speed_schedule_start_distance_m = 6500.0
        config.final_speed_schedule_full_distance_m = 1500.0

        far, far_active, far_progress = controller._scheduled_speed_target_mps(
            replace(state, distance_to_threshold_m=7000.0)
        )
        mid, mid_active, mid_progress = controller._scheduled_speed_target_mps(
            replace(state, distance_to_threshold_m=4000.0)
        )
        final, final_active, final_progress = controller._scheduled_speed_target_mps(
            replace(state, distance_to_threshold_m=1000.0)
        )

        self.assertEqual(far, config.speed_target_mps)
        self.assertFalse(far_active)
        self.assertEqual(far_progress, 0.0)
        self.assertTrue(mid_active)
        self.assertAlmostEqual(mid_progress, 0.5)
        self.assertAlmostEqual(mid, (config.speed_target_mps + config.final_speed_target_mps) / 2.0)
        self.assertTrue(final_active)
        self.assertEqual(final_progress, 1.0)
        self.assertEqual(final, config.final_speed_target_mps)

    def test_prefinal_vertical_profile_leads_glideslope_in_intercept(self) -> None:
        scenario = ScenarioConfig.from_json(
            Path(__file__).resolve().parents[1] / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json"
        )
        state = make_state(
            distance_to_threshold_m=19000.0,
            altitude_m=scenario.approach.reference_altitude_m(19000.0),
            reference_altitude_m=scenario.approach.reference_altitude_m(19000.0),
            ground_speed_mps=80.0,
            indicated_airspeed_mps=78.0,
        )
        target_altitude_m, diag = prefinal_vertical_reference_altitude_m(
            state,
            scenario,
            {
                "managed_prefinal_vertical_profile": True,
                "prefinal_vertical_lookahead_s": 10.0,
                "prefinal_vertical_lookahead_min_m": 200.0,
                "prefinal_vertical_lookahead_max_m": 1000.0,
            },
        )
        expected_distance_m = 19000.0 - 800.0
        self.assertAlmostEqual(target_altitude_m, scenario.approach.reference_altitude_m(expected_distance_m))
        self.assertLess(target_altitude_m, state.reference_altitude_m)
        self.assertTrue(diag["prefinal_vertical_profile_enabled"])
        self.assertAlmostEqual(diag["prefinal_vertical_lookahead_m"], 800.0)

    def test_smooth_lateral_director_limits_initial_bank_command(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        director = SmoothLateralDirector(command_rate_limit_deg_s=4.0)
        state = make_state(
            sim_time_s=10.0,
            yaw_deg=57.0,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=1073.0,
            distance_to_threshold_m=22226.0,
            localizer_deviation_dots=0.0,
        )
        first, diag = director.update("INTERCEPT", state, legacy_roll_cmd_deg=13.0, config=config)
        second, _diag2 = director.update("INTERCEPT", make_state(**{**asdict(state), "sim_time_s": 11.0}), 13.0, config)
        self.assertLess(abs(first), 1.0)
        self.assertLessEqual(abs(second), 4.5)
        self.assertEqual(diag["lateral_guidance_source"], "geometry")
        self.assertLess(float(diag["lookahead_m"]), 4300.0)
        self.assertLess(float(diag["lateral_target_heading_deg"]), 62.0)

    def test_tuned_v2_lateral_director_uses_configured_lookahead(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        director = lateral_director_from_plugin_config(raw_config["plugin"])
        far_state = make_state(
            sim_time_s=9.0,
            yaw_deg=63.0,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=913.0,
            distance_to_threshold_m=26856.0,
            localizer_deviation_dots=-1.1,
        )
        _far_roll_cmd, far_diag = director.update("INTERCEPT", far_state, legacy_roll_cmd_deg=0.0, config=config)
        self.assertAlmostEqual(float(far_diag["lookahead_m"]), 850.0, places=1)
        self.assertEqual(far_diag["lookahead_source"], "final_entry_gate")
        self.assertLess(float(far_diag["lateral_target_heading_deg"]), 55.0)

        state = make_state(
            sim_time_s=10.0,
            yaw_deg=67.8,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=124.0,
            distance_to_threshold_m=12000.0,
            localizer_deviation_dots=-0.24,
        )
        roll_cmd, diag = director.update("INTERCEPT", state, legacy_roll_cmd_deg=0.0, config=config)
        self.assertAlmostEqual(float(diag["lookahead_m"]), 720.0, places=1)
        self.assertEqual(diag["lookahead_source"], "distance_ratio")
        self.assertEqual(diag["lateral_guidance_source"], "geometry")
        self.assertGreater(float(diag["lateral_target_heading_deg"]), 64.0)
        self.assertLess(float(diag["lateral_target_heading_deg"]), 66.0)
        self.assertGreater(abs(roll_cmd), 0.1)

    def test_smooth_lateral_director_damps_large_offset_overshoot(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        director = SmoothLateralDirector(
            command_rate_limit_deg_s=90.0,
            max_intercept_bank_deg=8.0,
            large_offset_capture_enabled=True,
            large_offset_capture_lateral_m=900.0,
            large_offset_release_lateral_m=180.0,
            large_offset_lookahead_ratio=0.18,
            large_offset_lookahead_min_m=1800.0,
            large_offset_lookahead_max_m=5200.0,
            large_offset_max_correction_deg=18.0,
            large_offset_bank_scale=0.8,
            large_offset_overshoot_scale=0.35,
        )
        far_left = make_state(
            sim_time_s=10.0,
            yaw_deg=75.0,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=-2213.0,
            distance_to_threshold_m=20850.0,
            localizer_deviation_dots=2.5,
        )
        _first_roll, first_diag = director.update("INTERCEPT", far_left, legacy_roll_cmd_deg=0.0, config=config)

        overshot_right = make_state(
            **{
                **asdict(far_left),
                "sim_time_s": 11.0,
                "yaw_deg": 93.0,
                "lateral_deviation_m": 320.0,
                "localizer_deviation_dots": -0.62,
            }
        )
        roll_cmd, overshoot_diag = director.update("INTERCEPT", overshot_right, 0.0, config)

        self.assertEqual(first_diag["lateral_guidance_source"], "large_offset_capture")
        self.assertEqual(overshoot_diag["lateral_guidance_source"], "large_offset_overshoot_damp")
        self.assertAlmostEqual(float(overshoot_diag["large_offset_capture_active"]), 1.0)
        self.assertAlmostEqual(float(overshoot_diag["large_offset_overshoot_active"]), 1.0)
        self.assertAlmostEqual(float(overshoot_diag["large_offset_scale"]), 0.35)
        self.assertLessEqual(abs(roll_cmd), 8.0 * 0.8 * 0.35 + 1e-6)
        self.assertGreater(float(overshoot_diag["lateral_target_heading_deg"]), 72.0)
        self.assertLess(float(overshoot_diag["lateral_target_heading_deg"]), 75.1)

    def test_tuned_v2_lateral_director_uses_path_following_on_final(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        director = lateral_director_from_plugin_config(raw_config["plugin"])
        wide_final = make_state(
            sim_time_s=10.0,
            yaw_deg=67.8,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=124.0,
            distance_to_threshold_m=12000.0,
            localizer_deviation_dots=-0.24,
        )
        _roll_cmd, wide_diag = director.update("APPROACH", wide_final, legacy_roll_cmd_deg=0.0, config=config)
        self.assertEqual(wide_diag["lateral_guidance_source"], "path_following")
        self.assertEqual(float(wide_diag["approach_path_following_active"]), 1.0)
        self.assertAlmostEqual(float(wide_diag["approach_path_lookahead_m"]), 2640.0, places=1)
        self.assertGreater(float(wide_diag["lateral_target_heading_deg"]), 72.0)
        self.assertLess(float(wide_diag["lateral_target_heading_deg"]), 72.3)

        centered_final = make_state(
            **{
                **asdict(wide_final),
                "sim_time_s": 11.0,
                "lateral_deviation_m": 35.0,
                "localizer_deviation_dots": -0.12,
            }
        )
        _roll_cmd2, centered_diag = director.update("APPROACH", centered_final, 0.0, config)
        self.assertEqual(centered_diag["lateral_guidance_source"], "path_following")
        self.assertGreater(float(centered_diag["lateral_target_heading_deg"]), 74.0)
        self.assertLess(float(centered_diag["lateral_target_heading_deg"]), 74.3)

        near_final = make_state(
            **{
                **asdict(wide_final),
                "sim_time_s": 12.0,
                "distance_to_threshold_m": 3000.0,
                "lateral_deviation_m": 72.0,
                "localizer_deviation_dots": -0.30,
            }
        )
        _roll_cmd3, near_diag = director.update("APPROACH", near_final, 0.0, config)
        self.assertEqual(near_diag["lateral_guidance_source"], "path_following")
        self.assertAlmostEqual(float(near_diag["approach_path_following_active"]), 1.0)
        self.assertGreater(float(near_diag["lateral_target_heading_deg"]), 70.4)
        self.assertLess(float(near_diag["lateral_target_heading_deg"]), 70.8)

    def test_tuned_v2_lateral_director_keeps_intercept_until_inside_lateral_gate(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        director = lateral_director_from_plugin_config(raw_config["plugin"])
        state = make_state(
            sim_time_s=10.0,
            yaw_deg=67.2,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=99.5,
            distance_to_threshold_m=12000.0,
            localizer_deviation_dots=-0.17,
        )

        _roll_cmd, diag = director.update("INTERCEPT", state, legacy_roll_cmd_deg=0.0, config=config)

        self.assertEqual(diag["lateral_guidance_source"], "runway_align")
        self.assertGreater(float(diag["lateral_target_heading_deg"]), 72.0)
        self.assertLess(float(diag["lateral_target_heading_deg"]), 74.0)
        self.assertAlmostEqual(float(diag["course_blend_weight"]), 1.0)

    def test_tuned_v2_lateral_director_defers_runway_align_until_final_gate(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        director = lateral_director_from_plugin_config(raw_config["plugin"])
        early_axis = make_state(
            sim_time_s=10.0,
            yaw_deg=69.1,
            roll_deg=0.0,
            p_deg_s=0.0,
            runway_heading_deg=75.074,
            lateral_deviation_m=14.3,
            distance_to_threshold_m=22002.0,
            localizer_deviation_dots=0.16,
        )

        _roll_cmd, early_diag = director.update("INTERCEPT", early_axis, legacy_roll_cmd_deg=0.0, config=config)

        self.assertEqual(early_diag["lateral_guidance_source"], "geometry_course_blend")
        self.assertAlmostEqual(float(early_diag["lateral_align_latched"]), 0.0)

        captured_axis = make_state(
            **{
                **asdict(early_axis),
                "sim_time_s": 11.0,
                "distance_to_threshold_m": 12500.0,
            }
        )
        _roll_cmd2, captured_diag = director.update("INTERCEPT", captured_axis, 0.0, config)

        self.assertEqual(captured_diag["lateral_guidance_source"], "runway_align")
        self.assertAlmostEqual(float(captured_diag["lateral_align_latched"]), 1.0)
        self.assertGreater(float(captured_diag["lateral_target_heading_deg"]), 75.0)
        self.assertLess(float(captured_diag["lateral_target_heading_deg"]), 76.0)

        mild_drift = make_state(
            **{
                **asdict(captured_axis),
                "sim_time_s": 12.0,
                "yaw_deg": 70.6,
                "lateral_deviation_m": 138.5,
                "localizer_deviation_dots": -0.09,
            }
        )
        _roll_cmd3, drift_diag = director.update("INTERCEPT", mild_drift, 0.0, config)

        self.assertEqual(drift_diag["lateral_guidance_source"], "runway_align")
        self.assertAlmostEqual(float(drift_diag["lateral_align_latched"]), 1.0)
        self.assertLess(float(drift_diag["lateral_align_lateral_correction_deg"]), 0.0)
        self.assertGreater(float(drift_diag["lateral_target_heading_deg"]), 72.0)
        self.assertLess(float(drift_diag["lateral_target_heading_deg"]), 74.0)

    def test_smooth_command_director_limits_pitch_throttle_and_speedbrake(self) -> None:
        director = SmoothCommandDirector(
            max_pitch_command_rate_deg_s=2.0,
            max_throttle_rate_per_s=0.10,
            max_speedbrake_rate_per_s=0.20,
        )
        state1 = make_state(
            sim_time_s=1.0,
            pitch_deg=0.0,
            throttle_norm=0.20,
            speedbrake_ratio=0.0,
        )
        legacy1 = ControlCommand(
            elevator_cmd_g=8.0,
            aileron_cmd_deg=0.0,
            throttle_left_norm=0.6,
            throttle_right_norm=0.6,
            airbrake_cmd_mm=55.0,
        )
        approach1 = approach_command_from_legacy(legacy1, load_config(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json"), 0.75)
        smoothed_legacy1, smoothed_approach1, diag1 = director.update(state1, legacy1, approach1, {})
        self.assertAlmostEqual(smoothed_approach1.pitch_cmd_deg, 0.1)
        self.assertAlmostEqual(smoothed_legacy1.elevator_cmd_g, 0.1)
        self.assertAlmostEqual(smoothed_approach1.throttle_norm, 0.205)
        self.assertAlmostEqual(smoothed_approach1.speedbrake_ratio, 0.01)
        self.assertAlmostEqual(diag1["smooth_pitch_command_rate_limit_deg_s"], 2.0)

        state2 = make_state(
            sim_time_s=2.0,
            pitch_deg=0.0,
            throttle_norm=0.20,
            speedbrake_ratio=0.0,
        )
        smoothed_legacy2, smoothed_approach2, _diag2 = director.update(state2, legacy1, approach1, {})
        self.assertAlmostEqual(smoothed_approach2.pitch_cmd_deg, 2.1)
        self.assertAlmostEqual(smoothed_legacy2.throttle_left_norm, 0.305)
        self.assertAlmostEqual(smoothed_approach2.speedbrake_ratio, 0.21)

    def test_cascade_v3_enters_glideslope_track_with_course_lock_diagnostics(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_roll_command_rate_deg_s": 999.0,
            "v3_pitch_command_rate_deg_s": 999.0,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        aligned = make_state(
            sim_time_s=10.0,
            yaw_deg=74.0,
            heading_error_deg=-1.0,
            lateral_deviation_m=40.0,
            localizer_deviation_dots=-0.2,
            glideslope_deviation_dots=0.2,
            distance_to_threshold_m=9000.0,
            altitude_m=650.0,
            reference_altitude_m=650.0,
            vertical_speed_mps=-3.5,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, command, reference, diagnostics = controller.update(aligned)

        self.assertEqual(reference.phase, "GLIDESLOPE_TRACK")
        self.assertEqual(command.mode, "cascade_v3")
        self.assertEqual(diagnostics["controller_mode"], "cascade_v3")
        self.assertLess(abs(float(diagnostics["v3_target_track_deg"]) - aligned.runway_heading_deg), 14.1)
        self.assertLess(float(diagnostics["v3_target_track_deg"]), aligned.runway_heading_deg)
        self.assertLess(abs(command.roll_cmd_deg), 6.1)
        self.assertTrue(command.valid)

    def test_cascade_v3_keeps_intercept_angle_until_lateral_capture(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_lateral_sign": -1.0,
            "v3_max_track_correction_deg": 14.0,
            "v3_intercept_min_correction_deg": 10.0,
            "v3_intercept_min_loc_dots": 0.25,
            "v3_roll_command_rate_deg_s": 999.0,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        not_captured = make_state(
            sim_time_s=15.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=260.0,
            localizer_deviation_dots=-0.30,
            glideslope_deviation_dots=0.2,
            distance_to_threshold_m=22000.0,
            altitude_m=1200.0,
            reference_altitude_m=1050.0,
            vertical_speed_mps=-3.5,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, _command, reference, diagnostics = controller.update(not_captured)

        self.assertEqual(reference.phase, "INTERCEPT_ARC")
        self.assertAlmostEqual(float(diagnostics["v3_intercept_floor_active"]), 1.0)
        self.assertLessEqual(
            float(diagnostics["v3_target_track_deg"]),
            not_captured.runway_heading_deg - 9.9,
        )

    def test_cascade_v3_recapture_floor_in_localizer_track(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_lateral_sign": -1.0,
            "v3_max_track_correction_deg": 14.0,
            "v3_intercept_min_correction_deg": 10.0,
            "v3_intercept_min_loc_dots": 0.25,
            "v3_roll_command_rate_deg_s": 999.0,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        controller.phase = "LOCALIZER_TRACK"
        drifting = make_state(
            sim_time_s=16.0,
            yaw_deg=72.0,
            heading_error_deg=-3.0,
            lateral_deviation_m=230.0,
            localizer_deviation_dots=-0.32,
            glideslope_deviation_dots=0.2,
            distance_to_threshold_m=23000.0,
            altitude_m=1100.0,
            reference_altitude_m=1000.0,
            vertical_speed_mps=-3.5,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, _command, reference, diagnostics = controller.update(drifting)

        self.assertEqual(reference.phase, "LOCALIZER_TRACK")
        self.assertAlmostEqual(float(diagnostics["v3_intercept_floor_active"]), 1.0)
        self.assertLessEqual(
            float(diagnostics["v3_target_track_deg"]),
            drifting.runway_heading_deg - 9.9,
        )

    def test_cascade_v3_arms_glideslope_and_holds_when_below_ils(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_pitch_command_rate_deg_s": 999.0,
            "v3_gs_arm_distance_m": 22000.0,
            "v3_gs_arm_hold_min_dots": 0.02,
            "v3_gs_arm_climb_gain_mps_per_dot": 1.2,
            "v3_max_climb_mps": 1.2,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        below_ils_before_capture = make_state(
            sim_time_s=18.0,
            yaw_deg=73.0,
            heading_error_deg=-2.0,
            lateral_deviation_m=80.0,
            localizer_deviation_dots=-0.2,
            glideslope_deviation_dots=1.2,
            distance_to_threshold_m=19000.0,
            altitude_m=1150.0,
            reference_altitude_m=1020.0,
            vertical_speed_mps=-3.2,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, command, reference, diagnostics = controller.update(below_ils_before_capture)

        self.assertEqual(reference.phase, "GS_ARM")
        self.assertEqual(diagnostics["vertical_guidance_mode"], "gs_arm_hold_until_capture")
        self.assertEqual(diagnostics["v3_vertical_error_source"], "ils_gs_arm_hold")
        self.assertGreaterEqual(float(diagnostics["v3_target_vs_mps"]), 0.0)
        self.assertLessEqual(float(diagnostics["v3_target_vs_mps"]), 1.2)
        self.assertGreater(command.pitch_cmd_deg, 1.0)
        self.assertAlmostEqual(command.flaps_cmd, 0.5)

    def test_cascade_v3_phase_flaps_do_not_go_full_when_slow_far_out(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_phase_flaps_enabled": True,
            "v3_intercept_flaps_ratio": 0.25,
            "v3_gs_arm_flaps_ratio": 0.50,
            "v3_glideslope_flaps_ratio": 0.75,
            "v3_final_flaps_ratio": 1.0,
            "v3_final_flaps_distance_m": 6500.0,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        slow_far_out = make_state(
            sim_time_s=19.0,
            yaw_deg=62.0,
            heading_error_deg=-13.0,
            lateral_deviation_m=380.0,
            localizer_deviation_dots=-0.4,
            glideslope_deviation_dots=0.0,
            distance_to_threshold_m=24000.0,
            altitude_m=1250.0,
            reference_altitude_m=1100.0,
            vertical_speed_mps=-5.0,
            ground_speed_mps=62.0,
            indicated_airspeed_mps=58.0,
        )

        _legacy, command, reference, _diagnostics = controller.update(slow_far_out)

        self.assertEqual(reference.phase, "INTERCEPT_ARC")
        self.assertAlmostEqual(command.flaps_cmd, 0.25)

    def test_cascade_v3_holds_platform_before_glideslope_arm(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_pitch_command_rate_deg_s": 999.0,
            "v3_platform_hold_until_gs_track": True,
            "v3_platform_max_descent_mps": 0.8,
            "v3_gs_arm_distance_m": 18000.0,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        far_from_capture = make_state(
            sim_time_s=20.0,
            yaw_deg=62.0,
            heading_error_deg=-13.0,
            lateral_deviation_m=380.0,
            localizer_deviation_dots=-0.4,
            glideslope_deviation_dots=-1.4,
            distance_to_threshold_m=24000.0,
            altitude_m=1120.0,
            reference_altitude_m=900.0,
            vertical_speed_mps=-4.8,
            ground_speed_mps=76.0,
            indicated_airspeed_mps=74.0,
        )

        _legacy, command, reference, diagnostics = controller.update(far_from_capture)

        self.assertEqual(reference.phase, "INTERCEPT_ARC")
        self.assertEqual(diagnostics["vertical_guidance_mode"], "platform_altitude_hold")
        self.assertEqual(diagnostics["v3_vertical_error_source"], "platform_hold")
        self.assertAlmostEqual(float(diagnostics["v3_target_vs_mps"]), 0.0)
        self.assertGreater(command.pitch_cmd_deg, 2.0)

    def test_cascade_v3_recapture_floor_in_glideslope_track(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_lateral_sign": -1.0,
            "v3_max_track_correction_deg": 14.0,
            "v3_intercept_min_correction_deg": 10.0,
            "v3_intercept_min_loc_dots": 0.25,
            "v3_roll_command_rate_deg_s": 999.0,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        controller.phase = "GLIDESLOPE_TRACK"
        drifting = make_state(
            sim_time_s=17.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=240.0,
            localizer_deviation_dots=-0.55,
            glideslope_deviation_dots=0.1,
            distance_to_threshold_m=12000.0,
            altitude_m=760.0,
            reference_altitude_m=755.0,
            vertical_speed_mps=-3.5,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, _command, reference, diagnostics = controller.update(drifting)

        self.assertEqual(reference.phase, "GLIDESLOPE_TRACK")
        self.assertAlmostEqual(float(diagnostics["v3_intercept_floor_active"]), 1.0)
        self.assertLessEqual(
            float(diagnostics["v3_target_track_deg"]),
            drifting.runway_heading_deg - 9.9,
        )

    def test_cascade_v3_prefinal_vertical_uses_three_degree_path(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_pitch_command_rate_deg_s": 999.0,
            "v3_platform_hold_until_gs_track": False,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        prefinal = make_state(
            sim_time_s=30.0,
            yaw_deg=63.0,
            heading_error_deg=-12.0,
            lateral_deviation_m=900.0,
            localizer_deviation_dots=-1.4,
            glideslope_deviation_dots=-2.0,
            distance_to_threshold_m=12000.0,
            altitude_m=900.0,
            reference_altitude_m=680.0,
            vertical_speed_mps=-2.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, command, reference, diagnostics = controller.update(prefinal)

        self.assertEqual(reference.phase, "INTERCEPT_ARC")
        self.assertEqual(diagnostics["vertical_guidance_mode"], "prefinal_glidepath_fpa")
        self.assertLess(float(diagnostics["v3_target_vs_mps"]), -3.5)
        self.assertGreater(float(diagnostics["v3_target_vs_mps"]), -5.9)
        self.assertLess(command.pitch_cmd_deg, -1.5)

    def test_cascade_v3_positive_glideslope_error_reduces_descent(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_pitch_command_rate_deg_s": 999.0,
            "v3_platform_hold_until_gs_track": False,
            "v3_gs_vs_error_gain_mps_per_dot": 1.6,
            "v3_vertical_error_gain_mps_per_m": 0.025,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        controller.phase = "GLIDESLOPE_TRACK"
        below_path = make_state(
            sim_time_s=40.0,
            yaw_deg=72.0,
            heading_error_deg=-3.0,
            lateral_deviation_m=80.0,
            localizer_deviation_dots=-0.2,
            glideslope_deviation_dots=0.8,
            distance_to_threshold_m=9000.0,
            altitude_m=760.0,
            reference_altitude_m=690.0,
            vertical_speed_mps=-4.2,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, command, reference, diagnostics = controller.update(below_path)

        nominal_descent = -below_path.ground_speed_mps * math.tan(math.radians(scenario.approach.glideslope_deg))
        self.assertEqual(reference.phase, "GLIDESLOPE_TRACK")
        self.assertEqual(diagnostics["v3_vertical_error_source"], "ils_glideslope")
        self.assertGreater(float(diagnostics["v3_target_vs_mps"]), nominal_descent)
        self.assertGreater(command.pitch_cmd_deg, 0.5)

    def test_cascade_v3_prefinal_uses_ils_protection_when_below_glidepath(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        plugin_config = {
            **raw_config["plugin"],
            "v3_pitch_command_rate_deg_s": 999.0,
            "v3_platform_hold_until_gs_track": False,
            "v3_gs_arm_distance_m": 18000.0,
            "v3_gs_prefinal_protection_distance_m": 22000.0,
            "v3_gs_prefinal_protection_min_dots": 0.05,
            "v3_gs_vs_error_gain_mps_per_dot": 3.0,
            "v3_vertical_error_gain_mps_per_m": 0.025,
        }
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, plugin_config, scenario)
        controller.phase = "LOCALIZER_TRACK"
        below_ils_but_geometrically_high = make_state(
            sim_time_s=45.0,
            yaw_deg=70.0,
            heading_error_deg=-5.0,
            lateral_deviation_m=120.0,
            localizer_deviation_dots=-0.2,
            glideslope_deviation_dots=0.4,
            distance_to_threshold_m=19000.0,
            altitude_m=1200.0,
            reference_altitude_m=1100.0,
            vertical_speed_mps=-4.0,
            ground_speed_mps=78.0,
            indicated_airspeed_mps=76.0,
        )

        _legacy, command, reference, diagnostics = controller.update(below_ils_but_geometrically_high)

        nominal_descent = -below_ils_but_geometrically_high.ground_speed_mps * math.tan(
            math.radians(scenario.approach.glideslope_deg)
        )
        self.assertEqual(reference.phase, "LOCALIZER_TRACK")
        self.assertEqual(diagnostics["v3_vertical_error_source"], "ils_prefinal_protection")
        self.assertGreater(float(diagnostics["v3_target_vs_mps"]), nominal_descent)
        self.assertGreater(command.pitch_cmd_deg, -0.2)

    def test_cascade_v3_locks_to_runway_course_near_threshold(self) -> None:
        root = Path(__file__).resolve().parents[1]
        config = load_config(root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json")
        raw_config = json.loads((root / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json").read_text(encoding="utf-8"))
        scenario = ScenarioConfig.from_json(root / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json")
        controller = CascadeV3ApproachController(config, raw_config["plugin"], scenario)
        near_threshold = make_state(
            sim_time_s=20.0,
            yaw_deg=75.0,
            heading_error_deg=-0.1,
            lateral_deviation_m=45.0,
            localizer_deviation_dots=-0.4,
            glideslope_deviation_dots=0.0,
            distance_to_threshold_m=500.0,
            altitude_m=230.0,
            reference_altitude_m=230.0,
        )

        _legacy, _command, _reference, diagnostics = controller.update(near_threshold)

        self.assertAlmostEqual(float(diagnostics["v3_course_lock_weight"]), 0.0)
        self.assertAlmostEqual(float(diagnostics["v3_target_track_deg"]), near_threshold.runway_heading_deg)

    def test_rate_damped_inner_loop_uses_body_rates(self) -> None:
        class Adapter:
            def __init__(self) -> None:
                self.drefs = []

            def _send_dref(self, ref: str, value: float) -> None:
                self.drefs.append((ref, value))

            def _apply_throttle(self, value: float) -> None:
                self.drefs.append(("throttle", value))

            def _set_flaps(self, value: float) -> None:
                self.drefs.append(("flaps", value))

        command = ControlCommand(elevator_cmd_g=4.0, aileron_cmd_deg=5.0, airbrake_cmd_mm=0.0)
        approach_command = ApproachCommand(pitch_cmd_deg=4.0, roll_cmd_deg=5.0, throttle_norm=0.22, speedbrake_ratio=0.0)
        state = make_state(pitch_deg=1.0, roll_deg=1.0, q_deg_s=2.5, p_deg_s=5.0, normal_accel_g=1.1)
        adapter = Adapter()

        feedback = _apply_legacy_xpcx_command(
            adapter,
            command,
            approach_command,
            state,
            {
                "inner_loop_mode": "rate_damped",
                "pitch_hold_kp": 0.10,
                "roll_hold_kp": 0.045,
                "max_yoke_pitch_ratio": 0.50,
                "max_yoke_roll_ratio": 0.35,
                "inner_pitch_rate_kp": 0.03,
                "inner_roll_rate_kp": 0.022,
            },
        )

        self.assertEqual(feedback["inner_loop_mode"], "rate_damped")
        self.assertLess(feedback["pitch_ratio"], 0.30)
        self.assertLess(feedback["roll_ratio"], 0.18)
        self.assertIn(("yoke_heading_ratio", 0.0), adapter.drefs)


class Step3DatasetSelectionTests(unittest.TestCase):
    def test_pid_sweep_passes_spawn_retries_without_precheck(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenario_file = root / "scenario.json"
            config_file = root / "controller.json"
            out_dir = root / "out"
            scenario_file.write_text("{}", encoding="utf-8")
            config_file.write_text("{}", encoding="utf-8")
            args = argparse.Namespace(
                max_seconds=1.0,
                first_telemetry_timeout_s=1.0,
                stop_after_threshold_s=1.0,
                stop_after_wow_s=1.0,
                min_stop_after_spawn_s=1.0,
                abort_roll_deg=18.0,
                abort_vs_mps=24.0,
                early_reject_after_s=-1.0,
                early_reject_min_distance_m=3000.0,
                early_reject_max_abs_hdef=0.0,
                early_reject_max_abs_gerr_m=0.0,
                early_reject_min_ias_mps=0.0,
                early_reject_max_ias_mps=0.0,
                early_reject_max_abs_vs_mps=0.0,
                early_reject_large_lateral_min_start_m=0.0,
                early_reject_large_lateral_min_progress_ratio=0.0,
                midcourse_reject_after_s=-1.0,
                midcourse_reject_min_distance_m=2500.0,
                midcourse_reject_max_distance_m=9000.0,
                midcourse_reject_max_abs_latdev_m=0.0,
                midcourse_reject_max_abs_heading_error_deg=0.0,
                midcourse_reject_max_abs_gerr_m=0.0,
                midcourse_reject_min_gerr_m=0.0,
                midcourse_reject_max_gerr_m=0.0,
                midcourse_reject_min_ias_mps=0.0,
                midcourse_reject_max_ias_mps=0.0,
                midcourse_reject_min_vs_mps=0.0,
                midcourse_reject_max_vs_mps=0.0,
                midcourse_reject_max_abs_vs_mps=0.0,
                midcourse_reject_max_abs_pitch_cmd_deg=0.0,
                midcourse_reject_max_abs_roll_cmd_deg=0.0,
                health_check_after_s=-1.0,
                health_check_min_distance_m=2500.0,
                health_check_max_abs_hdef=1.2,
                health_check_max_abs_gerr_m=85.0,
                health_check_min_ias_mps=58.0,
                health_check_max_ias_mps=92.0,
                health_check_max_abs_vs_mps=14.0,
                dry_run=False,
                post_spawn_precheck=False,
                post_spawn_retries=2,
                post_spawn_probe_timeout_s=4.0,
                post_spawn_probe_min_packets=3,
                post_spawn_max_ias_error_kt=35.0,
                post_spawn_min_ias_kt=110.0,
                post_spawn_max_abs_vs_mps=10.0,
                post_spawn_max_distance_error_m=2500.0,
            )

            with patch("scripts.run_pid_candidate_sweep.subprocess.run") as run_mock:
                run_mock.return_value.returncode = 0
                _run_collect(scenario_file, {"config": config_file}, out_dir, args)

            command = run_mock.call_args.args[0]
            self.assertIn("--post-spawn-retries", command)
            retry_index = command.index("--post-spawn-retries")
            self.assertEqual(command[retry_index + 1], "2")
            self.assertIn("--no-post-spawn-precheck", command)

    def test_export_candidate_prefers_clean_accepted_label_over_lower_score_warning(self) -> None:
        def candidate(name: str, score: float, early_drop: float, min_ias: float = 140.0) -> dict:
            warning = early_drop >= 14.0
            return {
                "profile": name,
                "score": {"score": score},
                "quality": {
                    "accepted": True,
                    "flags": [],
                    "warnings": ["early_vertical_drop"] if warning else [],
                    "threshold_violations": [],
                    "threshold": {
                        "radio_altitude_m": 25.0,
                        "ias_kt": 155.0,
                        "vertical_speed_mps": -2.0,
                        "localizer_dots": 0.1,
                        "real_geometric_error_m": -12.0,
                        "heading_error_deg": 1.0,
                    },
                    "post_spawn": {},
                    "early_segment": {
                        "max_abs_vertical_speed_mps": early_drop,
                        "min_vertical_speed_mps": -early_drop,
                        "vertical_drop_mps": early_drop,
                        "vertical_drop_warning": warning,
                        "min_ias_kt": min_ias,
                    },
                    "final_segment": {"max_abs_vertical_speed_mps": 8.0},
                },
            }

        row = {
            "best_profile": "fast_but_rough",
            "selection_policy": "accepted_then_score",
            "candidate_results": [
                candidate("fast_but_rough", 70.0, 15.3),
                candidate("slower_clean", 84.0, 13.6),
            ],
        }

        selected, features, policy = _export_candidate(row)

        self.assertEqual(selected["profile"], "slower_clean")
        self.assertEqual(policy, "quality_weight_then_objective_then_score")
        self.assertEqual(features["quality_weight"], 1.0)

    def test_export_candidate_downweights_low_early_speed_even_without_warning(self) -> None:
        row = {
            "best_profile": "low_speed",
            "selection_policy": "accepted_then_score",
            "candidate_results": [
                {
                    "profile": "low_speed",
                    "score": {"score": 10.0},
                    "quality": {
                        "accepted": True,
                        "warnings": [],
                        "early_segment": {
                            "max_abs_vertical_speed_mps": 8.0,
                            "min_vertical_speed_mps": -8.0,
                            "vertical_drop_mps": 8.0,
                            "min_ias_kt": 110.0,
                        },
                    },
                }
            ],
        }

        _selected, features, _policy = _export_candidate(row)

        self.assertEqual(features["quality_weight"], 0.5)

    def test_export_candidate_downweights_high_or_climbing_threshold(self) -> None:
        row = {
            "best_profile": "high_climbing",
            "selection_policy": "accepted_then_score",
            "candidate_results": [
                {
                    "profile": "high_climbing",
                    "score": {"score": 10.0},
                    "quality": {
                        "accepted": True,
                        "warnings": ["threshold_upward_vertical_speed", "threshold_high_above_profile"],
                        "early_segment": {
                            "max_abs_vertical_speed_mps": 8.0,
                            "min_vertical_speed_mps": -8.0,
                            "vertical_drop_mps": 8.0,
                            "min_ias_kt": 145.0,
                        },
                        "threshold": {
                            "vertical_speed_mps": 5.3,
                            "real_geometric_error_m": -21.0,
                        },
                    },
                }
            ],
        }

        _selected, features, _policy = _export_candidate(row)

        self.assertEqual(features["quality_weight"], 0.5)
        self.assertIn(
            features["pid_tuning_diagnosis"]["primary"],
            {"threshold_crossing_too_high", "vertical_high_profile_caveat"},
        )

    def test_export_candidate_rejects_stale_accepted_label_with_large_lateral_deviation(self) -> None:
        row = {
            "best_profile": "stale_accepted_side_offset",
            "selection_policy": "accepted_then_score",
            "candidate_results": [
                {
                    "profile": "stale_accepted_side_offset",
                    "score": {"score": 10.0},
                    "quality": {
                        "accepted": True,
                        "flags": [],
                        "warnings": [],
                        "threshold_violations": [],
                        "threshold": {
                            "radio_altitude_m": 20.1,
                            "ias_kt": 142.7,
                            "vertical_speed_mps": 0.0,
                            "localizer_dots": 0.283,
                            "lateral_deviation_m": -21.1,
                            "real_geometric_error_m": -10.0,
                            "heading_error_deg": 2.4,
                        },
                        "early_segment": {"max_abs_vertical_speed_mps": 8.0, "min_ias_kt": 145.0},
                    },
                }
            ],
        }

        _selected, features, policy = _export_candidate(row)

        self.assertEqual(policy, "accepted_then_score")
        self.assertFalse(features["accepted"])
        self.assertEqual(features["quality_weight"], 0.0)
        self.assertIn("threshold_lateral_deviation_out_of_window", features["flags"])

    def test_export_candidate_rejects_stale_accepted_label_with_loose_loc_or_heading(self) -> None:
        row = {
            "best_profile": "stale_accepted_loose_axis",
            "selection_policy": "accepted_then_score",
            "candidate_results": [
                {
                    "profile": "stale_accepted_loose_axis",
                    "score": {"score": 10.0},
                    "quality": {
                        "accepted": True,
                        "flags": [],
                        "warnings": [],
                        "threshold_violations": [],
                        "threshold": {
                            "radio_altitude_m": 24.0,
                            "ias_kt": 142.7,
                            "vertical_speed_mps": -1.0,
                            "localizer_dots": 0.6,
                            "lateral_deviation_m": 4.0,
                            "real_geometric_error_m": -10.0,
                            "heading_error_deg": 4.0,
                        },
                        "early_segment": {"max_abs_vertical_speed_mps": 8.0, "min_ias_kt": 145.0},
                    },
                }
            ],
        }

        _selected, features, policy = _export_candidate(row)

        self.assertEqual(policy, "accepted_then_score")
        self.assertFalse(features["accepted"])
        self.assertEqual(features["quality_weight"], 0.0)
        self.assertIn("threshold_localizer_out_of_window", features["flags"])
        self.assertIn("threshold_heading_out_of_window", features["flags"])

    def test_export_candidate_diagnoses_lateral_under_tuned_candidate(self) -> None:
        row = {
            "best_profile": "late_capture",
            "selection_policy": "score_no_accepted",
            "candidate_results": [
                {
                    "profile": "late_capture",
                    "score": {"score": 88.0},
                    "quality": {
                        "accepted": False,
                        "flags": [
                            "threshold_not_in_acceptance_window",
                            "threshold_localizer_out_of_window",
                        ],
                        "warnings": [],
                        "threshold_violations": ["threshold_localizer_out_of_window"],
                        "threshold": {
                            "localizer_dots": 1.1,
                            "heading_error_deg": 4.0,
                            "real_geometric_error_m": -8.0,
                            "radio_altitude_m": 25.0,
                            "vertical_speed_mps": -2.0,
                        },
                        "pre_threshold": {
                            "max_abs_roll_cmd_deg": 5.0,
                            "max_abs_pitch_cmd_deg": 4.0,
                        },
                    },
                }
            ],
        }

        _selected, features, _policy = _export_candidate(row)

        diagnosis = features["pid_tuning_diagnosis"]
        self.assertEqual(diagnosis["primary"], "lateral_under_tuned_or_late_capture")
        self.assertEqual(diagnosis["severity"], "hard_fail")
        self.assertIn("threshold_localizer_dots", diagnosis["evidence"])

    def test_export_candidate_diagnoses_loc_invalid_lateral_miss(self) -> None:
        row = {
            "best_profile": "late_geometric_capture",
            "selection_policy": "score_no_accepted",
            "candidate_results": [
                {
                    "profile": "late_geometric_capture",
                    "score": {"score": 88.0},
                    "quality": {
                        "accepted": False,
                        "flags": [
                            "threshold_not_in_acceptance_window",
                            "threshold_lateral_deviation_out_of_window",
                        ],
                        "warnings": [],
                        "threshold_violations": ["threshold_lateral_deviation_out_of_window"],
                        "threshold": {
                            "localizer_dots": None,
                            "lateral_deviation_m": 38.0,
                            "heading_error_deg": 4.0,
                            "real_geometric_error_m": -8.0,
                            "radio_altitude_m": 25.0,
                            "vertical_speed_mps": -2.0,
                        },
                        "pre_threshold": {
                            "max_abs_roll_cmd_deg": 5.0,
                            "max_abs_pitch_cmd_deg": 4.0,
                        },
                    },
                }
            ],
        }

        _selected, features, _policy = _export_candidate(row)

        diagnosis = features["pid_tuning_diagnosis"]
        self.assertEqual(diagnosis["primary"], "lateral_under_tuned_or_late_capture")
        self.assertEqual(diagnosis["evidence"]["threshold_lateral_deviation_m"], 38.0)

    def test_export_candidate_diagnoses_vertical_over_tuned_candidate(self) -> None:
        row = {
            "best_profile": "hard_sink",
            "selection_policy": "score_no_accepted",
            "candidate_results": [
                {
                    "profile": "hard_sink",
                    "score": {"score": 120.0, "pitch_cmd_saturation_ratio": 0.02},
                    "quality": {
                        "accepted": False,
                        "flags": ["vertical_speed_spike"],
                        "warnings": [],
                        "threshold_violations": [],
                        "threshold": {
                            "localizer_dots": 0.1,
                            "heading_error_deg": 1.0,
                            "real_geometric_error_m": 2.0,
                            "radio_altitude_m": 22.0,
                            "vertical_speed_mps": -8.5,
                        },
                        "final_segment": {"max_abs_vertical_speed_mps": 12.6},
                        "pre_threshold": {
                            "max_abs_roll_cmd_deg": 4.0,
                            "max_abs_pitch_cmd_deg": 6.0,
                        },
                    },
                }
            ],
        }

        _selected, features, _policy = _export_candidate(row)

        diagnosis = features["pid_tuning_diagnosis"]
        self.assertEqual(diagnosis["primary"], "vertical_over_tuned_or_underdamped")
        self.assertEqual(diagnosis["severity"], "hard_fail")
        self.assertEqual(diagnosis["evidence"]["threshold_vertical_speed_mps"], -8.5)

    def test_score_penalizes_climbing_high_lateral_and_pegged_gs_at_threshold(self) -> None:
        def record(
            seq: int,
            distance_m: float,
            gerr_m: float,
            vs_mps: float,
            loc: float,
            hdg: float,
            gs_dots: float,
        ) -> dict:
            return {
                "seq": seq,
                "state": {
                    "distance_to_threshold_m": distance_m,
                    "radio_altitude_m": 30.0,
                    "ias_mps": 77.0,
                    "vertical_speed_mps": vs_mps,
                },
                "errors": {
                    "real_geometric_error_m": gerr_m,
                    "glideslope_dots": gs_dots,
                    "localizer_dots": loc,
                    "heading_deg": hdg,
                },
                "command": {"pitch_cmd_deg": 1.0},
            }

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            good = root / "good.jsonl"
            bad = root / "bad.jsonl"
            good.write_text(
                "\n".join(
                    json.dumps(item)
                    for item in [
                        record(1, 1000.0, -8.0, -3.0, 0.05, 0.4, 0.1),
                        record(2, 0.0, -8.0, -2.0, 0.05, 0.4, 0.1),
                    ]
                )
                + "\n",
                encoding="utf-8",
            )
            bad.write_text(
                "\n".join(
                    json.dumps(item)
                    for item in [
                        record(1, 1000.0, -21.0, -3.0, 0.05, 0.4, -1.2),
                        record(2, 0.0, -21.0, 5.3, 0.52, 2.5, -2.5),
                    ]
                )
                + "\n",
                encoding="utf-8",
            )

            good_score = score_records({"scenario": "good", "artifacts": {"telemetry_jsonl": "good.jsonl"}}, root)
            bad_score = score_records({"scenario": "bad", "artifacts": {"telemetry_jsonl": "bad.jsonl"}}, root)

        self.assertGreater(bad_score.score, good_score.score + 40.0)
        self.assertAlmostEqual(bad_score.threshold_vertical_speed_mps, 5.3)
        self.assertAlmostEqual(bad_score.threshold_localizer_dots, 0.52)
        self.assertAlmostEqual(bad_score.threshold_glideslope_dots, -2.5)


if __name__ == "__main__":
    unittest.main()
