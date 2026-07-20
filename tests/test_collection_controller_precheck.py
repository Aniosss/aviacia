from __future__ import annotations

import inspect
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from scripts.collect_xppython_scenarios import (
    _controller_snapshot_from_pairs,
    _read_available_controller_line,
    _system_id_tick_analysis,
    _system_id_diagnostic_complete,
    _touchdown_bounce_from_telemetry,
    _threshold_timeout_without_touchdown,
    _effective_post_spawn_velocity_lock_s,
    _detached_background_creationflags,
    _hidden_console_creationflags,
    _post_spawn_settle_duration_s,
    _startup_command_inhibit_duration_s,
    _startup_arm_hold_duration_s,
    _post_spawn_precheck_from_controller_output,
    _startup_precheck_trace,
    _prepare_collection_output,
    _vertical_oscillation_report,
    collection_spawn_payload,
    expected_spawn_plugin_version,
    run_controller_for_scenario,
)


SCENARIO = {
    "spawn_distance_nm": 12.0,
    "initial_speed_kt": 160.0,
}


def controller_line(
    sequence: int,
    vertical_speed_mps: float,
    pitch_deg: float,
    *,
    phase: str = "INTERCEPT",
    distance_m: float = 22000.0,
    ias_mps: float = 80.0,
    lateral_deviation_m: float = 0.0,
) -> str:
    return (
        f"seq={sequence:06d} phase={phase} dist={distance_m:.1f} ra=1300.0 "
        f"ias={ias_mps:.1f} gs=81.0 vs={vertical_speed_mps:+.1f} "
        f"pitch={pitch_deg:+.1f} roll=+0.0 hdg=75.0 hdef=+0.0 "
        f"gerr=+0.0 wow=0 latdev={lateral_deviation_m:+.1f}\n"
    )


class ControllerOutputPrecheckTests(unittest.TestCase):
    def test_system_id_analysis_uses_high_rate_controller_ticks(self) -> None:
        def row(time_s: float, stage: str, *, active: bool, delta: float) -> dict[str, object]:
            return {
                "sim_time_s": time_s,
                "phase": "APPROACH",
                "state": {"vertical_speed_mps": -4.0, "pitch_deg": 0.0, "q_deg_s": 0.01},
                "command": {"elevator_cmd_g": -0.7 + delta},
                "guidance": {
                    "system_id_pitch_pulse_experiment_stage": stage,
                    "system_id_pitch_pulse_active": active,
                    "system_id_pitch_pulse_delta_deg": delta,
                    "system_id_pitch_pulse_base_demand_held": True,
                    "system_id_pitch_pulse_base_command_deg": -0.7,
                    "system_id_pitch_pulse_reason": "active" if active else stage,
                    "system_id_pitch_pulse_require_quasi_stationary": True,
                    "system_id_pitch_pulse_target_vs_error_mps": 0.05,
                    "system_id_pitch_pulse_max_abs_target_vs_error_mps": 0.35,
                    "system_id_pitch_pulse_vertical_accel_mps2": 0.01,
                    "system_id_pitch_pulse_max_abs_vs_accel_mps2": 0.2,
                    "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": 0.15,
                },
            }

        rows = [row(index * 0.05, "prehold", active=False, delta=0.0) for index in range(5)]
        rows += [row((index + 5) * 0.05, "pulse", active=True, delta=-0.3) for index in range(5)]
        rows += [row((index + 10) * 0.05, "posthold", active=False, delta=0.0) for index in range(5)]
        with tempfile.TemporaryDirectory() as tmp:
            ticks_path = Path(tmp) / "controller_ticks.jsonl"
            ticks_path.write_text(
                "".join(json.dumps(item) + "\n" for item in rows),
                encoding="utf-8",
            )
            report = _system_id_tick_analysis(ticks_path)

        self.assertTrue(report["available"])
        self.assertEqual(report["source_contract"], "high_rate_controller_ticks_only")
        self.assertTrue(report["pitch_ticks"]["pulse_observed"])
        self.assertTrue(report["stationary"]["stationary_reduced_order_trace_eligible"])

    def test_hidden_console_flag_is_zero_off_windows(self) -> None:
        with mock.patch("scripts.collect_xppython_scenarios.os.name", "posix"):
            self.assertEqual(_hidden_console_creationflags(), 0)

    def test_controller_is_detached_from_a_windows_console(self) -> None:
        with (
            mock.patch("scripts.collect_xppython_scenarios.os.name", "nt"),
            mock.patch("scripts.collect_xppython_scenarios.subprocess.DETACHED_PROCESS", 0x8, create=True),
            mock.patch("scripts.collect_xppython_scenarios.subprocess.CREATE_NEW_PROCESS_GROUP", 0x200, create=True),
            mock.patch("scripts.collect_xppython_scenarios.subprocess.CREATE_NO_WINDOW", 0x08000000, create=True),
        ):
            self.assertEqual(_detached_background_creationflags(), 0x08000208)

    def test_touchdown_bounce_observation_requires_wow_release_above_threshold(self) -> None:
        packets = [
            {"weight_on_wheels": 1, "radio_altitude_m": 0.2},
            {"weight_on_wheels": 0, "radio_altitude_m": 0.5},
            {"weight_on_wheels": 0, "radio_altitude_m": 1.1},
        ]

        bounced, snapshot = _touchdown_bounce_from_telemetry(packets, 0.75)

        self.assertTrue(bounced)
        self.assertEqual(snapshot, packets[-1])

    def test_touchdown_bounce_observation_ignores_ground_packets(self) -> None:
        bounced, snapshot = _touchdown_bounce_from_telemetry(
            [{"weight_on_wheels": 1, "radio_altitude_m": 2.0}],
            0.75,
        )

        self.assertFalse(bounced)
        self.assertIsNone(snapshot)

    def test_controller_snapshot_retains_crab_aware_recovery_diagnostics(self) -> None:
        snapshot = _controller_snapshot_from_pairs(
            {
                "uhr": "-6.15",
                "uhc": "-4.24",
                "uhe": "-1.91",
                "cwr": "-6.40",
                "cwf": "-5.65",
                "ucr": "1",
            },
            elapsed_after_spawn_s=1.0,
        )

        self.assertTrue(snapshot["converging_lateral_recovery_active"])
        self.assertAlmostEqual(snapshot["unstable_heading_error_raw_deg"], -6.15)
        self.assertAlmostEqual(snapshot["unstable_heading_crab_correction_deg"], -4.24)
        self.assertAlmostEqual(snapshot["unstable_heading_error_effective_deg"], -1.91)
        self.assertAlmostEqual(snapshot["crosswind_guidance_raw_mps"], -6.40)
        self.assertAlmostEqual(snapshot["crosswind_guidance_filtered_mps"], -5.65)

    def test_threshold_timeout_only_rejects_an_airborne_overflight(self) -> None:
        self.assertTrue(
            _threshold_timeout_without_touchdown(
                threshold_seen_at=10.0,
                touchdown_seen_at=None,
                now=31.0,
                stop_after_threshold_s=20.0,
            )
        )
        self.assertFalse(
            _threshold_timeout_without_touchdown(
                threshold_seen_at=10.0,
                touchdown_seen_at=20.0,
                now=31.0,
                stop_after_threshold_s=20.0,
            )
        )

    def test_system_id_diagnostic_stop_is_explicit_and_keeps_a_response_tail(self) -> None:
        self.assertFalse(
            _system_id_diagnostic_complete(
                completed_seen_at=10.0,
                now=12.0,
                stop_after_system_id_complete_s=-1.0,
            )
        )
        self.assertFalse(
            _system_id_diagnostic_complete(
                completed_seen_at=10.0,
                now=11.9,
                stop_after_system_id_complete_s=2.0,
            )
        )
        self.assertTrue(
            _system_id_diagnostic_complete(
                completed_seen_at=10.0,
                now=12.0,
                stop_after_system_id_complete_s=2.0,
            )
        )

    def test_startup_precheck_trace_preserves_collector_elapsed_packets(self) -> None:
        trace = _startup_precheck_trace(
            [
                {
                    "attempt": 1,
                    "spawn_sent_at": 123.0,
                    "settle_after_spawn_s": 2.0,
                    "probe_observation_s": 6.0,
                    "post_spawn_precheck": {
                        "ok": True,
                        "violations": [],
                        "telemetry": {
                            "packets": [
                                {"elapsed_after_spawn_s": 0.0, "ias_kt": 29.0},
                                {"elapsed_after_spawn_s": 1.0, "ias_kt": 55.0},
                            ]
                        },
                    },
                }
            ]
        )

        self.assertIsNotNone(trace)
        self.assertEqual(trace["schema_version"], 1)
        self.assertEqual(trace["attempts"][0]["packet_count"], 2)
        self.assertEqual(trace["attempts"][0]["packets"][0]["elapsed_after_spawn_s"], 0.0)

    def test_offline_precheck_does_not_claim_live_capture_timing(self) -> None:
        output = "".join(controller_line(10 + index, -3.0, 1.0) for index in range(3))

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=3,
            max_ias_error_kt=35.0,
            min_ias_kt=110.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=2500.0,
        )

        self.assertEqual(
            [packet["elapsed_after_spawn_s"] for packet in result["telemetry"]["packets"]],
            [0.0, 0.0, 0.0],
        )

    def test_vertical_oscillation_gate_rejects_sustained_pitch_hunting(self) -> None:
        snapshots = [
            {
                "elapsed_after_spawn_s": float(index * 2),
                "pitch_deg": pitch,
                "pitch_cmd_deg": command,
            }
            for index, (pitch, command) in enumerate(
                [
                    (-0.8, -1.8),
                    (-1.7, -2.8),
                    (-0.5, -0.7),
                    (1.0, 1.6),
                    (0.1, 0.4),
                    (-1.1, -2.0),
                    (0.2, 0.8),
                    (1.1, 2.1),
                ]
            )
        ]

        report = _vertical_oscillation_report(
            snapshots,
            window_s=30.0,
            min_pitch_peak_to_peak_deg=2.0,
            min_pitch_command_peak_to_peak_deg=3.0,
            min_turn_delta_deg=0.25,
            min_direction_reversals=3,
        )

        self.assertIsNotNone(report)
        self.assertEqual(report["reason"], "vertical_oscillation")
        self.assertGreaterEqual(report["pitch_direction_reversals"], 3)

    def test_vertical_oscillation_gate_allows_one_smooth_capture_correction(self) -> None:
        snapshots = [
            {
                "elapsed_after_spawn_s": float(index * 2),
                "pitch_deg": pitch,
                "pitch_cmd_deg": command,
            }
            for index, (pitch, command) in enumerate(
                [
                    (2.2, 2.0),
                    (1.8, 1.5),
                    (1.1, 0.8),
                    (0.5, 0.2),
                    (0.1, -0.2),
                    (-0.2, -0.4),
                    (-0.3, -0.5),
                    (-0.4, -0.5),
                ]
            )
        ]

        self.assertIsNone(
            _vertical_oscillation_report(
                snapshots,
                window_s=30.0,
                min_pitch_peak_to_peak_deg=2.0,
                min_pitch_command_peak_to_peak_deg=3.0,
                min_turn_delta_deg=0.25,
                min_direction_reversals=3,
            )
        )

    def test_vertical_oscillation_gate_ignores_startup_stabilization_transient(self) -> None:
        snapshots = [
            {
                "elapsed_after_spawn_s": float(index * 2),
                "phase": "STARTUP_STABILIZE",
                "pitch_deg": pitch,
                "pitch_cmd_deg": command,
            }
            for index, (pitch, command) in enumerate(
                [
                    (-1.6, -2.8),
                    (1.2, 1.6),
                    (-1.1, -2.0),
                    (1.4, 2.1),
                    (-1.3, -2.3),
                    (1.0, 1.8),
                ]
            )
        ]

        self.assertIsNone(
            _vertical_oscillation_report(
                snapshots,
                window_s=30.0,
                min_pitch_peak_to_peak_deg=2.0,
                min_pitch_command_peak_to_peak_deg=3.0,
                min_turn_delta_deg=0.25,
                min_direction_reversals=3,
            )
        )

    def test_vertical_oscillation_gate_ignores_normal_flare_and_rollout(self) -> None:
        snapshots = [
            {
                "elapsed_after_spawn_s": float(index * 2),
                "phase": phase,
                "pitch_deg": pitch,
                "pitch_cmd_deg": command,
            }
            for index, (phase, pitch, command) in enumerate(
                [
                    ("APPROACH", -0.4, -0.2),
                    ("APPROACH", -0.2, -0.6),
                    ("FLARE", -0.7, -1.8),
                    ("FLARE", -0.3, -0.1),
                    ("FLARE", 0.2, 1.4),
                    ("FLARE", 0.6, 2.0),
                    ("ROLLOUT", -1.0, 1.6),
                    ("ROLLOUT", -0.5, 0.8),
                ]
            )
        ]

        self.assertIsNone(
            _vertical_oscillation_report(
                snapshots,
                window_s=30.0,
                min_pitch_peak_to_peak_deg=2.0,
                min_pitch_command_peak_to_peak_deg=3.0,
                min_turn_delta_deg=0.25,
                min_direction_reversals=3,
            )
        )

    def test_controller_stdout_reader_does_not_block_at_eof_and_reads_appended_line(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "controller_stdout.txt"
            path.write_text("existing\n", encoding="utf-8")
            with path.open("r", encoding="utf-8") as reader:
                reader.seek(0, 2)
                self.assertEqual(_read_available_controller_line(path, reader), "")
                with path.open("a", encoding="utf-8") as writer:
                    writer.write("seq=000001 phase=INTERCEPT\n")
                self.assertEqual(
                    _read_available_controller_line(path, reader),
                    "seq=000001 phase=INTERCEPT\n",
                )
                self.assertEqual(_read_available_controller_line(path, reader), "")

    def test_post_spawn_settle_waits_for_declared_velocity_lock(self) -> None:
        self.assertEqual(
            _post_spawn_settle_duration_s(
                {"settle_after_load_s": 10.0, "post_spawn_velocity_lock_s": 22.0},
                1.0,
            ),
            22.0,
        )
        self.assertEqual(_post_spawn_settle_duration_s({}, 1.0), 1.0)

    def test_effective_velocity_lock_matches_spawn_plugin_bound(self) -> None:
        self.assertEqual(
            _effective_post_spawn_velocity_lock_s({"post_spawn_velocity_lock_s": 22.0}),
            15.0,
        )
        self.assertEqual(_effective_post_spawn_velocity_lock_s({"post_spawn_velocity_lock_s": -1.0}), 0.0)
        self.assertEqual(_effective_post_spawn_velocity_lock_s({}), 0.0)

    def test_startup_stabilizer_waits_for_velocity_lock_release(self) -> None:
        self.assertEqual(_startup_command_inhibit_duration_s(15.0), 15.0)
        self.assertEqual(_startup_command_inhibit_duration_s(8.0), 8.0)

    def test_collection_spawn_payload_uses_safe_trim_only_when_scenario_omits_it(self) -> None:
        payload, applied = collection_spawn_payload(SCENARIO)

        self.assertEqual(
            applied,
            {
                "initial_pitch_deg": 6.0,
                "initial_vertical_speed_mps": -3.5,
                "post_spawn_velocity_lock_s": 15.0,
                "post_spawn_velocity_lock_pitch_deg": 0.0,
                "post_spawn_velocity_lock_vertical_speed_mps": -4.0,
            },
        )
        self.assertEqual(payload["scenario"]["initial_pitch_deg"], 6.0)
        self.assertEqual(payload["scenario"]["initial_vertical_speed_mps"], -3.5)
        self.assertEqual(payload["scenario"]["post_spawn_velocity_lock_s"], 15.0)
        self.assertEqual(payload["scenario"]["post_spawn_velocity_lock_pitch_deg"], 0.0)
        self.assertEqual(payload["scenario"]["post_spawn_velocity_lock_vertical_speed_mps"], -4.0)
        self.assertEqual(payload["scenario"]["spawn_altitude_bias_m"], 0.0)

    def test_collection_spawn_payload_preserves_explicit_trim_and_adds_missing_lock(self) -> None:
        payload, applied = collection_spawn_payload(
            {**SCENARIO, "initial_pitch_deg": 3.25, "initial_vertical_speed_mps": -1.5}
        )

        self.assertEqual(
            applied,
            {
                "post_spawn_velocity_lock_s": 15.0,
                "post_spawn_velocity_lock_pitch_deg": 0.0,
                "post_spawn_velocity_lock_vertical_speed_mps": -4.0,
            },
        )
        self.assertEqual(payload["scenario"]["initial_pitch_deg"], 3.25)
        self.assertEqual(payload["scenario"]["initial_vertical_speed_mps"], -1.5)
        self.assertEqual(payload["scenario"]["post_spawn_velocity_lock_s"], 15.0)
        self.assertEqual(payload["scenario"]["post_spawn_velocity_lock_pitch_deg"], 0.0)
        self.assertEqual(payload["scenario"]["post_spawn_velocity_lock_vertical_speed_mps"], -4.0)

    def test_snapshot_retains_controller_abort_reason(self) -> None:
        snapshot = _controller_snapshot_from_pairs(
            {
                "seq": "000042",
                "phase": "ABORT",
                "abr": "unstable_lateral_deviation+heading_error",
                "dca": "1",
                "dcr": "active",
                "dkg": "0.050",
                "dcl": "+0.64",
                "dcc": "+1.08",
                "dci": "+1.72",
            },
            42.0,
        )

        self.assertEqual(snapshot["phase"], "ABORT")
        self.assertEqual(snapshot["drift_compensation_reason"], "active")
        self.assertEqual(snapshot["drift_compensation_lateral_gain_deg_per_m"], 0.05)
        self.assertEqual(snapshot["drift_compensation_lateral_correction_deg"], 0.64)
        self.assertEqual(snapshot["drift_compensation_crosswind_correction_deg"], 1.08)
        self.assertEqual(snapshot["abort_reason"], "unstable_lateral_deviation+heading_error")

    def test_accepts_stable_controller_owned_telemetry(self) -> None:
        output = "".join(controller_line(10 + index, -3.5, 2.0) for index in range(12))

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=12,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["telemetry"]["stage"], "controller_stdout")
        self.assertEqual(result["telemetry"]["packet_count"], 12)

    def test_rejects_unstable_sink_from_controller_owned_telemetry(self) -> None:
        output = "".join(controller_line(10 + index, -8.0, 2.0) for index in range(12))

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=12,
        )

        self.assertFalse(result["ok"])
        self.assertIn("post_spawn_tail_vertical_speed_unstable", result["violations"])

    def test_rejects_spawn_lateral_offset_that_does_not_match_scenario(self) -> None:
        scenario = {**SCENARIO, "lateral_offset_nm": 0.0077}
        output = "".join(
            controller_line(10 + index, -3.5, 2.0, lateral_deviation_m=-134.0)
            for index in range(12)
        )

        result = _post_spawn_precheck_from_controller_output(
            scenario,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
            max_lateral_offset_error_m=85.0,
        )

        self.assertFalse(result["ok"])
        self.assertIn("post_spawn_lateral_offset_mismatch", result["violations"])
        self.assertIn("post_spawn_tail_lateral_offset_unstable", result["violations"])

    def test_accepts_intentional_large_lateral_offset_when_magnitude_matches(self) -> None:
        scenario = {**SCENARIO, "lateral_offset_nm": -0.75}
        output = "".join(
            controller_line(10 + index, -3.5, 2.0, lateral_deviation_m=1389.0)
            for index in range(12)
        )

        result = _post_spawn_precheck_from_controller_output(
            scenario,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
            max_lateral_offset_error_m=85.0,
        )

        self.assertTrue(result["ok"])

    def test_accepts_initial_geometry_before_ias_priming_and_checks_recovery_tail(self) -> None:
        scenario = {**SCENARIO, "lateral_offset_nm": -0.10575}
        output = "".join(
            controller_line(
                10 + index,
                -2.0,
                2.0,
                ias_mps=14.3 if index == 0 else 84.7,
                lateral_deviation_m=-195.8 if index == 0 else -30.0,
            )
            for index in range(12)
        )

        result = _post_spawn_precheck_from_controller_output(
            scenario,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=35.0,
            min_ias_kt=110.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
            max_lateral_offset_error_m=85.0,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["packet_selection"]["selected_packet_index"], 0)
        self.assertLess(result["checks"]["ias_kt"], 110.0)

    def test_allows_tail_lateral_closure_from_an_intentional_large_offset(self) -> None:
        scenario = {**SCENARIO, "lateral_offset_nm": 0.65}
        output = "".join(
            controller_line(10 + index, -3.5, 2.0, lateral_deviation_m=1203.8 - index * 35.0)
            for index in range(12)
        )

        result = _post_spawn_precheck_from_controller_output(
            scenario,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
            max_lateral_offset_error_m=85.0,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["stability"]["max_lateral_offset_growth_m"], 0.0)

    def test_allows_expected_lateral_transport_during_small_offset_intercept(self) -> None:
        scenario = {**SCENARIO, "lateral_offset_nm": -0.07, "intercept_angle_deg": -10.0}
        output = "".join(
            controller_line(
                10 + index,
                -3.5,
                2.0,
                distance_m=22000.0 - index * 200.0,
                lateral_deviation_m=130.0 + index * 30.0,
            )
            for index in range(12)
        )

        result = _post_spawn_precheck_from_controller_output(
            scenario,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
            max_lateral_offset_error_m=85.0,
        )

        self.assertTrue(result["ok"])
        self.assertGreater(result["stability"]["lateral_transport_allowance_m"], 300.0)
        self.assertLessEqual(result["stability"]["max_lateral_offset_growth_excess_m"], 85.0)

    def test_rejects_measured_a330_spawn_sink_before_pid_arm(self) -> None:
        output = "".join(controller_line(10 + index, -6.2, 5.4) for index in range(12))

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=10.0,
            stability_tail_packets=12,
            tail_max_abs_vs_mps=4.5,
        )

        self.assertFalse(result["ok"])
        self.assertIn("post_spawn_tail_vertical_speed_unstable", result["violations"])

    def test_rejects_tail_energy_that_is_not_stable_at_handoff(self) -> None:
        output = "".join(controller_line(10 + index, -2.0, 2.0, ias_mps=77.0) for index in range(6))
        output += "".join(controller_line(16 + index, -5.0, 2.0, ias_mps=70.0) for index in range(6))

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=10.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
            tail_max_ias_error_kt=8.0,
            tail_max_abs_vs_mps=4.5,
        )

        self.assertFalse(result["ok"])
        self.assertIn("post_spawn_tail_ias_unstable", result["violations"])
        self.assertIn("post_spawn_tail_vertical_speed_unstable", result["violations"])

    def test_precheck_excludes_spawn_owner_window_from_bridge_recovery_tail(self) -> None:
        output = "".join(
            controller_line(10 + index, -2.0, 11.0, phase="STARTUP_INHIBIT")
            for index in range(12)
        ) + "".join(
            controller_line(22 + index, -2.0, 7.0, phase="STARTUP_STABILIZE")
            for index in range(4)
        )

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=3,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=10.0,
            stability_tail_packets=12,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["stability"]["tail_source"], "post_inhibit")
        self.assertEqual(result["stability"]["tail_packet_count"], 4)

    def test_accepts_a_stable_recent_window_after_teleport_transient(self) -> None:
        output = "".join(controller_line(10 + index, -10.1, 2.0) for index in range(6))
        output += "".join(controller_line(16 + index, -7.0, 2.0) for index in range(6))

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=10.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["stability"]["tail_packet_count"], 6)
        self.assertEqual(result["stability"]["max_abs_vertical_speed_mps"], 7.0)
        self.assertEqual(result["stability"]["probe_packet_count"], 12)
        self.assertEqual(result["stability"]["probe_peak_abs_vertical_speed_mps"], 10.1)

    def test_checks_spawn_distance_on_first_initialized_packet_not_after_recovery_progress(self) -> None:
        output = controller_line(10, -11.0, 5.0, distance_m=22220.0)
        output += "".join(
            controller_line(11 + index, -3.0, 1.5, distance_m=19400.0 - index * 80.0)
            for index in range(8)
        )

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=20.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["packet_selection"]["selection_reason"], "first_initialized_post_spawn_packet")
        self.assertAlmostEqual(result["checks"]["distance_to_threshold_m"], 22220.0)
        self.assertEqual(result["stability"]["max_abs_vertical_speed_mps"], 3.0)

    def test_separates_initial_geometry_from_ias_priming_inside_bounded_spawn_window(self) -> None:
        output = controller_line(10, -3.5, 2.0, distance_m=22000.0, ias_mps=14.0)
        output += "".join(
            controller_line(11 + index, -3.5, 2.0, distance_m=22020.0 + index * 30.0, ias_mps=80.0)
            for index in range(11)
        )

        result = _post_spawn_precheck_from_controller_output(
            SCENARIO,
            StringIO(output),
            timeout_s=5.0,
            min_packets=8,
            max_ias_error_kt=25.0,
            min_ias_kt=130.0,
            max_abs_vs_mps=5.0,
            max_distance_error_m=1800.0,
            max_abs_pitch_deg=5.0,
            stability_tail_packets=6,
        )

        self.assertTrue(result["ok"])
        self.assertEqual(result["packet_selection"]["selected_packet_index"], 0)
        self.assertEqual(result["packet_selection"]["initialization_packet_count"], 10)
        self.assertEqual(result["packet_selection"]["selection_reason"], "first_initialized_post_spawn_packet")
        self.assertAlmostEqual(result["checks"]["ias_kt"], 14.0 * 1.9438444924406046, places=3)
        self.assertLessEqual(result["stability"]["max_ias_error_abs_kt"], 25.0)


class CollectionStartupOrderTests(unittest.TestCase):
    def test_precheck_window_is_included_in_startup_hold(self) -> None:
        self.assertEqual(_startup_arm_hold_duration_s(10.0, True, 4.0), 18.5)
        self.assertEqual(_startup_arm_hold_duration_s(10.0, False, 4.0), 10.0)

    def test_collection_runtime_enables_bounded_dynamic_startup_recovery(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            from scripts.collect_xppython_scenarios import _runtime_controller_config_for_scenario

            runtime_path = _runtime_controller_config_for_scenario(
                root,
                controller_config,
                SCENARIO,
                startup_command_arm_hold_s=14.5,
            )
            runtime = json.loads(runtime_path.read_text(encoding="utf-8"))

        self.assertTrue(runtime["startup_command_stabilize_dynamic_enabled"])
        self.assertEqual(runtime["startup_command_stabilize_target_vs_mps"], -2.0)
        self.assertAlmostEqual(runtime["startup_command_stabilize_target_ias_mps"], 160.0 / 1.94384)
        self.assertLessEqual(runtime["startup_command_stabilize_max_pitch_deg"], 7.0)
        self.assertEqual(runtime["startup_command_stabilize_min_throttle_norm"], 0.0)
        self.assertEqual(runtime["startup_command_stabilize_speed_throttle_gain"], 0.025)
        self.assertEqual(runtime["startup_command_stabilize_max_throttle_norm"], 0.55)
        self.assertEqual(runtime["startup_command_stabilize_heading_gain"], 0.30)
        self.assertEqual(runtime["startup_command_stabilize_max_roll_deg"], 3.0)

    def test_collection_runtime_keeps_spawn_trim_separate_from_explicit_recovery_target(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            from scripts.collect_xppython_scenarios import _runtime_controller_config_for_scenario

            runtime_path = _runtime_controller_config_for_scenario(
                root,
                controller_config,
                {**SCENARIO, "initial_vertical_speed_mps": -4.0, "startup_recovery_target_vs_mps": -1.25},
                startup_command_arm_hold_s=14.5,
            )
            runtime = json.loads(runtime_path.read_text(encoding="utf-8"))

        self.assertEqual(runtime["startup_command_stabilize_target_vs_mps"], -1.25)

    def test_collection_runtime_allows_only_bounded_profile_startup_recovery_overrides(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps(
                    {
                        "collection_startup_recovery": {
                            "startup_command_stabilize_target_vs_mps": -0.8,
                            "startup_command_stabilize_vs_gain_deg_per_mps": 9.0,
                            "startup_command_stabilize_max_pitch_deg": 9.0,
                            "startup_command_stabilize_max_throttle_norm": 0.42,
                            "startup_command_stabilize_heading_gain": 9.0,
                            "startup_command_stabilize_max_roll_deg": 9.0,
                        }
                    }
                ),
                encoding="utf-8",
            )
            from scripts.collect_xppython_scenarios import _runtime_controller_config_for_scenario

            runtime_path = _runtime_controller_config_for_scenario(
                root,
                controller_config,
                SCENARIO,
                startup_command_arm_hold_s=14.5,
            )
            runtime = json.loads(runtime_path.read_text(encoding="utf-8"))

        self.assertEqual(runtime["startup_command_stabilize_target_vs_mps"], -0.8)
        self.assertEqual(runtime["startup_command_stabilize_vs_gain_deg_per_mps"], 0.70)
        self.assertEqual(runtime["startup_command_stabilize_max_pitch_deg"], 8.0)
        self.assertEqual(runtime["startup_command_stabilize_max_throttle_norm"], 0.42)
        self.assertEqual(runtime["startup_command_stabilize_heading_gain"], 0.40)
        self.assertEqual(runtime["startup_command_stabilize_max_roll_deg"], 4.0)
        self.assertNotIn("collection_startup_recovery", runtime)

    def test_held_pid_receives_telemetry_before_spawning(self) -> None:
        class FinishedProcess:
            returncode = 0

            def poll(self):
                return 0

            def terminate(self):
                return None

            def wait(self, timeout=None):
                return 0

        events: list[str] = []
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            arguments = {
                name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters
            }
            arguments.update(
                {
                    "scenario": {"name": "startup_order", **SCENARIO},
                    "scenario_dir": root / "scenario",
                    "controller_config": controller_config,
                    "clear_faults": False,
                    "skip_fault_profile": True,
                    "post_spawn_precheck": True,
                    "post_spawn_retries": 0,
                }
            )

            def send_spawn(payload, *_args):
                if payload.get("action") == "ping":
                    return {"ok": True, "version": expected_spawn_plugin_version()}
                events.append("spawn")
                return {"ok": True, "action": "spawned"}

            def run_precheck(*_args, **_kwargs):
                events.append("precheck")
                return {"ok": True}

            def send_fault(payload, *_args):
                events.append(str(payload.get("action")))
                return {"ok": True, "action": str(payload.get("action"))}

            def start_controller(*_args, **_kwargs):
                events.append("controller")
                command = _args[0]
                runtime_config = Path(command[command.index("--config") + 1])
                effective = json.loads(runtime_config.read_text(encoding="utf-8"))
                self.assertEqual(effective["startup_command_arm_distance_m"], 22224.0)
                self.assertEqual(effective["startup_command_arm_distance_tolerance_m"], 250.0)
                self.assertEqual(effective["startup_command_arm_hold_s"], 0.0)
                return FinishedProcess()

            with mock.patch(
                "scripts.collect_xppython_scenarios._write_runtime_config_contract",
                return_value={"validation": {"status": "passed"}},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_spawn_payload",
                side_effect=send_spawn,
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_fault_payload",
                side_effect=send_fault,
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_precheck_from_controller_output",
                side_effect=run_precheck,
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_nav_readiness",
                return_value={"ok": True, "violations": []},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen",
                side_effect=start_controller,
            ):
                result = run_controller_for_scenario(**arguments)

        self.assertEqual(events, ["reset_controls", "controller", "spawn", "precheck"])
        self.assertEqual(result["stage"], "controller_exit")
        self.assertFalse(result["ok"])
        self.assertEqual(result["controller_returncode"], 0)

    def test_deferred_fault_profile_arms_after_clean_spawn_precheck(self) -> None:
        class FinishedProcess:
            returncode = 0

            def poll(self):
                return 0

            def terminate(self):
                return None

            def wait(self, timeout=None):
                return 0

        events: list[str] = []
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            arguments = {name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters}
            arguments.update(
                {
                    "scenario": {"name": "deferred_fault", **SCENARIO, "faults": {"enabled": ["engine_asymmetry"]}},
                    "scenario_dir": root / "scenario",
                    "controller_config": controller_config,
                    "clear_faults": False,
                    "skip_fault_profile": False,
                    "defer_fault_profile_until_post_spawn": True,
                    "post_spawn_precheck": True,
                    "post_spawn_retries": 0,
                }
            )

            def send_spawn(payload, *_args):
                if payload.get("action") == "ping":
                    return {"ok": True, "version": expected_spawn_plugin_version()}
                events.append("spawn")
                return {"ok": True, "action": "spawned"}

            def send_fault(payload, *_args):
                events.append(str(payload.get("action")))
                reply = {"ok": True, "action": str(payload.get("action"))}
                if payload.get("action") == "set_fault_profile":
                    reply["requested_fault_profile_sha256"] = payload.get(
                        "fault_profile_sha256"
                    )
                if payload.get("action") == "fault_status":
                    reply.update({"faults_enabled": True, "enabled": ["engine_asymmetry"]})
                return reply

            with mock.patch(
                "scripts.collect_xppython_scenarios._write_runtime_config_contract",
                return_value={"validation": {"status": "passed"}},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_spawn_payload",
                side_effect=send_spawn,
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_fault_payload",
                side_effect=send_fault,
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_precheck_from_controller_output",
                return_value={"ok": True},
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_nav_readiness",
                return_value={"ok": True, "violations": []},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen",
                return_value=FinishedProcess(),
            ):
                result = run_controller_for_scenario(**arguments)

        self.assertEqual(
            events,
            ["clear_fault_profile", "reset_controls", "spawn", "set_fault_profile", "fault_status"],
        )
        self.assertEqual(result["stage"], "controller_exit")
        self.assertFalse(result["ok"])

    def test_retry_restarts_controller_before_second_spawn(self) -> None:
        class FinishedProcess:
            returncode = 0

            def poll(self):
                return 0

            def terminate(self):
                return None

            def wait(self, timeout=None):
                return 0

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            arguments = {
                name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters
            }
            arguments.update(
                {
                    "scenario": {"name": "retry_restart", **SCENARIO},
                    "scenario_dir": root / "scenario",
                    "controller_config": controller_config,
                    "clear_faults": False,
                    "skip_fault_profile": True,
                    "post_spawn_precheck": True,
                    "post_spawn_retries": 1,
                }
            )
            popen_calls: list[list[str]] = []

            def send_spawn(payload, *_args):
                if payload.get("action") == "ping":
                    return {"ok": True, "version": expected_spawn_plugin_version()}
                return {"ok": True, "action": "spawned"}

            def start_controller(command, **_kwargs):
                popen_calls.append(command)
                return FinishedProcess()

            def send_fault(payload, *_args):
                return {"ok": True, "action": str(payload.get("action"))}

            with mock.patch(
                "scripts.collect_xppython_scenarios._write_runtime_config_contract",
                return_value={"validation": {"status": "passed"}},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_spawn_payload",
                side_effect=send_spawn,
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_fault_payload",
                side_effect=send_fault,
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_precheck_from_controller_output",
                side_effect=[{"ok": False}, {"ok": True}],
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_nav_readiness",
                return_value={"ok": True, "violations": []},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen",
                side_effect=start_controller,
            ):
                result = run_controller_for_scenario(**arguments)

        self.assertEqual(len(popen_calls), 2)
        self.assertEqual(result["stage"], "controller_exit")
        self.assertFalse(result["ok"])
        self.assertEqual(len(result["post_spawn_attempts"]), 2)

    def test_controller_launch_uses_background_python_helper(self) -> None:
        class FinishedProcess:
            returncode = 0

            def poll(self):
                return 0

            def terminate(self):
                return None

            def wait(self, timeout=None):
                return 0

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            arguments = {name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters}
            arguments.update(
                {
                    "scenario": {"name": "background_python", **SCENARIO},
                    "scenario_dir": root / "scenario",
                    "controller_config": controller_config,
                    "clear_faults": False,
                    "skip_fault_profile": True,
                    "post_spawn_precheck": False,
                    "post_spawn_retries": 0,
                }
            )
            commands: list[list[str]] = []

            def send_spawn(payload, *_args):
                if payload.get("action") == "ping":
                    return {"ok": True, "version": expected_spawn_plugin_version()}
                return {"ok": True, "action": "spawned"}

            def start_controller(command, **_kwargs):
                commands.append(command)
                return FinishedProcess()

            with mock.patch(
                "scripts.collect_xppython_scenarios._write_runtime_config_contract",
                return_value={"validation": {"status": "passed"}},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_spawn_payload",
                side_effect=send_spawn,
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_fault_payload",
                return_value={"ok": True},
            ), mock.patch(
                "scripts.collect_xppython_scenarios._background_python_executable",
                return_value="C:\\Python\\pythonw.exe",
            ), mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen",
                side_effect=start_controller,
            ):
                result = run_controller_for_scenario(**arguments)

        self.assertFalse(result["ok"])
        self.assertEqual(commands[0][0], "C:\\Python\\pythonw.exe")

    def test_failed_post_spawn_precheck_writes_terminal_episode_state(self) -> None:
        class RunningProcess:
            def poll(self):
                return None

            def terminate(self):
                return None

            def wait(self, timeout=None):
                return 0

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            scenario_dir = root / "scenario"
            arguments = {
                name: 0.0 for name in inspect.signature(run_controller_for_scenario).parameters
            }
            arguments.update(
                {
                    "scenario": {"name": "terminal_precheck", **SCENARIO},
                    "scenario_dir": scenario_dir,
                    "controller_config": controller_config,
                    "clear_faults": False,
                    "skip_fault_profile": True,
                    "post_spawn_precheck": True,
                    "post_spawn_retries": 0,
                }
            )

            def send_spawn(payload, *_args):
                if payload.get("action") == "ping":
                    return {"ok": True, "version": expected_spawn_plugin_version()}
                return {"ok": True, "action": "spawned"}

            def send_fault(payload, *_args):
                return {"ok": True, "action": str(payload.get("action"))}

            with mock.patch(
                "scripts.collect_xppython_scenarios._write_runtime_config_contract",
                return_value={"validation": {"status": "passed"}},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_spawn_payload",
                side_effect=send_spawn,
            ), mock.patch(
                "scripts.collect_xppython_scenarios.send_fault_payload",
                side_effect=send_fault,
            ), mock.patch(
                "scripts.collect_xppython_scenarios._post_spawn_precheck_from_controller_output",
                return_value={"ok": False, "violations": ["post_spawn_vertical_speed_mismatch"]},
            ), mock.patch(
                "scripts.collect_xppython_scenarios.subprocess.Popen",
                return_value=RunningProcess(),
            ):
                result = run_controller_for_scenario(**arguments)

            state = json.loads((scenario_dir / "episode_state.json").read_text(encoding="utf-8"))

        self.assertEqual(result["stage"], "post_spawn_precheck")
        self.assertEqual(state["status"], "failed")
        self.assertEqual(state["result"]["stage"], "post_spawn_precheck")

    def test_runtime_profile_preserves_its_stabilization_hold(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps({"startup_command_arm_hold_s": 4.0}), encoding="utf-8"
            )

            runtime = __import__(
                "scripts.collect_xppython_scenarios", fromlist=["_runtime_controller_config_for_scenario"]
            )._runtime_controller_config_for_scenario(root, controller_config, SCENARIO)

            effective = json.loads(runtime.read_text(encoding="utf-8"))
            self.assertEqual(effective["startup_command_arm_hold_s"], 4.0)

    def test_explicit_scenario_settle_preserves_profile_elevator_and_energy(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps(
                    {
                        "startup_command_arm_hold_s": 2.0,
                        "startup_command_stabilize_enabled": False,
                        "startup_command_stabilize_pitch_deg": 0.5,
                        "startup_command_stabilize_throttle_norm": 0.2,
                    }
                ),
                encoding="utf-8",
            )
            scenario = {
                **SCENARIO,
                "initial_pitch_deg": 4.25,
                "settle_throttle_norm": 0.24,
            }

            runtime = __import__(
                "scripts.collect_xppython_scenarios", fromlist=["_runtime_controller_config_for_scenario"]
            )._runtime_controller_config_for_scenario(
                root,
                controller_config,
                scenario,
                startup_command_arm_hold_s=30.0,
            )

            effective = json.loads(runtime.read_text(encoding="utf-8"))
            self.assertEqual(effective["startup_command_arm_hold_s"], 30.0)
            self.assertTrue(effective["startup_command_stabilize_enabled"])
            self.assertEqual(effective["startup_command_stabilize_pitch_deg"], 0.5)
            self.assertEqual(effective["startup_command_stabilize_throttle_norm"], 0.24)

    def test_velocity_lock_inhibits_then_releases_bridge_startup_stabilizer(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps(
                    {
                        "startup_command_stabilize_enabled": True,
                        "startup_command_stabilize_dynamic_enabled": True,
                    }
                ),
                encoding="utf-8",
            )

            runtime = __import__(
                "scripts.collect_xppython_scenarios", fromlist=["_runtime_controller_config_for_scenario"]
            )._runtime_controller_config_for_scenario(
                root,
                controller_config,
                {**SCENARIO, "post_spawn_velocity_lock_s": 22.0},
                startup_command_arm_hold_s=19.5,
                startup_command_inhibit_s=22.0,
            )

            effective = json.loads(runtime.read_text(encoding="utf-8"))

        self.assertEqual(effective["startup_command_arm_hold_s"], 19.5)
        # Runtime cannot remain inhibited longer than its overall startup
        # hold. The live collector makes the hold longer than the lock; this
        # narrow unit case verifies the defensive clamp as well.
        self.assertEqual(effective["startup_command_inhibit_s"], 19.5)
        self.assertTrue(effective["startup_command_stabilize_enabled"])

    def test_explicit_scenario_settle_preserves_profile_elevator_without_spawn_pitch(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps({"startup_command_stabilize_pitch_deg": 0.5}), encoding="utf-8"
            )

            runtime = __import__(
                "scripts.collect_xppython_scenarios", fromlist=["_runtime_controller_config_for_scenario"]
            )._runtime_controller_config_for_scenario(
                root,
                controller_config,
                {**SCENARIO, "settle_throttle_norm": 0.22},
                startup_command_arm_hold_s=10.0,
            )

            effective = json.loads(runtime.read_text(encoding="utf-8"))
            self.assertEqual(effective["startup_command_stabilize_pitch_deg"], 0.5)
            self.assertEqual(effective["startup_command_stabilize_throttle_norm"], 0.22)

    def test_dynamic_settle_keeps_profile_pitch_separate_from_spawn_attitude(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps(
                    {
                        "startup_command_stabilize_pitch_deg": 0.5,
                        "startup_command_stabilize_dynamic_enabled": True,
                    }
                ),
                encoding="utf-8",
            )

            runtime = __import__(
                "scripts.collect_xppython_scenarios", fromlist=["_runtime_controller_config_for_scenario"]
            )._runtime_controller_config_for_scenario(
                root,
                controller_config,
                {**SCENARIO, "initial_pitch_deg": 4.0, "settle_throttle_norm": 0.22},
                startup_command_arm_hold_s=10.0,
            )

            effective = json.loads(runtime.read_text(encoding="utf-8"))
            self.assertEqual(effective["startup_command_stabilize_pitch_deg"], 0.5)

    def test_dynamic_settle_uses_bounded_profile_default_when_pitch_is_omitted(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller_config = root / "controller.json"
            controller_config.write_text(
                json.dumps({"startup_command_stabilize_dynamic_enabled": True}),
                encoding="utf-8",
            )

            runtime = __import__(
                "scripts.collect_xppython_scenarios", fromlist=["_runtime_controller_config_for_scenario"]
            )._runtime_controller_config_for_scenario(
                root,
                controller_config,
                SCENARIO,
                startup_command_arm_hold_s=10.0,
            )

            effective = json.loads(runtime.read_text(encoding="utf-8"))
            self.assertEqual(effective["startup_command_stabilize_pitch_deg"], 0.5)


class CollectionAppendTests(unittest.TestCase):
    @staticmethod
    def _manifest(root: Path, start: int, limit: int) -> dict[str, object]:
        return {
            "created_at": "2026-07-10T00:00:00",
            "scenarios": str(root / "suite.json"),
            "controller_config": str(root / "controller.json"),
            "start": start,
            "limit": limit,
            "count": limit,
        }

    def test_append_preserves_existing_results_and_records_batches(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "collection"
            first = [{"name": "nominal"}, {"name": "gear"}]
            _, initial_results = _prepare_collection_output(
                out_dir, self._manifest(root, 0, 2), first, append=False
            )
            self.assertEqual(initial_results, [])
            (out_dir / "results.json").write_text(
                json.dumps([{"scenario": "nominal", "ok": True}, {"scenario": "gear", "ok": True}]),
                encoding="utf-8",
            )

            manifest, results = _prepare_collection_output(
                out_dir,
                self._manifest(root, 2, 1),
                [{"name": "unseen"}],
                append=True,
            )

            self.assertEqual([item["scenario"] for item in results], ["nominal", "gear"])
            self.assertEqual(manifest["count"], 3)
            self.assertEqual(len(manifest["batches"]), 2)
            self.assertEqual(manifest["batches"][1]["scenario_names"], ["unseen"])

    def test_append_rejects_duplicate_scenario_name(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            out_dir = root / "collection"
            _prepare_collection_output(
                out_dir, self._manifest(root, 0, 1), [{"name": "nominal"}], append=False
            )
            (out_dir / "results.json").write_text(
                json.dumps([{"scenario": "nominal", "ok": True}]), encoding="utf-8"
            )

            with self.assertRaisesRegex(ValueError, "duplicate scenarios"):
                _prepare_collection_output(
                    out_dir, self._manifest(root, 1, 1), [{"name": "nominal"}], append=True
                )


if __name__ == "__main__":
    unittest.main()
