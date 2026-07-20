from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.replay_controller_telemetry import _load_manifest, _sign_reversals, replay_records, simulator_state_from_record


class ControllerTelemetryReplayTests(unittest.TestCase):
    def test_simulator_state_reconstructs_runway_and_wind_axes(self) -> None:
        record = {
            "state": {
                "heading_deg": 80.0,
                "ias_mps": 72.0,
                "distance_to_threshold_m": 8000.0,
                "weight_on_wheels": False,
            },
            "errors": {"heading_deg": 5.0, "localizer_dots": 0.2, "glideslope_dots": -0.1},
            "actuator_feedback": {"override_joystick": True},
        }

        state = simulator_state_from_record(record, 12.5, 90.0, 10.0)

        self.assertEqual(state.sim_time_s, 12.5)
        self.assertAlmostEqual(state.runway_heading_deg, 75.0)
        self.assertAlmostEqual(state.crosswind_mps, 10.0 * 0.2588190451)
        self.assertAlmostEqual(state.headwind_mps, 10.0 * 0.9659258263)
        self.assertEqual(state.override_joystick, 1.0)
        self.assertEqual(state.weight_on_wheels, 0)

    def test_manifest_applies_only_flat_controller_overrides(self) -> None:
        root = Path(__file__).resolve().parents[1]
        source = root / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"
        with tempfile.TemporaryDirectory() as temporary:
            manifest = Path(temporary) / "profiles.json"
            manifest.write_text(
                json.dumps(
                    {
                        "profiles": [
                            {
                                "name": "test_gain",
                                "base_config": str(source),
                                "overrides": {"glideslope_vs_gain": 0.91},
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )

            profiles = _load_manifest(manifest)

        self.assertEqual(["test_gain"], [name for name, _ in profiles])
        self.assertAlmostEqual(profiles[0][1].glideslope_vs_gain, 0.91)

    def test_simulator_state_accepts_complete_controller_tick_records(self) -> None:
        record = {
            "packet_sequence": 42,
            "state": {
                "yaw_deg": 75.0,
                "heading_error_deg": 0.0,
                "latitude_deg": 55.9,
                "longitude_deg": 37.1,
                "indicated_airspeed_mps": 75.0,
                "true_airspeed_mps": 77.0,
                "ground_speed_mps": 74.0,
                "distance_to_threshold_m": 7000.0,
                "baro_altitude_m": 560.0,
                "radio_altitude_m": 380.0,
                "vertical_speed_mps": -3.9,
                "localizer_deviation_dots": 0.1,
                "glideslope_deviation_dots": -0.2,
                "wind_dir_true_deg": 90.0,
                "wind_speed_mps": 10.0,
                "fault_flags": 32,
            },
        }
        state = simulator_state_from_record(record, 2.0, 90.0, 10.0)
        self.assertAlmostEqual(state.indicated_airspeed_mps, 75.0)
        self.assertAlmostEqual(state.true_airspeed_mps, 77.0)
        self.assertAlmostEqual(state.runway_heading_deg, 75.0)
        self.assertAlmostEqual(state.localizer_deviation_dots, 0.1)
        self.assertEqual(state.fault_flags, 32)

    def test_sign_reversals_ignores_small_command_noise(self) -> None:
        self.assertEqual(1, _sign_reversals([-1.0, -0.1, 0.2, 0.5]))

    def test_replay_reports_drift_compensation_diagnostics(self) -> None:
        root = Path(__file__).resolve().parents[1]
        source = root / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"
        with tempfile.TemporaryDirectory() as temporary:
            manifest = Path(temporary) / "profiles.json"
            manifest.write_text(
                json.dumps(
                    {
                        "profiles": [
                            {
                                "name": "test",
                                "base_config": str(source),
                                "overrides": {"drift_compensation_enabled": True},
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )
            config = _load_manifest(manifest)[0][1]
            report = replay_records(
                [
                    {
                        "seq": 1,
                        "scenario": {"weather": {"wind_dir_deg": 90.0, "wind_speed_kt": 12.0}},
                        "state": {
                            "heading_deg": 75.0,
                            "ias_mps": 75.0,
                            "ground_speed_mps": 75.0,
                            "distance_to_threshold_m": 6000.0,
                            "lateral_deviation_m": 50.0,
                            "baro_altitude_m": 500.0,
                            "radio_altitude_m": 400.0,
                            "vertical_speed_mps": -3.0,
                        },
                        "errors": {"heading_deg": 0.0, "localizer_dots": 0.0, "glideslope_dots": 0.0},
                        "actuator_feedback": {},
                    }
                ],
                config,
            )
        self.assertIn("drift_compensation", report)
        self.assertIn("reasons", report["drift_compensation"])
        self.assertIn("vertical_capture", report)
        self.assertIn("sink_guard_active_ticks", report["vertical_capture"])
        self.assertIn("sink_guard_pitch_floor_deg", report["vertical_capture"])
        self.assertIn("approach_vertical_output_handoff", report)
        self.assertIn("active_ticks", report["approach_vertical_output_handoff"])
        self.assertIn("weight", report["approach_vertical_output_handoff"])
        self.assertIn("counterfactual_elevator_command_g", report)
        self.assertIn("counterfactual_raw_pitch_command_deg", report)


if __name__ == "__main__":
    unittest.main()
