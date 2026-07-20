from __future__ import annotations

import importlib.util
import math
import sys
import types
import unittest
from unittest import mock
from pathlib import Path

from xp_pid_bridge.packets import (
    CONTROL_VALID_AILERON,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_NOSE_WHEEL_TILLER,
    CONTROL_VALID_RUDDER,
    CONTROL_VALID_RUDDER_PEDAL,
    CONTROL_VALID_REVERSE,
    CONTROL_VALID_THROTTLE_RATE,
    CONTROL_VALID_THROTTLE_NORM,
    CONTROL_VALID_WHEEL_BRAKES,
    MSG_CONTROL_COMMAND,
    MSG_DATAREF_MAP_STATUS,
    ControlCommand,
    DataRefMapStatus,
    clamp,
    pack_packet,
    unpack_packet,
)


def load_plugin_module():
    xppython3 = types.ModuleType("XPPython3")
    xppython3.xp = types.SimpleNamespace(log=lambda _message: None)
    sys.modules.setdefault("XPPython3", xppython3)
    path = Path(__file__).resolve().parents[1] / "plugin" / "PI_ISMPU_UDP_Bridge.py"
    spec = importlib.util.spec_from_file_location("aviacia_test_ismpu_bridge", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


PLUGIN = load_plugin_module()


class FakeCommandSocket:
    def __init__(self, packets):
        self._packets = list(packets)

    def recvfrom(self, _size):
        if not self._packets:
            raise BlockingIOError
        return self._packets.pop(0)


class FailingStateSocket:
    def sendto(self, _packet, _target):
        raise OSError(10054, "connection reset")


class CapturingStateSocket:
    def __init__(self):
        self.sent = []

    def sendto(self, packet, target):
        self.sent.append((packet, target))


def command_packet(*, sequence, source_id, valid_mask, **values):
    command = ControlCommand(control_valid_mask=valid_mask, **values)
    return pack_packet(
        MSG_CONTROL_COMMAND,
        command.pack_payload(),
        sequence,
        source_id,
    )


class CommandBoundarySafetyTests(unittest.TestCase):
    def make_interface(self, packets=(), configured_source_id=None):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update(
            {
                "enable_control": True,
                "command_source_id": configured_source_id,
            }
        )
        interface.command_sock = FakeCommandSocket((packet, ("127.0.0.1", 40000)) for packet in packets)
        interface._command_source_id = configured_source_id
        interface._last_command_sequence = None
        interface._last_command_wall_s = 10.0
        interface._command_timeout_active = True
        interface.applied_payloads = []
        interface.release_count = 0
        interface._apply_command = interface.applied_payloads.append
        interface._release_overrides = lambda: setattr(
            interface,
            "release_count",
            interface.release_count + 1,
        )
        return interface

    def test_packet_clamp_preserves_nan_instead_of_selecting_upper_limit(self):
        self.assertTrue(math.isnan(clamp(math.nan, -1.0, 1.0)))

    def test_plugin_clamp_preserves_nan_instead_of_selecting_upper_limit(self):
        self.assertTrue(math.isnan(PLUGIN.clamp(math.nan, -1.0, 1.0)))

    def test_nonfinite_value_with_valid_bit_is_rejected_and_releases_trusted_controls(self):
        packet = command_packet(
            sequence=8,
            source_id=42,
            valid_mask=CONTROL_VALID_ELEVATOR,
            elevator_cmd_g=math.nan,
        )
        interface = self.make_interface([packet], configured_source_id=42)

        interface._drain_commands()

        self.assertEqual(interface.applied_payloads, [])
        self.assertEqual(interface.release_count, 1)
        self.assertEqual(interface._last_command_wall_s, 10.0)
        self.assertTrue(interface._command_timeout_active)
        self.assertIsNone(interface._last_command_sequence)

    def test_throttle_valid_bit_requires_both_engine_values_to_be_finite(self):
        packet = command_packet(
            sequence=8,
            source_id=42,
            valid_mask=CONTROL_VALID_THROTTLE_NORM,
            throttle_left_norm=0.3,
            throttle_right_norm=math.nan,
        )
        interface = self.make_interface([packet], configured_source_id=42)

        interface._drain_commands()

        self.assertEqual(interface.applied_payloads, [])
        self.assertEqual(interface.release_count, 1)
        self.assertEqual(interface._last_command_wall_s, 10.0)

    def test_first_valid_packet_learns_source_and_refreshes_watchdog(self):
        packet = command_packet(
            sequence=1,
            source_id=77,
            valid_mask=CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON,
            elevator_cmd_g=2.0,
            aileron_cmd_deg=-3.0,
        )
        interface = self.make_interface([packet])

        interface._drain_commands()

        self.assertEqual(len(interface.applied_payloads), 1)
        self.assertEqual(interface._command_source_id, 77)
        self.assertEqual(interface._last_command_sequence, 1)
        self.assertGreater(interface._last_command_wall_s, 10.0)
        self.assertFalse(interface._command_timeout_active)

    def test_wrong_source_and_replayed_sequence_do_not_refresh_watchdog(self):
        accepted = command_packet(
            sequence=10,
            source_id=77,
            valid_mask=CONTROL_VALID_ELEVATOR,
            elevator_cmd_g=2.0,
        )
        wrong_source = command_packet(
            sequence=11,
            source_id=78,
            valid_mask=CONTROL_VALID_ELEVATOR,
            elevator_cmd_g=1.0,
        )
        replay = command_packet(
            sequence=10,
            source_id=77,
            valid_mask=CONTROL_VALID_ELEVATOR,
            elevator_cmd_g=1.0,
        )
        interface = self.make_interface([accepted, wrong_source, replay])

        interface._drain_commands()
        accepted_wall_s = interface._last_command_wall_s

        self.assertEqual(len(interface.applied_payloads), 1)
        self.assertEqual(interface._command_source_id, 77)
        self.assertEqual(interface._last_command_sequence, 10)
        self.assertEqual(interface._last_command_wall_s, accepted_wall_s)
        self.assertEqual(interface.release_count, 0)

    def test_wire_invalid_packet_cannot_force_release_after_source_is_learned(self):
        interface = self.make_interface([b"not-an-ismp-packet"])
        interface._command_source_id = 77
        interface._last_command_sequence = 10

        interface._drain_commands()

        self.assertEqual(interface.release_count, 0)
        self.assertEqual(interface._last_command_wall_s, 10.0)
        self.assertEqual(interface._last_command_sequence, 10)

    def test_sequence_comparison_is_monotonic_with_uint32_wraparound(self):
        self.assertTrue(PLUGIN.sequence_is_newer(0xFFFFFFFF, 0xFFFFFFFE))
        self.assertTrue(PLUGIN.sequence_is_newer(0, 0xFFFFFFFF))
        self.assertTrue(PLUGIN.sequence_is_newer(1, 0))
        self.assertFalse(PLUGIN.sequence_is_newer(0, 0))
        self.assertFalse(PLUGIN.sequence_is_newer(0xFFFFFFFF, 0))
        self.assertFalse(PLUGIN.sequence_is_newer(0x80000000, 0))

    def test_unknown_or_unsupported_valid_mask_bits_are_rejected(self):
        packet = command_packet(
            sequence=1,
            source_id=77,
            valid_mask=1 << 31,
        )
        interface = self.make_interface([packet])

        interface._drain_commands()

        self.assertEqual(interface.applied_payloads, [])
        self.assertIsNone(interface._command_source_id)
        self.assertEqual(interface._last_command_wall_s, 10.0)

    def test_partial_axis_mask_releases_missing_axis_instead_of_holding_stale_command(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True, "command_application": "joystick"})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._get = lambda name, default=0.0: 0.0
        # A stabilizer bias is expressed in degrees.  The direct diagnostic
        # input must remain a ratio even when the fault machinery is active.
        interface._fault_active = lambda name: name == "stabilizer_bias"
        interface._fault_param = lambda name, default=None: 0.35 if name == "stabilizer_bias_deg" else default
        payload = ControlCommand(
            control_valid_mask=CONTROL_VALID_AILERON,
            aileron_cmd_deg=2.0,
        ).pack_payload()

        interface._apply_command(payload)

        self.assertEqual(writes["override_joystick"], 1)
        self.assertEqual(writes["override_joystick_pitch"], 0)
        self.assertEqual(writes["override_joystick_roll"], 1)
        self.assertEqual(writes["yoke_pitch_ratio"], 0.0)
        self.assertEqual(writes["elevator_trim"], 0.0)
        self.assertIn("yoke_roll_ratio", writes)

    def test_watchdog_releases_controls_at_timeout_without_a_second_delay_window(self):
        interface = self.make_interface()
        interface._fault_active = lambda _name: False
        interface.config["command_timeout_s"] = 0.35

        with mock.patch.object(PLUGIN.time, "monotonic", return_value=10.36):
            interface._manage_command_timeout()

        self.assertTrue(interface._command_timeout_active)
        self.assertEqual(interface.release_count, 1)

    def test_rudder_command_is_finite_validated_and_applied_in_joystick_mode(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True, "command_application": "joystick"})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._get = lambda name, default=0.0: 0.0
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
        payload = ControlCommand(
            control_valid_mask=CONTROL_VALID_RUDDER,
            rudder_cmd_deg=2.0,
        ).pack_payload()

        interface._apply_command(payload)

        self.assertEqual(writes["override_joystick_heading"], 1)
        self.assertAlmostEqual(writes["yoke_heading_ratio"], 0.16)
        self.assertAlmostEqual(writes["cockpit_yoke_heading_ratio"], 0.16)

    def test_throttle_rate_command_integrates_independent_engine_levers(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._set_float_array = lambda name, value: writes.__setitem__(name, list(value))
        interface._get = lambda name, default=0.0: 1.0 if name == "weight_on_wheels" else default
        interface._get_float_array = lambda _name, count: [0.0] * count
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
        interface._last_throttle_command = [0.0, 0.5]
        interface._last_throttle_rate_wall_s = 10.0
        payload = ControlCommand(
            control_valid_mask=CONTROL_VALID_THROTTLE_RATE,
            throttle_left_rate_deg_s=90.0,
            throttle_right_rate_deg_s=-90.0,
        ).pack_payload()

        with mock.patch.object(PLUGIN.time, "monotonic", return_value=10.1):
            interface._apply_command(payload)

        self.assertAlmostEqual(writes["engine_thro"][0], 0.1)
        self.assertAlmostEqual(writes["engine_thro"][1], 0.4)
        self.assertEqual(writes["override_throttles"], 1)

    def test_external_ground_commands_apply_each_packet_channel(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True, "command_application": "joystick"})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._set_float_array = lambda name, value: writes.__setitem__(name, list(value))
        interface._get = lambda name, default=0.0: 1.0 if name == "weight_on_wheels" else default
        interface._get_float_array = lambda _name, count: [0.0] * count
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
        payload = ControlCommand(
            control_valid_mask=(
                CONTROL_VALID_RUDDER_PEDAL
                | CONTROL_VALID_NOSE_WHEEL_TILLER
                | CONTROL_VALID_WHEEL_BRAKES
                | CONTROL_VALID_REVERSE
            ),
            rudder_pedal_cmd_mm=27.5,
            nose_wheel_tiller_cmd_mm=27.5,
            brake_left_cmd_mm=27.5,
            brake_right_cmd_mm=55.0,
            reverse_left_cmd=1,
            reverse_right_cmd=0,
        ).pack_payload()

        interface._apply_command(payload)

        self.assertAlmostEqual(writes["yoke_heading_ratio"], 0.35)
        self.assertEqual(writes["override_wheel_steer"], 1)
        self.assertAlmostEqual(writes["tire_steer_command_deg"][0], 35.0)
        self.assertEqual(writes["override_toe_brakes"], 1)
        self.assertAlmostEqual(writes["left_brake_ratio"], 0.5)
        self.assertAlmostEqual(writes["right_brake_ratio"], 1.0)
        self.assertAlmostEqual(writes["throttle_jet_rev_ratio"][0], -0.45)
        self.assertAlmostEqual(writes["throttle_jet_rev_ratio"][1], 0.0)

    def test_external_ground_commands_are_neutralized_in_air(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._set_float_array = lambda name, value: writes.__setitem__(name, list(value))
        interface._get = lambda _name, default=0.0: 0.0
        interface._get_float_array = lambda _name, count: [0.0] * count
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
        payload = ControlCommand(
            control_valid_mask=CONTROL_VALID_NOSE_WHEEL_TILLER | CONTROL_VALID_WHEEL_BRAKES | CONTROL_VALID_REVERSE,
            nose_wheel_tiller_cmd_mm=55.0,
            brake_left_cmd_mm=55.0,
            brake_right_cmd_mm=55.0,
            reverse_left_cmd=1,
            reverse_right_cmd=1,
        ).pack_payload()

        interface._apply_command(payload)

        self.assertEqual(writes["override_wheel_steer"], 0)
        self.assertEqual(writes["override_toe_brakes"], 0)
        self.assertEqual(writes["throttle_jet_rev_ratio"], [0.0] * 16)
        self.assertFalse(interface._external_tiller_active)
        self.assertFalse(interface._external_wheel_brakes_active)
        self.assertFalse(interface._external_reverse_active)

    def test_ambiguous_rudder_or_throttle_modes_are_rejected(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"command_application": "joystick"})
        with self.assertRaisesRegex(ValueError, "mutually exclusive"):
            interface._validate_control_payload(
                ControlCommand(
                    control_valid_mask=CONTROL_VALID_RUDDER | CONTROL_VALID_RUDDER_PEDAL,
                    rudder_cmd_deg=1.0,
                    rudder_pedal_cmd_mm=1.0,
                ).pack_payload()
            )

    def test_control_mode_zero_releases_all_external_overrides(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True})
        release_count = 0

        def release() -> None:
            nonlocal release_count
            release_count += 1

        interface._release_overrides = release
        interface._apply_command(
            ControlCommand(
                control_mode=0,
                control_valid_mask=CONTROL_VALID_ELEVATOR,
                elevator_cmd_g=0.0,
            ).pack_payload()
        )

        self.assertEqual(release_count, 1)

    def test_specified_control_modes_are_accepted_and_unknown_mode_is_rejected(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        for control_mode in range(0, 6):
            with self.subTest(control_mode=control_mode):
                interface._validate_control_payload(
                    ControlCommand(
                        control_mode=control_mode,
                        control_valid_mask=CONTROL_VALID_ELEVATOR,
                        elevator_cmd_g=0.0,
                    ).pack_payload()
                )
        with self.assertRaisesRegex(ValueError, "control mode"):
            interface._validate_control_payload(
                ControlCommand(
                    control_mode=6,
                    control_valid_mask=CONTROL_VALID_ELEVATOR,
                    elevator_cmd_g=0.0,
                ).pack_payload()
            )

    def test_manual_test_direct_yoke_uses_ratio_and_clears_trim(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update(
            {
                "enable_control": True,
                "command_application": "joystick",
                "manual_test_direct_yoke_enabled": True,
                "max_yoke_pitch_rate_per_s": 0.0,
            }
        )
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._get = lambda name, default=0.0: 12.0 if name == "pitch_deg" else 0.0
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default

        interface._apply_command(
            ControlCommand(
                control_mode=PLUGIN.CONTROL_MODE_MANUAL_TEST,
                control_valid_mask=CONTROL_VALID_ELEVATOR,
                elevator_cmd_g=0.12,
            ).pack_payload()
        )

        self.assertAlmostEqual(writes["yoke_pitch_ratio"], 0.12)
        self.assertAlmostEqual(writes["cockpit_yoke_pitch_ratio"], 0.12)
        self.assertEqual(writes["elevator_trim"], 0.0)

    def test_direct_yoke_manual_test_requires_joystick_bridge(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"manual_test_direct_yoke_enabled": True})

        with self.assertRaisesRegex(ValueError, "requires joystick"):
            interface._validate_control_payload(
                ControlCommand(
                    control_mode=PLUGIN.CONTROL_MODE_MANUAL_TEST,
                    control_valid_mask=CONTROL_VALID_ELEVATOR,
                    elevator_cmd_g=0.0,
                ).pack_payload()
            )
        with self.assertRaisesRegex(ValueError, "mutually exclusive"):
            interface._validate_control_payload(
                ControlCommand(
                    control_valid_mask=CONTROL_VALID_THROTTLE_NORM | CONTROL_VALID_THROTTLE_RATE,
                    throttle_left_norm=0.2,
                    throttle_right_norm=0.2,
                    throttle_left_rate_deg_s=1.0,
                    throttle_right_rate_deg_s=1.0,
                ).pack_payload()
            )

    def test_trim_assist_is_exponentially_filtered_and_rate_limited(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"enable_control": True, "command_application": "joystick"})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._get = lambda name, default=0.0: 0.0
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
        interface._trim_assist_ratio = 0.0
        interface._last_trim_assist_wall_s = 10.0
        payload = ControlCommand(
            control_valid_mask=CONTROL_VALID_ELEVATOR,
            elevator_cmd_g=10.0,
        ).pack_payload()

        with mock.patch.object(PLUGIN.time, "monotonic", return_value=10.05):
            interface._apply_command(payload)

        self.assertGreater(writes["elevator_trim"], 0.0)
        self.assertLessEqual(writes["elevator_trim"], 0.08 * 0.05 + 1e-12)

    def test_dataref_map_status_reports_resolution_counts(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.sequence = 41
        interface.state_target = ("127.0.0.1", 50121)
        interface.state_sock = CapturingStateSocket()
        interface.refs = {name: object() for name in PLUGIN.DATAREFS}
        interface.refs["visibility_reported_sm"] = None
        interface.commands = {name: object() for name in PLUGIN.COMMANDS}
        interface._missing_datarefs = ("visibility_reported_sm",)
        interface._missing_commands = ()
        interface._last_dataref_map_status_send_s = -math.inf
        interface._get = lambda name, default=0.0: 0.0 if name == "sim_paused" else default

        interface._send_dataref_map_status(force=True)

        self.assertEqual(len(interface.state_sock.sent), 1)
        packet, target = interface.state_sock.sent[0]
        message_type, _sequence, _source_id, payload = unpack_packet(packet)
        status = DataRefMapStatus.unpack_payload(payload)
        self.assertEqual(target, interface.state_target)
        self.assertEqual(message_type, MSG_DATAREF_MAP_STATUS)
        self.assertEqual(status.dataref_total, len(PLUGIN.DATAREFS))
        self.assertEqual(status.dataref_missing, 1)
        self.assertTrue(status.adapter_status & PLUGIN.ADAPTER_STATUS_DATAREF_MISSING)

    def test_telemetry_send_error_does_not_abort_the_bridge_loop(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.sequence = 17
        interface.state_target = ("127.0.0.1", 50121)
        interface.state_sock = FailingStateSocket()
        interface._last_state_send_error_s = 0.0
        interface._state_send_error_count = 0
        values = {
            "latitude_deg": 55.915,
            "longitude_deg": 37.042,
            "yaw_deg": 75.0,
            "wind_dir_deg": 75.0,
        }
        interface._get = lambda name, default=0.0: values.get(name, default)
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
        interface._apply_sensor_fault = lambda _name, value, _std: value
        interface._localizer_deflection_dots = lambda: 0.0
        interface._glideslope_deflection_dots = lambda: 0.0
        interface._fault_flags = lambda: 0

        with mock.patch.object(PLUGIN.time, "monotonic", return_value=10.0), mock.patch.object(
            PLUGIN.xp, "log"
        ) as log:
            interface._send_state()

        self.assertEqual(interface.sequence, 18)
        self.assertEqual(interface._state_send_error_count, 1)
        log.assert_called_once()

    def test_nav_status_reports_all_ils_candidates_without_writing_controls(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        values = {
            "sim_time_s": 12.5,
            "hsi_dme_nm": 4.0,
            "baro_altitude_m": 500.0,
            "radio_altitude_ft": 1000.0,
            "nav1_freq_hz": 10910.0,
            "nav1_slope_degt": 3.0,
            "nav1_obs_degm": 64.0,
            "nav1_obs_degt": 75.079,
            "nav1_course_degm": 64.0,
            "hsi_vdef_dots": -0.3,
            "nav1_vdef_dots": 0.2,
            "nav1_vdef_dot_old": 0.1,
            "hsi_hdef_dots": 0.4,
            "nav1_hdef_dots": 0.5,
            "nav1_hdef_dot_old": 0.6,
            "hsi_display_vertical_pilot": 1.0,
            "nav1_display_vertical": 1.0,
            "hsi_flag_glideslope_pilot": 0.0,
            "nav1_flag_glideslope": 0.0,
        }
        interface._get = lambda name, default=math.nan: values.get(name, default)

        reply = interface._nav_status_reply()

        self.assertTrue(reply["ok"])
        self.assertEqual(reply["action"], "nav_status")
        self.assertEqual(reply["glideslope"]["selected_source"], "hsi_vdef_dots")
        self.assertAlmostEqual(reply["glideslope"]["selected_dots"], -0.3)
        self.assertAlmostEqual(reply["glideslope"]["slope_deg"], 3.0)
        self.assertAlmostEqual(reply["glideslope"]["nav1_vdef_dots"], 0.2)
        self.assertAlmostEqual(reply["nav1"]["frequency_mhz"], 109.10)
        self.assertAlmostEqual(reply["position"]["distance_to_threshold_m"], 7408.0)

    def test_nav_status_udp_action_is_read_only(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface._nav_status_reply = lambda: {"ok": True, "action": "nav_status"}

        reply = interface._handle_fault_packet(b'{"action":"nav_status"}', ("127.0.0.1", 12345))

        self.assertEqual(reply, {"ok": True, "action": "nav_status"})

    def test_bridge_status_reports_missing_mapping_details(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.refs = {name: object() for name in PLUGIN.DATAREFS}
        interface._missing_datarefs = ("visibility_reported_sm", "turbulence")
        interface._missing_commands = ("speedbrake_toggle",)
        interface._critical_mapping_ready = True
        interface._get = lambda name, default=0.0: 0.025 if name == "sim_frame_period_s" else (0.0 if name == "sim_paused" else default)

        reply = interface._handle_fault_packet(b'{"action":"bridge_status"}', ("127.0.0.1", 12345))

        self.assertTrue(reply["ok"])
        self.assertEqual(reply["action"], "bridge_status")
        self.assertEqual(reply["dataref_map"]["missing_datarefs"], ["visibility_reported_sm", "turbulence"])
        self.assertEqual(reply["dataref_map"]["missing_commands"], ["speedbrake_toggle"])
        self.assertTrue(reply["critical_mapping_ready"])
        self.assertAlmostEqual(reply["sim_frame_rate_hz"], 40.0)

    def test_telemetry_rate_udp_action_is_ground_only_with_live_control(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config["enable_control"] = True
        interface.refs = {name: object() for name in PLUGIN.DATAREFS}
        interface._missing_datarefs = ()
        interface._missing_commands = ()
        interface._critical_mapping_ready = True
        interface._get = lambda name, default=0.0: 1.0 if name == "weight_on_wheels" else 0.0

        reply = interface._handle_fault_packet(
            b'{"action":"set_telemetry_rate","telemetry_rate_hz":50}', ("127.0.0.1", 12345)
        )

        self.assertTrue(reply["ok"])
        self.assertEqual(reply["telemetry_rate_hz"], 50)
        self.assertTrue(reply["on_ground"])
        self.assertEqual(interface.config["send_rate_hz"], 50.0)

        interface._get = lambda name, default=0.0: 0.0
        rejected = interface._handle_fault_packet(
            b'{"action":"set_telemetry_rate","telemetry_rate_hz":20}', ("127.0.0.1", 12345)
        )
        self.assertFalse(rejected["ok"])
        self.assertIn("only change on ground", rejected["error"])

    def test_reset_controls_udp_action_releases_actuators_and_sequence_watermark(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface._last_command_sequence = 12345
        interface._last_command_wall_s = 0.0
        interface._command_timeout_active = True
        release_count = 0

        def release() -> None:
            nonlocal release_count
            release_count += 1

        interface._release_overrides = release
        reply = interface._handle_fault_packet(b'{"action":"reset_controls"}', ("127.0.0.1", 12345))

        self.assertTrue(reply["ok"])
        self.assertEqual(reply["action"], "reset_controls")
        self.assertEqual(release_count, 1)
        self.assertIsNone(interface._last_command_sequence)
        self.assertFalse(interface._command_timeout_active)

    def test_nav_auto_tune_uses_facility_magnetic_course_not_true_obs_dataref(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface.config.update({"auto_tune_nav1": True, "nav1_freq_hz_10khz": 10910, "nav1_obs_deg": 75.079})
        writes = {}
        interface._set_int = lambda name, value: writes.__setitem__(name, value)
        interface._set_float = lambda name, value: writes.__setitem__(name, value)
        interface._get = lambda name, default=math.nan: 62.941 if name == "nav1_course_degm" else default

        interface._auto_tune_nav()

        self.assertEqual(writes["nav1_freq_hz"], 10910)
        self.assertAlmostEqual(writes["nav1_obs_degm"], 62.941)
        self.assertAlmostEqual(writes["nav1_obs_deg_mag_pilot"], 62.941)
        self.assertNotIn("nav1_obs_degt", writes)
        self.assertNotIn("nav1_course_degm", writes)
        self.assertNotIn("nav1_course_deg_mag_pilot", writes)


if __name__ == "__main__":
    unittest.main()
