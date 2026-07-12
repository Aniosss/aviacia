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
    CONTROL_VALID_RUDDER,
    CONTROL_VALID_THROTTLE_NORM,
    MSG_CONTROL_COMMAND,
    ControlCommand,
    clamp,
    pack_packet,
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
        interface._fault_active = lambda _name: False
        interface._fault_param = lambda _name, default=None: default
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
        self.assertAlmostEqual(reply["glideslope"]["nav1_vdef_dots"], 0.2)
        self.assertAlmostEqual(reply["nav1"]["frequency_mhz"], 109.10)
        self.assertAlmostEqual(reply["position"]["distance_to_threshold_m"], 7408.0)

    def test_nav_status_udp_action_is_read_only(self):
        interface = PLUGIN.PythonInterface.__new__(PLUGIN.PythonInterface)
        interface.config = dict(PLUGIN.DEFAULT_CONFIG)
        interface._nav_status_reply = lambda: {"ok": True, "action": "nav_status"}

        reply = interface._handle_fault_packet(b'{"action":"nav_status"}', ("127.0.0.1", 12345))

        self.assertEqual(reply, {"ok": True, "action": "nav_status"})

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
