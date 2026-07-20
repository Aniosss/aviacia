from __future__ import annotations

import math
import struct
import unittest

from xp_pid_bridge.packets import (
    MSG_CONTROL_COMMAND,
    MSG_DATAREF_MAP_STATUS,
    MSG_MODE_INDICATION,
    MSG_SIMULATOR_STATE,
    ControlCommand,
    DataRefMapStatus,
    ModeIndication,
    SimulatorState,
    pack_packet,
    unpack_packet,
    unpack_packet_with_flags,
)


class PacketTests(unittest.TestCase):
    def test_control_roundtrip(self) -> None:
        command = ControlCommand(elevator_cmd_g=1.25, aileron_cmd_deg=-3.5)
        packet = pack_packet(MSG_CONTROL_COMMAND, command.pack_payload(), 7, 42)
        message_type, sequence, source_id, payload = unpack_packet(packet)
        parsed = ControlCommand.unpack_payload(payload)

        self.assertEqual(message_type, MSG_CONTROL_COMMAND)
        self.assertEqual(sequence, 7)
        self.assertEqual(source_id, 42)
        self.assertAlmostEqual(parsed.elevator_cmd_g, 1.25)
        self.assertAlmostEqual(parsed.aileron_cmd_deg, -3.5)

    def test_sim_state_roundtrip(self) -> None:
        state = SimulatorState(
            12.0,
            1,
            0,
            55.972,
            37.415,
            1.0,
            2.0,
            3.0,
            350.0,
            200.0,
            72.0,
            75.0,
            76.0,
            -3.0,
            2.0,
            -1.0,
            58.0,
            0.1,
            0.2,
            0.3,
            1.0,
            0.0,
            0.0,
            math.nan,
            math.nan,
            -0.2,
            0.3,
            math.nan,
            58.0,
            270.0,
            4.0,
            0.0,
            0.0,
        )
        packet = pack_packet(MSG_SIMULATOR_STATE, state.to_payload(), 8, 43)
        message_type, _sequence, _source_id, payload = unpack_packet(packet)
        parsed = SimulatorState.from_payload(payload)

        self.assertEqual(message_type, MSG_SIMULATOR_STATE)
        self.assertAlmostEqual(parsed.latitude_deg, 55.972)
        self.assertAlmostEqual(parsed.localizer_deviation_dots, -0.2)
        self.assertAlmostEqual(parsed.glideslope_deviation_dots, 0.3)

    def test_mode_indication_roundtrip(self) -> None:
        indication = ModeIndication(
            mode_ii_ready=1,
            mode_loc_capture=1,
            mode_loc_track=1,
            mode_gs_capture=1,
            mode_gs_track=1,
            mode_speed=1,
            mode_thrust=1,
            warning_flags=5,
            quality_lateral_error_m=-2.5,
            quality_heading_error_deg=0.75,
            quality_speed_error_mps=1.25,
        )

        packet = pack_packet(MSG_MODE_INDICATION, indication.pack_payload(), 9, 44)
        message_type, sequence, source_id, payload = unpack_packet(packet)
        parsed = ModeIndication.unpack_payload(payload)

        self.assertEqual((message_type, sequence, source_id), (MSG_MODE_INDICATION, 9, 44))
        self.assertEqual(parsed.mode_loc_track, 1)
        self.assertEqual(parsed.warning_flags, 5)
        self.assertAlmostEqual(parsed.quality_lateral_error_m, -2.5)

    def test_mode_indication_rejects_nonbinary_flags(self) -> None:
        with self.assertRaises(ValueError):
            ModeIndication(mode_gs_track=2).pack_payload()

    def test_dataref_map_status_roundtrip(self) -> None:
        status = DataRefMapStatus(
            map_revision=3,
            dataref_total=96,
            dataref_missing=2,
            command_total=4,
            command_missing=1,
            adapter_status=0x15,
            map_checksum=0xABCDEF01,
        )
        packet = pack_packet(MSG_DATAREF_MAP_STATUS, status.pack_payload(), 11, 45)
        message_type, _sequence, _source_id, payload = unpack_packet(packet)
        parsed = DataRefMapStatus.unpack_payload(payload)

        self.assertEqual(message_type, MSG_DATAREF_MAP_STATUS)
        self.assertEqual(parsed, status)

    def test_sim_state_v3_extension_roundtrip(self) -> None:
        state = SimulatorState(
            12.0, 1, 0, 55.972, 37.415, 1.0, 2.0, 3.0,
            350.0, 200.0, 72.0, 75.0, 76.0, -3.0, 2.0, -1.0,
            58.0, 0.1, 0.2, 0.3, 1.0, 0.0, 0.0, 0.5,
            1.2, -0.2, 0.3, 1000.0, 58.0, 270.0, 4.0, 0.0, 0.0,
            fault_flags=0x1FFFFFFFF,
            runway_id_index=17,
            runway_width_m=60.0,
            runway_length_m=3700.0,
            gear_status=3,
            flap_position_pct=100.0,
            engine_left_thrust_norm=0.72,
            engine_right_thrust_norm=0.71,
            valid_flags_nav=0xFFFF,
            valid_flags_actuators=0xFF,
            valid_flags_environment=0x3F,
            adapter_status=0x11,
        )

        parsed = SimulatorState.from_payload(state.to_payload())

        self.assertEqual(parsed.fault_flags, 0x1FFFFFFFF)
        self.assertEqual(parsed.runway_id_index, 17)
        self.assertAlmostEqual(parsed.runway_width_m, 60.0)
        self.assertAlmostEqual(parsed.engine_left_thrust_norm, 0.72)
        self.assertEqual(parsed.valid_flags_environment, 0x3F)

    def test_sim_state_v1_payload_remains_readable(self) -> None:
        state = SimulatorState(
            12.0, 1, 0, 55.972, 37.415, 1.0, 2.0, 3.0,
            350.0, 200.0, 72.0, 75.0, 76.0, -3.0, 2.0, -1.0,
            58.0, 0.1, 0.2, 0.3, 1.0, 0.0, 0.0, math.nan,
            math.nan, -0.2, 0.3, math.nan, 58.0, 270.0, 4.0, 0.0, 0.0,
        )
        legacy_payload = state.to_payload()[: struct.calcsize("<dBBddddd" + ("f" * 25))]
        parsed = SimulatorState.from_payload(legacy_payload)

        self.assertAlmostEqual(parsed.latitude_deg, 55.972)
        self.assertTrue(math.isnan(parsed.yoke_pitch_ratio))

    def test_fault_flags_are_available_without_changing_legacy_unpack_contract(self) -> None:
        packet = pack_packet(MSG_SIMULATOR_STATE, b"state", 8, 43, flags=0xA5)

        message_type, sequence, source_id, flags, payload = unpack_packet_with_flags(packet)

        self.assertEqual((message_type, sequence, source_id, flags, payload), (MSG_SIMULATOR_STATE, 8, 43, 0xA5, b"state"))
        self.assertEqual(unpack_packet(packet), (MSG_SIMULATOR_STATE, 8, 43, b"state"))


if __name__ == "__main__":
    unittest.main()
