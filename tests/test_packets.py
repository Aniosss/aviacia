from __future__ import annotations

import math
import struct
import unittest

from xp_pid_bridge.packets import (
    MSG_CONTROL_COMMAND,
    MSG_SIMULATOR_STATE,
    ControlCommand,
    SimulatorState,
    pack_packet,
    unpack_packet,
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


if __name__ == "__main__":
    unittest.main()
