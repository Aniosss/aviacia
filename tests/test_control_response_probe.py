from __future__ import annotations

import math
import unittest

from scripts.probe_xppython_control_response import (
    classify_response,
    command_packet,
    initial_command_sequence,
    phase_response_delta,
)
from xp_pid_bridge.packets import (
    CONTROL_VALID_ELEVATOR,
    MSG_CONTROL_COMMAND,
    ControlCommand,
    unpack_packet,
)


class ControlResponseProbeTests(unittest.TestCase):
    def test_pitch_command_packet_is_valid_and_preserves_source(self) -> None:
        packet = command_packet(7, 3235774466, CONTROL_VALID_ELEVATOR, pitch_deg=4.5)
        message_type, sequence, source_id, payload = unpack_packet(packet)
        command = ControlCommand.unpack_payload(payload)
        self.assertEqual(MSG_CONTROL_COMMAND, message_type)
        self.assertEqual(7, sequence)
        self.assertEqual(3235774466, source_id)
        self.assertEqual(CONTROL_VALID_ELEVATOR, command.control_valid_mask)
        self.assertAlmostEqual(4.5, command.elevator_cmd_g)
        self.assertTrue(math.isnan(command.aileron_cmd_deg))

    def test_response_classifier_detects_direction_and_deadband(self) -> None:
        self.assertEqual("expected_direction", classify_response(0.3, 1.0, 0.15))
        self.assertEqual("reversed_direction", classify_response(-0.3, 1.0, 0.15))
        self.assertEqual("no_measurable_response", classify_response(0.1, -1.0, 0.15))
        self.assertEqual("insufficient_telemetry", classify_response(math.nan, 1.0, 0.15))

    def test_phase_delta_uses_within_pulse_evolution(self) -> None:
        records = [{"pitch_deg": value} for value in (2.0, 2.1, 2.3, 2.8, 3.1, 3.3)]
        self.assertAlmostEqual(1.15, phase_response_delta(records, "pitch_deg"))

    def test_initial_sequence_uses_monotonic_uint32_milliseconds(self) -> None:
        self.assertEqual(1_234_567, initial_command_sequence(1_234_567_890_123))
        self.assertEqual(0, initial_command_sequence((1 << 32) * 1_000_000))
