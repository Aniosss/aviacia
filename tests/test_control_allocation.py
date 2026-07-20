from __future__ import annotations

import unittest

from xp_pid_bridge.control_allocation import (
    ActuatorEffectiveness,
    ConstrainedControlAllocator,
    VirtualDemand,
)
from xp_pid_bridge.packets import (
    CONTROL_VALID_NOSE_WHEEL_TILLER,
    CONTROL_VALID_REVERSE,
    CONTROL_VALID_WHEEL_BRAKES,
)


class ControlAllocationTests(unittest.TestCase):
    def setUp(self) -> None:
        self.allocator = ConstrainedControlAllocator()

    def test_nominal_demand_tracks_with_zero_residual(self) -> None:
        result = self.allocator.allocate(
            VirtualDemand(
                pitch_deg=2.0,
                roll_deg=-3.0,
                yaw_deg=0.5,
                common_thrust_norm=0.42,
                speedbrake_ratio=0.2,
                gear_down=True,
            )
        )
        self.assertAlmostEqual(result.residual_l2, 0.0)
        self.assertEqual(result.saturation_channels, ())
        self.assertAlmostEqual(result.actuators.throttle_left_norm, 0.42)
        self.assertAlmostEqual(result.actuators.throttle_right_norm, 0.42)

    def test_engine_degradation_uses_independent_commands_and_reports_shortfall(self) -> None:
        result = self.allocator.allocate(
            VirtualDemand(common_thrust_norm=0.8),
            ActuatorEffectiveness(engine_left=0.5, engine_right=1.0),
        )
        self.assertEqual(result.actuators.throttle_left_norm, 1.0)
        self.assertAlmostEqual(result.actuators.throttle_right_norm, 0.8)
        self.assertIn("engine_left", result.saturation_channels)
        self.assertGreater(result.residual["common_thrust_norm"], 0.0)
        self.assertLess(result.authority_margin["engine_left"], result.authority_margin["engine_right"])

    def test_reverse_and_brakes_are_inhibited_in_the_air(self) -> None:
        result = self.allocator.allocate(VirtualDemand(reverse_norm=0.6, brake_norm=0.5))
        self.assertEqual(result.actuators.reverse_left_norm, 0.0)
        self.assertEqual(result.actuators.reverse_right_norm, 0.0)
        self.assertEqual(result.actuators.brake_left_norm, 0.0)
        self.assertIn("reverse_airborne_inhibited", result.saturation_channels)
        self.assertIn("brakes_airborne_inhibited", result.saturation_channels)

    def test_rollout_supports_independent_reverse_and_differential_braking(self) -> None:
        result = self.allocator.allocate(
            VirtualDemand(
                reverse_norm=0.7,
                brake_norm=0.5,
                brake_differential_norm=0.2,
                weight_on_wheels=True,
            ),
            ActuatorEffectiveness(reverse_left=0.4, reverse_right=1.0, brake_left=0.6, brake_right=1.0),
        )
        self.assertAlmostEqual(result.actuators.reverse_left_norm, 0.7)
        self.assertAlmostEqual(result.actuators.reverse_right_norm, 0.7)
        self.assertIn("reverse_left", result.saturation_channels)
        self.assertAlmostEqual(result.actuators.brake_left_norm, 0.42)
        self.assertAlmostEqual(result.actuators.brake_right_norm, 0.3)
        self.assertGreater(result.residual["brake_differential_norm"], 0.0)

    def test_gear_and_nose_wheel_faults_are_observable(self) -> None:
        result = self.allocator.allocate(
            VirtualDemand(gear_down=True, nose_wheel_steering_norm=0.8, weight_on_wheels=True),
            ActuatorEffectiveness(gear=0.0, nose_wheel=0.25),
        )
        self.assertFalse(result.actuators.gear_down)
        self.assertAlmostEqual(result.actuators.nose_wheel_steering_norm, 0.2)
        self.assertIn("gear", result.saturation_channels)
        self.assertIn("nose_wheel", result.saturation_channels)
        telemetry = result.telemetry()
        self.assertIn("allocation_residual_l2", telemetry)
        self.assertIn("min_authority_margin", telemetry)

    def test_packet_mapping_retains_independent_engine_and_reverse_commands(self) -> None:
        result = self.allocator.allocate(
            VirtualDemand(common_thrust_norm=0.4, reverse_norm=0.6, weight_on_wheels=True),
            ActuatorEffectiveness(engine_left=0.8, engine_right=1.0),
        )
        packet = result.actuators.to_control_command(self.allocator.limits)
        self.assertAlmostEqual(packet.throttle_left_norm, 0.5)
        self.assertAlmostEqual(packet.throttle_right_norm, 0.4)
        self.assertEqual(packet.reverse_left_cmd, 1)
        self.assertEqual(packet.reverse_right_cmd, 1)
        self.assertTrue(packet.control_valid_mask & CONTROL_VALID_NOSE_WHEEL_TILLER)
        self.assertTrue(packet.control_valid_mask & CONTROL_VALID_WHEEL_BRAKES)
        self.assertTrue(packet.control_valid_mask & CONTROL_VALID_REVERSE)


if __name__ == "__main__":
    unittest.main()
