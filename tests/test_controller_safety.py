from __future__ import annotations

import math
import unittest
from pathlib import Path

from xp_pid_bridge.glideslope_controller import (
    CascadedApproachController,
    TwoPidApproachController,
    load_config,
)
from xp_pid_bridge.packets import (
    CONTROL_VALID_AILERON,
    CONTROL_VALID_AIRBRAKE,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_RUDDER,
    SimulatorState,
)


ROOT = Path(__file__).resolve().parents[1]


def make_state(**overrides) -> SimulatorState:
    values = dict(
        sim_time_s=1.0,
        flight_phase=1,
        weight_on_wheels=0,
        latitude_deg=55.96,
        longitude_deg=37.38,
        local_x_m=0.0,
        local_y_m=0.0,
        local_z_m=0.0,
        radio_altitude_m=100.0,
        baro_altitude_m=300.0,
        indicated_airspeed_mps=75.0,
        true_airspeed_mps=75.0,
        ground_speed_mps=75.0,
        vertical_speed_mps=-3.5,
        pitch_deg=0.0,
        roll_deg=0.0,
        yaw_deg=75.079,
        p_deg_s=0.0,
        q_deg_s=0.0,
        r_deg_s=0.0,
        normal_accel_g=1.0,
        longitudinal_accel_mps2=0.0,
        lateral_accel_mps2=0.0,
        heading_error_deg=0.0,
        lateral_deviation_m=0.0,
        localizer_deviation_dots=0.0,
        glideslope_deviation_dots=0.0,
        distance_to_threshold_m=1000.0,
        runway_heading_deg=75.079,
        wind_dir_true_deg=0.0,
        wind_speed_mps=0.0,
        crosswind_mps=0.0,
        headwind_mps=0.0,
    )
    values.update(overrides)
    return SimulatorState(**values)


class ControllerSafetyTests(unittest.TestCase):
    def make_controller(self) -> CascadedApproachController:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        return CascadedApproachController(config)

    def test_legacy_controller_name_is_an_alias_for_cascaded_architecture(self) -> None:
        self.assertIs(TwoPidApproachController, CascadedApproachController)

    def test_controller_uses_simulator_time_for_control_dt_when_available(self) -> None:
        controller = self.make_controller()
        controller.update(make_state(sim_time_s=10.0, radio_altitude_m=500.0))

        controller.update(make_state(sim_time_s=10.1, radio_altitude_m=500.0))

        self.assertEqual(controller.last_guidance["control_dt_source"], "sim_time")
        self.assertAlmostEqual(float(controller.last_guidance["control_dt_s"]), 0.1, places=6)

    def test_pre_handoff_vertical_blend_uses_the_same_acceleration_damper_as_approach(self) -> None:
        controller = self.make_controller()
        controller.config.intercept_approach_vertical_blend_distance_m = 1000.0
        controller.config.intercept_capture_release_distance_m = 0.0
        controller._intercept_approach_vertical_blend_armed = True
        state = make_state(distance_to_threshold_m=500.0, pitch_deg=1.0, q_deg_s=0.2)

        plain = controller._intercept_approach_vertical_blend(
            state,
            geometric_profile_ready=True,
            nominal_profile_vs_mps=-4.0,
            profile_vs_correction_mps=0.0,
            vertical_accel_damping_deg=0.0,
        )
        damped = controller._intercept_approach_vertical_blend(
            state,
            geometric_profile_ready=True,
            nominal_profile_vs_mps=-4.0,
            profile_vs_correction_mps=0.0,
            vertical_accel_damping_deg=-0.35,
        )

        self.assertTrue(plain[0])
        self.assertTrue(damped[0])
        self.assertAlmostEqual(damped[3], plain[3] - 0.35)

    def test_unstable_approach_neutralizes_axes_after_persistence_timeout(self) -> None:
        controller = self.make_controller()
        controller.phase = "APPROACH"
        controller.config.unstable_approach_timeout_s = 0.3
        unstable = dict(
            radio_altitude_m=100.0,
            lateral_deviation_m=25.0,
            heading_error_deg=4.0,
        )

        controller.update(make_state(sim_time_s=20.0, **unstable))
        controller.update(make_state(sim_time_s=20.2, **unstable))
        final_state = make_state(sim_time_s=20.4, pitch_deg=4.0, roll_deg=-3.0, **unstable)
        command = controller.update(final_state)

        self.assertEqual(controller.phase, "ABORT")
        self.assertEqual(
            command.control_valid_mask,
            CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON | CONTROL_VALID_AIRBRAKE,
        )
        self.assertEqual(command.elevator_cmd_g, final_state.pitch_deg)
        self.assertEqual(command.aileron_cmd_deg, final_state.roll_deg)
        self.assertEqual(command.airbrake_cmd_mm, 0.0)
        self.assertIn("unstable_", str(controller.last_guidance["abort_reason"]))

    def test_converging_lateral_recovery_defers_abort_only_inside_bounded_window(self) -> None:
        controller = self.make_controller()
        controller.config.unstable_approach_timeout_s = 0.0
        controller.config.unstable_approach_allow_converging_lateral_recovery = True
        controller.config.unstable_approach_recovery_min_distance_m = 1500.0
        controller.config.unstable_approach_recovery_max_lateral_m = 300.0
        controller.config.unstable_approach_recovery_min_closure_rate_mps = 0.5

        controller.update(
            make_state(
                sim_time_s=20.0,
                distance_to_threshold_m=3000.0,
                lateral_deviation_m=180.0,
                heading_error_deg=-8.0,
                localizer_deviation_dots=5.0,
                baro_altitude_m=331.0,
            )
        )
        controller.phase = "APPROACH"
        controller.update(
            make_state(
                sim_time_s=20.2,
                distance_to_threshold_m=2985.0,
                lateral_deviation_m=175.0,
                heading_error_deg=-8.0,
                baro_altitude_m=330.0,
            )
        )

        self.assertEqual(controller.phase, "APPROACH")
        self.assertEqual(controller.last_guidance["converging_lateral_recovery_active"], 1.0)

        controller.update(
            make_state(
                sim_time_s=20.4,
                distance_to_threshold_m=1400.0,
                lateral_deviation_m=170.0,
                heading_error_deg=-8.0,
                baro_altitude_m=245.0,
            )
        )

        self.assertEqual(controller.phase, "ABORT")

    def test_missing_vertical_guidance_never_marks_nan_elevator_valid(self) -> None:
        controller = self.make_controller()

        command = controller.update(
            make_state(
                distance_to_threshold_m=30000.0,
                glideslope_deviation_dots=math.nan,
            )
        )

        self.assertFalse(command.control_valid_mask & CONTROL_VALID_ELEVATOR)
        self.assertTrue(math.isnan(command.elevator_cmd_g))

    def test_heading_error_and_yaw_rate_produce_bounded_rudder_command(self) -> None:
        controller = self.make_controller()
        controller.config.abort_on_unstable_approach = False
        controller.config.rudder_control_enabled = True

        command = controller.update(
            make_state(yaw_deg=73.079, heading_error_deg=2.0, r_deg_s=1.0)
        )

        self.assertTrue(command.control_valid_mask & CONTROL_VALID_RUDDER)
        self.assertAlmostEqual(command.rudder_cmd_deg, 0.18, places=6)
        self.assertLessEqual(abs(command.rudder_cmd_deg), controller.config.max_rudder_command_deg)


if __name__ == "__main__":
    unittest.main()
