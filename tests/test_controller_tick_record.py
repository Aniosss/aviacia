from __future__ import annotations

import math
import unittest
from types import SimpleNamespace

from xp_pid_bridge.glideslope_controller import (
    MODE_WARNING_ABORT,
    MODE_WARNING_SPEED_OUT_OF_BAND,
    build_mode_indication,
    controller_tick_record,
)
from xp_pid_bridge.packets import ControlCommand, SimulatorState


def state() -> SimulatorState:
    return SimulatorState(
        sim_time_s=42.125,
        flight_phase=1,
        weight_on_wheels=0,
        latitude_deg=55.95,
        longitude_deg=37.3,
        local_x_m=1.0,
        local_y_m=2.0,
        local_z_m=3.0,
        radio_altitude_m=450.0,
        baro_altitude_m=600.0,
        indicated_airspeed_mps=75.0,
        true_airspeed_mps=77.0,
        ground_speed_mps=74.0,
        vertical_speed_mps=-3.2,
        pitch_deg=2.5,
        roll_deg=-0.3,
        yaw_deg=75.1,
        p_deg_s=0.0,
        q_deg_s=0.1,
        r_deg_s=0.0,
        normal_accel_g=1.0,
        longitudinal_accel_mps2=0.0,
        lateral_accel_mps2=0.0,
        heading_error_deg=0.1,
        lateral_deviation_m=2.0,
        localizer_deviation_dots=0.02,
        glideslope_deviation_dots=-0.03,
        distance_to_threshold_m=9500.0,
        runway_heading_deg=75.0,
        wind_dir_true_deg=280.0,
        wind_speed_mps=6.0,
        crosswind_mps=4.0,
        headwind_mps=3.0,
        yoke_pitch_ratio=math.nan,
    )


class ControllerTickRecordTests(unittest.TestCase):
    def test_record_is_exact_and_strict_json_safe(self) -> None:
        controller = SimpleNamespace(
            phase="INTERCEPT",
            last_guidance={"reference_altitude_m": 601.2345, "inactive": math.nan},
            config=SimpleNamespace(
                intercept_localizer_arm_dots=0.7,
                intercept_glideslope_arm_dots=0.7,
                speed_target_mps=75.0,
            ),
        )
        command = ControlCommand(elevator_cmd_g=0.321, aileron_cmd_deg=-0.25)

        record = controller_tick_record(
            packet_sequence=17,
            state=state(),
            command=command,
            controller=controller,
        )

        self.assertEqual(record["packet_sequence"], 17)
        self.assertEqual(record["phase"], "INTERCEPT")
        self.assertEqual(record["state"]["sim_time_s"], 42.125)
        self.assertEqual(record["state"]["yoke_pitch_ratio"], None)
        self.assertEqual(record["command"]["elevator_cmd_g"], 0.321)
        self.assertIsNone(record["command"]["throttle_left_norm"])
        self.assertEqual(record["guidance"]["reference_altitude_m"], 601.2345)
        self.assertIsNone(record["guidance"]["inactive"])
        self.assertEqual(record["mode_indication"]["mode_ii_ready"], 1)
        self.assertEqual(record["mode_indication"]["mode_loc_capture"], 1)
        self.assertEqual(record["mode_indication"]["mode_gs_capture"], 1)

    def test_mode_indication_warns_without_changing_controller_state(self) -> None:
        config = SimpleNamespace(
            intercept_localizer_arm_dots=0.7,
            intercept_glideslope_arm_dots=0.7,
            speed_target_mps=60.0,
        )

        indication = build_mode_indication(
            state=state(),
            command=ControlCommand(throttle_left_norm=0.3, throttle_right_norm=0.3),
            phase="ABORT",
            config=config,
        )

        self.assertEqual(indication.mode_ii_ready, 0)
        self.assertEqual(indication.mode_thrust, 1)
        self.assertTrue(indication.warning_flags & MODE_WARNING_ABORT)
        self.assertTrue(indication.warning_flags & MODE_WARNING_SPEED_OUT_OF_BAND)


if __name__ == "__main__":
    unittest.main()
