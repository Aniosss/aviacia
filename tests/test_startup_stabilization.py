from __future__ import annotations

import unittest
import json
from pathlib import Path

from xp_pid_bridge.glideslope_controller import (
    CascadedApproachController,
    load_config,
    startup_stabilization_command,
)
from xp_pid_bridge.packets import (
    CONTROL_VALID_AILERON,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_THROTTLE_NORM,
    ControlCommand,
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
        roll_deg=1.2,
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
        distance_to_threshold_m=22000.0,
        runway_heading_deg=75.079,
        wind_dir_true_deg=0.0,
        wind_speed_mps=0.0,
        crosswind_mps=0.0,
        headwind_mps=0.0,
    )
    values.update(overrides)
    return SimulatorState(**values)


class StartupStabilizationTests(unittest.TestCase):
    def test_loads_observer_only_inhibit_window(self) -> None:
        source = ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json"
        payload = json.loads(source.read_text(encoding="utf-8"))
        payload["startup_command_inhibit_s"] = 12.0
        path = ROOT / "runs" / "test_startup_command_inhibit_config.json"
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(payload), encoding="utf-8")
            config = load_config(path)
        finally:
            if path.exists():
                path.unlink()

        self.assertEqual(config.startup_command_inhibit_s, 12.0)

    def test_command_holds_attitude_bank_and_bounded_throttle(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_pitch_deg = 20.0
        config.startup_command_stabilize_throttle_norm = 1.5

        command = startup_stabilization_command(make_state(), config)

        self.assertEqual(
            command.control_valid_mask,
            CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON | CONTROL_VALID_THROTTLE_NORM,
        )
        self.assertEqual(command.elevator_cmd_g, config.max_pitch_command_deg)
        self.assertEqual(command.aileron_cmd_deg, 1.2)
        self.assertEqual(command.throttle_left_norm, 1.0)
        self.assertEqual(command.throttle_right_norm, 1.0)

    def test_dynamic_mode_preserves_spawn_attitude_and_arrests_sink(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 4.0
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.4
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.1
        config.startup_command_stabilize_min_pitch_deg = -1.0
        config.startup_command_stabilize_max_pitch_deg = 7.0
        config.startup_command_stabilize_throttle_norm = 0.2
        config.startup_command_stabilize_target_ias_mps = 79.0
        config.startup_command_stabilize_speed_throttle_gain = 0.02
        config.startup_command_stabilize_min_throttle_norm = 0.08
        config.startup_command_stabilize_max_throttle_norm = 0.4

        command = startup_stabilization_command(
            make_state(
                pitch_deg=4.0,
                vertical_speed_mps=-6.0,
                q_deg_s=1.0,
                indicated_airspeed_mps=85.0,
            ),
            config,
        )

        # A steep sink pulls the target above the current 4 deg spawn pitch,
        # while excess airspeed reduces thrust during the short settle window.
        self.assertAlmostEqual(command.elevator_cmd_g, 5.5)
        self.assertAlmostEqual(command.throttle_left_norm, 0.08)
        self.assertAlmostEqual(command.throttle_right_norm, 0.08)

    def test_dynamic_mode_reduces_pitch_for_shallow_descent(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 4.0
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.4
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.0

        command = startup_stabilization_command(
            make_state(pitch_deg=4.0, vertical_speed_mps=-0.5),
            config,
        )

        self.assertAlmostEqual(command.elevator_cmd_g, 3.4)

    def test_sink_pitch_floor_prevents_nose_down_target_during_fast_sink(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 0.5
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.55
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.0
        config.startup_command_stabilize_min_pitch_deg = -1.0
        config.startup_command_stabilize_max_pitch_deg = 7.0
        config.startup_command_stabilize_sink_pitch_floor_enabled = True
        config.startup_command_stabilize_sink_pitch_floor_threshold_mps = 0.5
        config.startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps = 0.15
        config.startup_command_stabilize_sink_pitch_lead_max_deg = 1.0

        command = startup_stabilization_command(
            make_state(pitch_deg=3.4, vertical_speed_mps=-7.5), config
        )

        # The unprotected anchor law would command about 3.5 degrees here,
        # slightly below the current 3.4 degree attitude after damping. The
        # protected target stays above attitude by a bounded 0.825 degree lead.
        self.assertAlmostEqual(command.elevator_cmd_g, 4.225)

    def test_sink_pitch_floor_releases_for_shallow_descent(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 0.5
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.55
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.0
        config.startup_command_stabilize_sink_pitch_floor_enabled = True
        config.startup_command_stabilize_sink_pitch_floor_threshold_mps = 0.5
        config.startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps = 0.15
        config.startup_command_stabilize_sink_pitch_lead_max_deg = 1.0

        command = startup_stabilization_command(
            make_state(pitch_deg=3.4, vertical_speed_mps=-2.3), config
        )

        # Once the sink is inside the small activation margin, normal
        # anchor-based recovery remains responsible for trimming back.
        self.assertAlmostEqual(command.elevator_cmd_g, 0.665)

    def test_sink_pitch_floor_can_cap_post_teleport_attitude_ratchet(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 0.5
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.55
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.0
        config.startup_command_stabilize_min_pitch_deg = -1.0
        config.startup_command_stabilize_max_pitch_deg = 7.0
        config.startup_command_stabilize_sink_pitch_floor_enabled = True
        config.startup_command_stabilize_sink_pitch_floor_threshold_mps = 0.5
        config.startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps = 0.15
        config.startup_command_stabilize_sink_pitch_lead_max_deg = 1.0
        config.startup_command_stabilize_sink_pitch_floor_max_attitude_deg = 5.0

        command = startup_stabilization_command(
            make_state(pitch_deg=6.0, vertical_speed_mps=-7.5), config
        )

        self.assertAlmostEqual(command.elevator_cmd_g, 5.0)

    def test_dynamic_mode_limits_teleport_pitch_rate_spike(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 4.0
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.4
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.1
        config.startup_command_stabilize_max_abs_pitch_rate_deg_s = 6.0

        command = startup_stabilization_command(
            make_state(vertical_speed_mps=-2.0, q_deg_s=-100.0),
            config,
        )

        # A teleport-rate spike is bounded to the configured physical limit,
        # so it cannot command an abrupt nose-up recovery.
        self.assertAlmostEqual(command.elevator_cmd_g, 4.6)

    def test_dynamic_mode_damps_pitch_overshoot_only_when_sink_is_not_excessive(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 4.0
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.4
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.0
        config.startup_command_stabilize_overshoot_damping_gain = 0.5

        command = startup_stabilization_command(
            make_state(pitch_deg=6.0, vertical_speed_mps=-1.0),
            config,
        )

        # VS correction asks for 3.6 deg, but 2 deg of actual overshoot pulls
        # the target back to 2.6 deg instead of allowing trim to keep lifting.
        self.assertAlmostEqual(command.elevator_cmd_g, 2.6)

    def test_dynamic_mode_preserves_recovery_while_damping_pitch_overshoot(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 4.0
        config.startup_command_stabilize_target_vs_mps = -2.0
        config.startup_command_stabilize_vs_gain_deg_per_mps = 0.4
        config.startup_command_stabilize_pitch_rate_damping_gain = 0.0
        config.startup_command_stabilize_overshoot_damping_gain = 0.5

        command = startup_stabilization_command(
            make_state(pitch_deg=6.0, vertical_speed_mps=-5.0),
            config,
        )

        # The 1.2-degree VS recovery is retained, but the damping term may
        # remove at most half of it while the spawned aircraft is over-pitched.
        self.assertAlmostEqual(command.elevator_cmd_g, 4.6)

    def test_dynamic_mode_falls_back_to_finite_static_command_for_bad_state(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_dynamic_enabled = True
        config.startup_command_stabilize_pitch_deg = 0.5
        config.startup_command_stabilize_throttle_norm = 0.2

        command = startup_stabilization_command(
            make_state(vertical_speed_mps=float("nan"), indicated_airspeed_mps=float("nan")),
            config,
        )

        self.assertEqual(command.elevator_cmd_g, 0.5)
        self.assertEqual(command.throttle_left_norm, 0.2)

    def test_optional_heading_hold_limits_roll_during_spawn_handoff(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_heading_gain = 0.4
        config.startup_command_stabilize_max_roll_deg = 2.0

        command = startup_stabilization_command(
            make_state(yaw_deg=81.0, runway_heading_deg=75.0, roll_deg=0.7),
            config,
        )

        # Heading is six degrees right of the runway, so the transitional
        # command calls for a bounded left bank before the full cascade arms.
        self.assertEqual(command.aileron_cmd_deg, -2.0)

    def test_high_path_handoff_caps_only_positive_pitch_seed(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")
        config.startup_command_stabilize_high_path_handoff_error_m = 20.0
        config.startup_command_stabilize_high_path_handoff_max_pitch_seed_deg = 0.0
        controller = CascadedApproachController(config)
        probe = make_state(distance_to_threshold_m=22000.0, baro_altitude_m=0.0)
        ready, reference_m, _error_m, _vs_mps, _correction_mps = controller._geometric_profile(probe)
        self.assertTrue(ready)

        high_path_state = make_state(
            distance_to_threshold_m=22000.0,
            baro_altitude_m=reference_m + 50.0,
        )
        command = ControlCommand(elevator_cmd_g=2.0, aileron_cmd_deg=0.0)
        controller.prime_startup_handoff(command, high_path_state)
        self.assertEqual(controller._last_pitch_cmd_deg, 0.0)

        below_path_state = make_state(
            distance_to_threshold_m=22000.0,
            baro_altitude_m=reference_m - 50.0,
        )
        controller = CascadedApproachController(config)
        controller.prime_startup_handoff(command, below_path_state)
        self.assertEqual(controller._last_pitch_cmd_deg, 2.0)

    def test_default_startup_heading_hold_preserves_wings_level_behavior(self) -> None:
        config = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")

        command = startup_stabilization_command(
            make_state(yaw_deg=81.0, runway_heading_deg=75.0, roll_deg=0.7),
            config,
        )

        self.assertEqual(command.aileron_cmd_deg, 0.7)


if __name__ == "__main__":
    unittest.main()
