from __future__ import annotations

import unittest
from dataclasses import fields
import math
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import (
    ADAPTIVE_GAIN_SPECS,
    LIVE_CONTROL_ARCHITECTURE,
    AdaptiveGainVector,
    apply_adaptive_gain_vector,
)
from xp_pid_bridge.glideslope_controller import CascadedApproachController, load_config
from xp_pid_bridge.packets import SimulatorState


ROOT = Path(__file__).resolve().parents[1]


class AdaptiveGainContractTests(unittest.TestCase):
    def setUp(self) -> None:
        self.baseline = load_config(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json")

    def test_identity_vector_preserves_every_live_config_field(self) -> None:
        adapted = apply_adaptive_gain_vector(self.baseline, AdaptiveGainVector.identity())

        for field in fields(self.baseline):
            actual = getattr(adapted, field.name)
            expected = getattr(self.baseline, field.name)
            if isinstance(actual, float) and isinstance(expected, float) and math.isnan(expected):
                self.assertTrue(math.isnan(actual), field.name)
            else:
                self.assertEqual(actual, expected, field.name)

    def test_vector_changes_only_allow_listed_config_fields(self) -> None:
        values = AdaptiveGainVector.identity().as_dict()
        values["roll_heading_gain"] = 1.1
        values["speed_pid_kp"] = 0.9
        adapted = apply_adaptive_gain_vector(self.baseline, AdaptiveGainVector.from_mapping(values))

        self.assertAlmostEqual(adapted.roll_heading_gain, self.baseline.roll_heading_gain * 1.1)
        self.assertAlmostEqual(adapted.speed.kp, self.baseline.speed.kp * 0.9)
        self.assertEqual(adapted.max_roll_command_deg, self.baseline.max_roll_command_deg)
        self.assertEqual(adapted.throttle_max, self.baseline.throttle_max)
        self.assertEqual(adapted.flare_pitch_base_deg, self.baseline.flare_pitch_base_deg)

    def test_identity_vector_preserves_first_live_command(self) -> None:
        state = SimulatorState(
            sim_time_s=100.0,
            flight_phase=1,
            weight_on_wheels=0,
            latitude_deg=55.96,
            longitude_deg=37.38,
            local_x_m=0.0,
            local_y_m=0.0,
            local_z_m=0.0,
            radio_altitude_m=500.0,
            baro_altitude_m=900.0,
            indicated_airspeed_mps=79.0,
            true_airspeed_mps=79.0,
            ground_speed_mps=79.0,
            vertical_speed_mps=-3.5,
            pitch_deg=1.0,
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
            distance_to_threshold_m=8_000.0,
            runway_heading_deg=75.079,
            wind_dir_true_deg=0.0,
            wind_speed_mps=0.0,
            crosswind_mps=0.0,
            headwind_mps=0.0,
        )
        baseline_command = CascadedApproachController(self.baseline).update(state)
        identity_command = CascadedApproachController(
            apply_adaptive_gain_vector(self.baseline, AdaptiveGainVector.identity())
        ).update(state)

        for field in fields(baseline_command):
            actual = getattr(identity_command, field.name)
            expected = getattr(baseline_command, field.name)
            if isinstance(actual, float) and isinstance(expected, float) and math.isnan(expected):
                self.assertTrue(math.isnan(actual), field.name)
            else:
                self.assertEqual(actual, expected, field.name)

    def test_vector_rejects_unknown_direct_actuator_keys_and_out_of_range_values(self) -> None:
        values = AdaptiveGainVector.identity().as_dict()
        values["throttle_command"] = 0.5
        with self.assertRaisesRegex(ValueError, "unknown=throttle_command"):
            AdaptiveGainVector.from_mapping(values)

        values = AdaptiveGainVector.identity().as_dict()
        values["speed_pid_kp"] = 2.0
        with self.assertRaisesRegex(ValueError, "speed_pid_kp"):
            AdaptiveGainVector.from_mapping(values)

    def test_architecture_is_advisory_and_has_a_small_explicit_vector(self) -> None:
        self.assertFalse(LIVE_CONTROL_ARCHITECTURE.direct_actuator_authority)
        self.assertEqual(LIVE_CONTROL_ARCHITECTURE.learned_component_role, "advisory_gain_scheduler")
        self.assertEqual(len(ADAPTIVE_GAIN_SPECS), 9)
        self.assertEqual(
            LIVE_CONTROL_ARCHITECTURE.layers,
            (
                "guidance_reference",
                "fixed_inner_loops",
                "energy_management",
                "control_allocation",
                "safety_supervision",
            ),
        )


if __name__ == "__main__":
    unittest.main()
