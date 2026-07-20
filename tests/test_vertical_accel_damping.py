from __future__ import annotations

import json
import unittest
from pathlib import Path

from xp_pid_bridge.glideslope_controller import TwoPidApproachController, load_config
from xp_pid_bridge.legacy_xpcx import simulator_state_from_approach_state
from xp_pid_bridge.contracts import ScenarioConfig

from tests.test_approach_v1 import make_state


ROOT = Path(__file__).resolve().parents[1]
FROZEN_CONFIG = ROOT / "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class VerticalAccelerationDampingTests(unittest.TestCase):
    def _state(self, vertical_speed_mps: float):
        return simulator_state_from_approach_state(
            make_state(vertical_speed_mps=vertical_speed_mps), ScenarioConfig()
        )

    def test_zero_gain_is_an_exact_no_command_compatibility_mode(self) -> None:
        controller = TwoPidApproachController(load_config(FROZEN_CONFIG))

        first = controller._vertical_accel_damping(self._state(-3.0), 0.2)
        second = controller._vertical_accel_damping(self._state(-4.0), 0.2)

        self.assertEqual(first[0], 0.0)
        self.assertEqual(second[0], 0.0)
        self.assertAlmostEqual(second[1], -5.0)

    def test_damping_opposes_a_fastening_descent_and_respects_bound(self) -> None:
        config = load_config(FROZEN_CONFIG)
        config.vertical_accel_damping_gain_deg_per_mps2 = 0.3
        config.vertical_accel_damping_filter_tau_s = 0.2
        config.vertical_accel_damping_max_abs_deg = 0.75
        controller = TwoPidApproachController(config)

        controller._vertical_accel_damping(self._state(-3.0), 0.2)
        damping_deg, raw_accel_mps2, filtered_accel_mps2 = controller._vertical_accel_damping(
            self._state(-4.0), 0.2
        )

        self.assertAlmostEqual(raw_accel_mps2, -5.0)
        self.assertAlmostEqual(filtered_accel_mps2, -5.0)
        self.assertAlmostEqual(damping_deg, 0.75)

    def test_screen_manifest_is_isolated_and_diagnostic_only(self) -> None:
        payload = json.loads(
            (ROOT / "config/pid_profiles/g011_vertical_accel_damping_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = payload["profiles"]

        self.assertEqual(
            [profile["name"] for profile in profiles],
            ["vertical_accel_damping_030", "vertical_accel_damping_045"],
        )
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertTrue(
            all(
                profile["base_config"]
                == "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"
                for profile in profiles
            )
        )
        self.assertEqual(
            profiles[0]["overrides"],
            {
                "vertical_accel_damping_gain_deg_per_mps2": 0.3,
                "vertical_accel_damping_filter_tau_s": 0.2,
                "vertical_accel_damping_max_abs_deg": 0.75,
            },
        )
        self.assertEqual(
            profiles[1]["overrides"],
            {
                "vertical_accel_damping_gain_deg_per_mps2": 0.45,
                "vertical_accel_damping_filter_tau_s": 0.2,
                "vertical_accel_damping_max_abs_deg": 0.75,
            },
        )
        self.assertTrue(
            all(profile["overrides"]["vertical_accel_damping_max_abs_deg"] <= 0.75 for profile in profiles)
        )


if __name__ == "__main__":
    unittest.main()
