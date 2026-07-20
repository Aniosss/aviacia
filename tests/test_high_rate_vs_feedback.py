from __future__ import annotations

import unittest
from pathlib import Path

from xp_pid_bridge.contracts import ScenarioConfig
from xp_pid_bridge.glideslope_controller import TwoPidApproachController, load_config
from xp_pid_bridge.legacy_xpcx import simulator_state_from_approach_state

from tests.test_approach_v1 import make_state


ROOT = Path(__file__).resolve().parents[1]
FROZEN_CONFIG = ROOT / "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class HighRateVsFeedbackTests(unittest.TestCase):
    def _state(self, vertical_speed_mps: float):
        return simulator_state_from_approach_state(
            make_state(vertical_speed_mps=vertical_speed_mps), ScenarioConfig()
        )

    def _controller(self) -> TwoPidApproachController:
        config = load_config(FROZEN_CONFIG)
        config.glideslope_vs_gain = 0.82
        config.glideslope_vs_gain_high_rate_start_mps = 3.6
        config.glideslope_vs_gain_high_rate_full_mps = 5.0
        config.glideslope_vs_gain_high_rate_min_scale = 0.65
        config.glideslope_vs_gain_high_rate_disable_below_profile_error_m = 10.0
        return TwoPidApproachController(config)

    def test_disabled_schedule_preserves_nominal_gain(self) -> None:
        config = load_config(FROZEN_CONFIG)
        controller = TwoPidApproachController(config)

        self.assertAlmostEqual(
            controller._effective_glideslope_vs_gain(self._state(-5.0), -8.0),
            config.glideslope_vs_gain,
        )

    def test_high_descent_rate_schedule_reduces_gain_above_path(self) -> None:
        controller = self._controller()

        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-3.0), -8.0), 0.82)
        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-5.0), -8.0), 0.533)

    def test_low_path_recovery_bypasses_high_rate_reduction(self) -> None:
        controller = self._controller()

        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-5.0), 10.0), 0.82)
        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-5.0), 12.0), 0.82)

    def test_high_path_recovery_can_bypass_high_rate_reduction_only_when_opted_in(self) -> None:
        controller = self._controller()

        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-5.0), -10.0), 0.533)
        controller.config.glideslope_vs_gain_high_rate_disable_above_profile_error_m = -8.0
        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-5.0), -10.0), 0.82)
        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(self._state(-5.0), -6.0), 0.533)


if __name__ == "__main__":
    unittest.main()
