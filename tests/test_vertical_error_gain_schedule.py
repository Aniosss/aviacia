from __future__ import annotations

import math
import unittest
from pathlib import Path

from xp_pid_bridge.glideslope_controller import CascadedApproachController, load_config
from xp_pid_bridge.packets import SimulatorState


ROOT = Path(__file__).resolve().parents[1]


def _state(vertical_speed_mps: float) -> SimulatorState:
    nan = math.nan
    return SimulatorState(
        0.0, 0, 0, nan, nan, nan, nan, nan, nan, 1000.0, 80.0, nan, 80.0,
        vertical_speed_mps, 0.0, 0.0, nan, 0.0, 0.0, 0.0, nan, nan, nan,
        0.0, 0.0, 0.0, 0.0, 12000.0, 75.0, nan, nan, nan, nan,
    )


class VerticalErrorGainScheduleTests(unittest.TestCase):
    def test_default_thresholds_preserve_frozen_gain(self) -> None:
        config = load_config(ROOT / "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json")
        controller = CascadedApproachController(config)

        self.assertEqual(
            controller._effective_glideslope_vs_gain(_state(-6.0), target_vs_mps=-3.0),
            config.glideslope_vs_gain,
        )

    def test_schedule_reduces_gain_symmetrically_outside_tracking_band(self) -> None:
        config = load_config(ROOT / "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json")
        config.glideslope_vs_gain = 1.0
        config.glideslope_vs_gain_error_start_mps = 0.5
        config.glideslope_vs_gain_error_full_mps = 1.5
        config.glideslope_vs_gain_error_min_scale = 0.4
        controller = CascadedApproachController(config)

        self.assertEqual(controller._effective_glideslope_vs_gain(_state(-3.5), target_vs_mps=-3.0), 1.0)
        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(_state(-4.5), target_vs_mps=-3.0), 0.4)
        self.assertAlmostEqual(controller._effective_glideslope_vs_gain(_state(-1.5), target_vs_mps=-3.0), 0.4)

        scale, error_mps, active = controller._glideslope_vs_error_gain_scale(
            _state(-4.5), target_vs_mps=-3.0
        )
        self.assertAlmostEqual(scale, 0.4)
        self.assertAlmostEqual(error_mps, 1.5)
        self.assertTrue(active)


if __name__ == "__main__":
    unittest.main()
