from __future__ import annotations

import importlib.util
import sys
import types
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.py"


def load_bridge_module():
    package = types.ModuleType("XPPython3")
    package.xp = types.SimpleNamespace()
    previous = sys.modules.get("XPPython3")
    sys.modules["XPPython3"] = package
    try:
        spec = importlib.util.spec_from_file_location("bridge_pitch_limit_under_test", SOURCE)
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        if previous is None:
            sys.modules.pop("XPPython3", None)
        else:
            sys.modules["XPPython3"] = previous


class BridgePitchRateLimitTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.bridge_module = load_bridge_module()

    def make_bridge(self, rate: float):
        bridge = self.bridge_module.PythonInterface.__new__(self.bridge_module.PythonInterface)
        bridge.config = {"max_yoke_pitch_rate_per_s": rate}
        bridge._sim_time_s = 10.0
        bridge._get = lambda name, default=0.0: bridge._sim_time_s if name == "sim_time_s" else default
        bridge._last_yoke_pitch_ratio = 0.0
        bridge._last_yoke_pitch_wall_s = 10.0
        bridge._last_yoke_pitch_sim_s = 10.0
        return bridge

    def test_pitch_sidestick_rate_limit_bounds_each_step(self) -> None:
        bridge = self.make_bridge(0.35)
        original_monotonic = self.bridge_module.time.monotonic
        moments = iter((10.1, 10.2))
        self.bridge_module.time.monotonic = lambda: next(moments)
        try:
            bridge._sim_time_s = 10.1
            self.assertAlmostEqual(bridge._slew_limit_yoke_pitch_ratio(-0.45), -0.035)
            bridge._sim_time_s = 10.2
            self.assertAlmostEqual(bridge._slew_limit_yoke_pitch_ratio(-0.45), -0.070)
        finally:
            self.bridge_module.time.monotonic = original_monotonic

    def test_zero_rate_preserves_legacy_immediate_target(self) -> None:
        bridge = self.make_bridge(0.0)
        self.assertAlmostEqual(bridge._slew_limit_yoke_pitch_ratio(0.4), 0.4)

    def test_pitch_rate_limit_tracks_sim_time_at_two_x(self) -> None:
        bridge = self.make_bridge(0.35)
        original_monotonic = self.bridge_module.time.monotonic
        self.bridge_module.time.monotonic = lambda: 10.1
        try:
            bridge._sim_time_s = 10.2
            self.assertAlmostEqual(bridge._slew_limit_yoke_pitch_ratio(-0.45), -0.07)
        finally:
            self.bridge_module.time.monotonic = original_monotonic

    def test_inner_pitch_rate_damping_opposes_existing_nose_up_rate(self) -> None:
        bridge = self.bridge_module.PythonInterface.__new__(self.bridge_module.PythonInterface)
        bridge.config = {
            "pitch_hold_kp": 0.18,
            "inner_pitch_rate_kd": 0.03,
            "max_yoke_pitch_ratio": 0.8,
            "pitch_axis_sign": 1.0,
        }

        target = bridge._pitch_yoke_target_ratio(2.0, 1.0, 2.0)

        self.assertAlmostEqual(target, 0.12)

    def test_zero_inner_pitch_rate_damping_preserves_p_only_target(self) -> None:
        bridge = self.bridge_module.PythonInterface.__new__(self.bridge_module.PythonInterface)
        bridge.config = {
            "pitch_hold_kp": 0.18,
            "inner_pitch_rate_kd": 0.0,
            "max_yoke_pitch_ratio": 0.8,
            "pitch_axis_sign": 1.0,
        }

        self.assertAlmostEqual(bridge._pitch_yoke_target_ratio(2.0, 1.0, 2.0), 0.18)


if __name__ == "__main__":
    unittest.main()
