from __future__ import annotations

import importlib.util
import math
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
        spec = importlib.util.spec_from_file_location("bridge_runway_distance_under_test", SOURCE)
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        if previous is None:
            sys.modules.pop("XPPython3", None)
        else:
            sys.modules["XPPython3"] = previous


class BridgeRunwayThresholdDistanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.bridge = load_bridge_module()
        cls.runway = {
            "threshold_lat_deg": 55.96715,
            "threshold_lon_deg": 37.3865417,
            "heading_deg": 75.079,
        }

    def test_geometry_is_primary_when_ils_dme_is_displaced(self) -> None:
        # 1 km before a threshold on a north-south runway.  A plausible ILS
        # DME reading must not replace the physical threshold distance.
        runway = {"threshold_lat_deg": 55.0, "threshold_lon_deg": 37.0, "heading_deg": 0.0}
        aircraft_lat = 55.0 - math.degrees(1000.0 / self.bridge.EARTH_RADIUS_M)

        distance_m, source = self.bridge.runway_threshold_distance_m(
            aircraft_lat,
            37.0,
            runway,
            dme_nm=0.0,
        )

        self.assertEqual(source, "runway_geometry")
        self.assertAlmostEqual(distance_m, 1000.0, delta=0.01)

    def test_ils_dme_is_used_only_without_valid_geometry(self) -> None:
        distance_m, source = self.bridge.runway_threshold_distance_m(
            math.nan,
            math.nan,
            self.runway,
            dme_nm=1.25,
        )

        self.assertEqual(source, "ils_dme_fallback")
        self.assertEqual(distance_m, 1.25 * 1852.0)

    def test_nav_status_uses_the_same_geometry_source(self) -> None:
        interface = self.bridge.PythonInterface.__new__(self.bridge.PythonInterface)
        interface.config = {"runway": self.runway}
        interface._get = lambda name, default=math.nan: {
            "latitude_deg": 55.96715,
            "longitude_deg": 37.3865417,
            "hsi_dme_nm": 0.4,
        }.get(name, default)

        self.assertEqual(interface._distance_to_threshold_m(), 0.0)
        self.assertEqual(interface._distance_to_threshold_source(), "runway_geometry")


if __name__ == "__main__":
    unittest.main()
