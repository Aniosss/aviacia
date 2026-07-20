from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
G090 = ROOT / "config" / "pid_profiles" / "g090_current_engine_final_axis_hold_screen_v1.json"
G091 = ROOT / "config" / "pid_profiles" / "g091_current_engine_ils_geometry_reference_screen_v1.json"


class CurrentEngineIlsGeometryReferenceTests(unittest.TestCase):
    def test_reference_screen_only_adds_the_measured_geometry_fit_to_g090(self) -> None:
        g090 = json.loads(G090.read_text(encoding="utf-8"))
        g091 = json.loads(G091.read_text(encoding="utf-8"))
        self.assertFalse(g091["scope"]["pid_k_changes_allowed"])
        self.assertFalse(g091["scope"]["pilot40_allowed"])
        self.assertEqual(g091["selection_contract"]["tunable_pid_parameter_count"], 0)
        base = g090["profiles"][1]["overrides"]
        candidate = g091["profiles"][0]["overrides"]
        self.assertEqual({key: candidate[key] for key in base}, base)
        self.assertEqual(
            set(candidate) - set(base),
            {"geometric_profile_glideslope_deg", "geometric_profile_altitude_bias_m"},
        )
        self.assertAlmostEqual(candidate["geometric_profile_glideslope_deg"], 3.027)
        self.assertAlmostEqual(candidate["geometric_profile_altitude_bias_m"], 7.448)


if __name__ == "__main__":
    unittest.main()
