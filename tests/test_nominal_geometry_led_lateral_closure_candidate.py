from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_v1_nominal_geometry_led_lateral_closure_v1_manifest.json"


class NominalGeometryLedLateralClosureCandidateTests(unittest.TestCase):
    def test_candidate_is_limited_to_vertical_reference_and_final_axis_closure(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json",
        )
        self.assertEqual(
            profile["overrides"],
            {
                "geometric_profile_ils_blend": 0.08,
                "final_axis_convergence_closure_boost_enabled": True,
                "final_axis_convergence_closure_boost_min_lateral_m": 5.0,
                "final_axis_convergence_closure_boost_max_heading_error_deg": 1.5,
                "final_axis_convergence_closure_boost_min_rate_mps": 0.25,
                "final_axis_convergence_closure_boost_min_allowed_rate_mps": -0.25,
                "final_axis_convergence_closure_boost_deg": 0.2,
                "final_axis_convergence_closure_boost_near_deg": 0.3,
            },
        )

    def test_candidate_materializes_with_expected_bounded_authority(self) -> None:
        profiles = _load_profiles(MANIFEST)
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            config = load_config(str(materialized[0]["config"]))

        self.assertAlmostEqual(config.geometric_profile_ils_blend, 0.08)
        self.assertAlmostEqual(config.glideslope_vertical_sign, 1.0)
        self.assertTrue(config.final_axis_convergence_closure_boost_enabled)
        self.assertAlmostEqual(config.final_axis_convergence_closure_boost_near_deg, 0.3)


if __name__ == "__main__":
    unittest.main()
