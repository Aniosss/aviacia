from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


class FinalAxisUnderclosureCandidateTests(unittest.TestCase):
    def test_candidate_changes_only_bounded_final_axis_boost_fields(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest_path = root / "config/pid_profiles/tz_v1_final_axis_underclosure_closure_boost_v1_manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        overrides = manifest["profiles"][0]["overrides"]
        self.assertEqual(
            set(overrides),
            {
                "final_axis_convergence_closure_boost_enabled",
                "final_axis_convergence_closure_boost_min_lateral_m",
                "final_axis_convergence_closure_boost_max_heading_error_deg",
                "final_axis_convergence_closure_boost_min_rate_mps",
                "final_axis_convergence_closure_boost_min_allowed_rate_mps",
                "final_axis_convergence_closure_boost_deg",
                "final_axis_convergence_closure_boost_near_deg",
            },
        )
        self.assertTrue(manifest["profiles"][0]["diagnostic_only"])
        self.assertGreaterEqual(overrides["final_axis_convergence_closure_boost_min_lateral_m"], 5.0)
        self.assertLessEqual(overrides["final_axis_convergence_closure_boost_near_deg"], 0.3)

    def test_candidate_materializes_as_a_valid_controller_config(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest_path = root / "config/pid_profiles/tz_v1_final_axis_underclosure_closure_boost_v1_manifest.json"
        profiles = _load_profiles(manifest_path)
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            config = load_config(str(materialized[0]["config"]))
        self.assertTrue(config.final_axis_convergence_closure_boost_enabled)
        self.assertAlmostEqual(config.final_axis_convergence_closure_boost_near_deg, 0.3)
        self.assertAlmostEqual(config.final_axis_convergence_closure_boost_min_rate_mps, 0.25)


if __name__ == "__main__":
    unittest.main()
