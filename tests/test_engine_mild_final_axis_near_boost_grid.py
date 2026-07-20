from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_final_axis_near_boost_grid_v1.json"


class EngineMildFinalAxisNearBoostGridTests(unittest.TestCase):
    def test_grid_changes_only_the_existing_near_final_closure_addition(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertTrue(manifest["selection_contract"]["coverage_only"])
        profiles = manifest["profiles"]
        self.assertEqual([profile["name"] for profile in profiles], [
            "engine_mild_final_axis_near_boost_055",
            "engine_mild_final_axis_near_boost_060",
        ])
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(
            [profile["overrides"] for profile in profiles],
            [
                {"final_axis_convergence_closure_boost_near_deg": 0.55},
                {"final_axis_convergence_closure_boost_near_deg": 0.6},
            ],
        )

    def test_materialized_candidates_preserve_the_inherited_final_axis_cap(self) -> None:
        profiles = _load_profiles(MANIFEST)
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            configs = [load_config(str(profile["config"])) for profile in materialized]
        self.assertEqual(
            [config.final_axis_convergence_closure_boost_near_deg for config in configs],
            [0.55, 0.6],
        )
        self.assertTrue(all(config.final_axis_convergence_closure_boost_enabled for config in configs))
        self.assertTrue(
            all(
                config.final_axis_convergence_closure_boost_near_deg
                < config.final_axis_convergence_latched_max_correction_deg
                for config in configs
            )
        )


if __name__ == "__main__":
    unittest.main()
