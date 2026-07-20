from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


class FinalAxisUnderclosureCandidateV2Tests(unittest.TestCase):
    def test_v2_changes_only_the_bounded_near_final_boost_from_v1(self) -> None:
        root = Path(__file__).resolve().parents[1]
        v1 = json.loads(
            (root / "config/pid_profiles/tz_v1_final_axis_underclosure_closure_boost_v1_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        v2 = json.loads(
            (root / "config/pid_profiles/tz_v1_final_axis_underclosure_closure_boost_v2_manifest.json").read_text(
                encoding="utf-8"
            )
        )
        self.assertTrue(v2["profiles"][0]["diagnostic_only"])
        self.assertEqual(
            set(v2["profiles"][0]["overrides"]),
            set(v1["profiles"][0]["overrides"]),
        )
        changed = {
            key: value
            for key, value in v2["profiles"][0]["overrides"].items()
            if v1["profiles"][0]["overrides"][key] != value
        }
        self.assertEqual(changed, {"final_axis_convergence_closure_boost_near_deg": 0.4})

    def test_v2_materializes_below_the_existing_latched_final_axis_cap(self) -> None:
        root = Path(__file__).resolve().parents[1]
        profiles = _load_profiles(
            root / "config/pid_profiles/tz_v1_final_axis_underclosure_closure_boost_v2_manifest.json"
        )
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            config = load_config(str(materialized[0]["config"]))
        self.assertAlmostEqual(config.final_axis_convergence_closure_boost_near_deg, 0.4)
        self.assertLess(config.final_axis_convergence_closure_boost_near_deg, config.final_axis_convergence_latched_max_correction_deg)


if __name__ == "__main__":
    unittest.main()
