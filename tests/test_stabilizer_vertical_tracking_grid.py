from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_vertical_tracking_grid_v1.json"


class StabilizerVerticalTrackingGridTests(unittest.TestCase):
    def test_grid_is_shared_diagnostic_and_changes_only_vertical_tracking_gain(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]
        self.assertTrue(contract["coverage_only"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertEqual(contract["shared_fault_group"], "stabilizer_bias")
        self.assertEqual(
            [profile["overrides"] for profile in manifest["profiles"]],
            [
                {"glideslope_vs_gain": 1.25},
                {"glideslope_vs_gain": 1.15},
            ],
        )

    def test_materialized_grid_preserves_non_vertical_k04_settings(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = load_config(str(ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"))
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            candidates = [load_config(str(profile["config"])) for profile in materialized]
        self.assertEqual([candidate.glideslope_vs_gain for candidate in candidates], [1.25, 1.15])
        for candidate in candidates:
            self.assertEqual(candidate.localizer_intercept_deg_per_dot, base.localizer_intercept_deg_per_dot)
            self.assertEqual(candidate.geometric_lateral_max_correction_deg, base.geometric_lateral_max_correction_deg)
            self.assertEqual(candidate.roll_heading_gain, base.roll_heading_gain)
            self.assertEqual(candidate.speed, base.speed)


if __name__ == "__main__":
    unittest.main()
