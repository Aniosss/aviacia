from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


class NominalGlideslopePolarityCandidateTests(unittest.TestCase):
    def test_candidate_changes_only_the_measured_hsi_polarity(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest_path = root / "config/pid_profiles/tz_v1_nominal_glideslope_polarity_v1_manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

        profile = manifest["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json")
        self.assertEqual(profile["overrides"], {"glideslope_vertical_sign": -1.0})

    def test_candidate_materializes_with_inverted_glideslope_sign(self) -> None:
        root = Path(__file__).resolve().parents[1]
        profiles = _load_profiles(root / "config/pid_profiles/tz_v1_nominal_glideslope_polarity_v1_manifest.json")
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            config = load_config(str(materialized[0]["config"]))

        self.assertAlmostEqual(config.glideslope_vertical_sign, -1.0)


if __name__ == "__main__":
    unittest.main()
