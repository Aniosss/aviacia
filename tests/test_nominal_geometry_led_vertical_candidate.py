from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_v1_nominal_geometry_led_vertical_v1_manifest.json"
FROZEN_CONFIG = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"


class NominalGeometryLedVerticalCandidateTests(unittest.TestCase):
    def test_candidate_changes_only_ils_vertical_reference_authority(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(profile["base_config"], "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json")
        self.assertEqual(profile["overrides"], {"geometric_profile_ils_blend": 0.08})

        frozen = json.loads(FROZEN_CONFIG.read_text(encoding="utf-8"))
        self.assertEqual(frozen["geometric_profile_ils_blend"], 1.0)
        self.assertEqual(frozen.get("glideslope_vertical_sign", 1.0), 1.0)

    def test_candidate_materializes_with_geometry_led_vertical_reference(self) -> None:
        profiles = _load_profiles(MANIFEST)
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            config = load_config(str(materialized[0]["config"]))

        self.assertAlmostEqual(config.geometric_profile_ils_blend, 0.08)
        self.assertAlmostEqual(config.glideslope_vertical_sign, 1.0)


if __name__ == "__main__":
    unittest.main()
