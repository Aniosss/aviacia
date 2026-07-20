from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g098_engine_left_vertical_damping_screen_v1.json"


class EngineLeftVerticalDampingScreenTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_changes_only_the_two_measured_vertical_terms(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertTrue(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 2)

        profiles = _load_profiles(MANIFEST)
        with tempfile.TemporaryDirectory() as temp_dir:
            materialized = _materialize_profiles(profiles, profiles[0], Path(temp_dir))
            candidate = json.loads(Path(materialized[0]["config"]).read_text(encoding="utf-8"))

        self.assertEqual(candidate["engine_asymmetry_weak_engine"], "auto")
        self.assertAlmostEqual(candidate["engine_asymmetry_weak_engine_command_scale"], 0.904)
        self.assertAlmostEqual(candidate["glideslope_vs_gain"], 0.92)
        self.assertAlmostEqual(candidate["pitch_rate_damping_gain"], 0.30)


if __name__ == "__main__":
    unittest.main()
