from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g092_engine_auto_allocation_screen_v1.json"


class EngineAutoAllocationScreenTests(unittest.TestCase):
    def test_screen_keeps_pid_fixed_and_uses_auto_side_health_status(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertFalse(payload["scope"]["training_label_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)

        profiles = _load_profiles(MANIFEST)
        with tempfile.TemporaryDirectory() as temp_dir:
            materialized = _materialize_profiles(profiles, profiles[0], Path(temp_dir))
            candidate_payload = json.loads(Path(materialized[0]["config"]).read_text(encoding="utf-8"))

        self.assertTrue(candidate_payload["engine_asymmetry_throttle_compensation_enabled"])
        self.assertEqual(candidate_payload["engine_asymmetry_weak_engine"], "auto")
        self.assertAlmostEqual(candidate_payload["engine_asymmetry_weak_engine_command_scale"], 0.904)


if __name__ == "__main__":
    unittest.main()
