from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_auto_capture_replay_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


class StabilizerAutoCaptureReplayTests(unittest.TestCase):
    def test_candidate_changes_only_capture_line_structure(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["offline_replay_only"])
        self.assertFalse(contract["live_screen_allowed"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])

        profiles = {row["name"]: row for row in payload["profiles"]}
        self.assertEqual(profiles["stabilizer_k04_control"]["overrides"], {})
        self.assertEqual(
            profiles["stabilizer_k04_auto_capture_line"]["overrides"],
            {
                "intercept_capture_auto_offset_enabled": True,
                "intercept_capture_auto_offset_limit_m": 180.0,
                "intercept_capture_auto_offset_min_abs_m": 20.0,
            },
        )

    def test_candidate_preserves_all_other_frozen_config_values(self) -> None:
        profiles = _load_profiles(MANIFEST)
        baseline = json.loads(BASE.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, {}, Path(tmp))
            candidate = next(row for row in materialized if row["name"] == "stabilizer_k04_auto_capture_line")
            actual = json.loads(candidate["config"].read_text(encoding="utf-8"))
        changed = {key: value for key, value in actual.items() if baseline.get(key) != value}
        self.assertEqual(changed, profiles[1]["overrides"])


if __name__ == "__main__":
    unittest.main()
