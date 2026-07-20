from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g013_vertical_capture_guard_floor_replay_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


class VerticalCaptureGuardFloorReplayTests(unittest.TestCase):
    def test_candidates_remain_offline_only(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["offline_replay_only"])
        self.assertFalse(contract["live_screen_allowed"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])

    def test_candidates_change_only_capture_and_guard_floor(self) -> None:
        profiles = _load_profiles(MANIFEST)
        baseline = json.loads(BASE.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, {}, Path(tmp))
            for profile in materialized[1:]:
                actual = json.loads(profile["config"].read_text(encoding="utf-8"))
                changed = {key: value for key, value in actual.items() if baseline.get(key) != value}
                expected = next(
                    item["overrides"] for item in profiles if item["name"] == profile["name"]
                )
                self.assertEqual(changed, expected)


if __name__ == "__main__":
    unittest.main()
