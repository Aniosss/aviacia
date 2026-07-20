from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g014_vertical_handoff_blend_replay_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


class VerticalHandoffBlendReplayTests(unittest.TestCase):
    def test_candidates_remain_offline_only(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["offline_replay_only"])
        self.assertFalse(contract["live_screen_allowed"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])

    def test_candidates_change_only_g013_capture_and_handoff_length(self) -> None:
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

    def test_handoff_lengths_are_ordered_and_end_at_the_same_release_gate(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        lengths = [
            item["overrides"]["intercept_approach_vertical_blend_distance_m"]
            for item in payload["profiles"][1:]
        ]
        self.assertEqual(lengths, sorted(lengths))
        self.assertEqual(lengths, [1500.0, 2200.0, 3000.0])


if __name__ == "__main__":
    unittest.main()
