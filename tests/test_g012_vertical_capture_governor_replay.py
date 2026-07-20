from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g012_vertical_capture_governor_replay_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


class VerticalCaptureGovernorReplayTests(unittest.TestCase):
    def test_candidates_are_offline_only_and_share_one_structural_change(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["offline_replay_only"])
        self.assertFalse(contract["live_screen_allowed"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])

        candidates = payload["profiles"][1:]
        self.assertEqual(
            [candidate["overrides"]["intercept_capture_max_descent_mps"] for candidate in candidates],
            [3.6, 4.0, 4.3],
        )

    def test_candidates_change_only_capture_line_and_intercept_sink_ceiling(self) -> None:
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
