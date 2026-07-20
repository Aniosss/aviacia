from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g015_dynamic_capture_sink_guard_replay_v1.json"
BASE = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


class DynamicCaptureSinkGuardReplayTests(unittest.TestCase):
    def test_candidates_are_offline_only_and_not_labels(self) -> None:
        contract = json.loads(MANIFEST.read_text(encoding="utf-8"))["selection_contract"]
        self.assertTrue(contract["offline_replay_only"])
        self.assertFalse(contract["live_screen_allowed"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])

    def test_candidates_change_only_g013_capture_and_dynamic_guard_shape(self) -> None:
        profiles = _load_profiles(MANIFEST)
        baseline = json.loads(BASE.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as temporary:
            materialized = _materialize_profiles(profiles, {}, Path(temporary))
            for profile in materialized:
                actual = json.loads(profile["config"].read_text(encoding="utf-8"))
                changed = {key: value for key, value in actual.items() if baseline.get(key) != value}
                expected = next(item["overrides"] for item in profiles if item["name"] == profile["name"])
                self.assertEqual(changed, expected)

    def test_dynamic_grid_is_bounded_and_ordered(self) -> None:
        profiles = json.loads(MANIFEST.read_text(encoding="utf-8"))["profiles"]
        dynamic = profiles[1:]
        gains = [item["overrides"]["intercept_capture_sink_guard_recovery_gain_deg_per_mps"] for item in dynamic]
        self.assertEqual(gains, sorted(gains))
        self.assertTrue(all(0.0 < gain <= 0.4 for gain in gains))
        for item in dynamic:
            overrides = item["overrides"]
            self.assertTrue(overrides["intercept_capture_sink_guard_dynamic_enabled"])
            self.assertEqual(overrides["intercept_capture_sink_guard_recovery_max_pitch_deg"], 0.8)
            self.assertEqual(overrides["intercept_capture_sink_guard_recovery_pitch_rate_damping_gain"], 0.1)


if __name__ == "__main__":
    unittest.main()
