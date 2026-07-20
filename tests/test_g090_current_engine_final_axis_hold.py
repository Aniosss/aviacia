from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g090_current_engine_final_axis_hold_screen_v1.json"


class CurrentEngineFinalAxisHoldTests(unittest.TestCase):
    def test_screen_only_enables_bounded_existing_axis_hold_after_engine_allocation(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertFalse(payload["scope"]["pid_k_changes_allowed"])
        self.assertFalse(payload["scope"]["pilot40_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 0)
        allocation = payload["profiles"][0]["overrides"]
        candidate = payload["profiles"][1]["overrides"]
        self.assertEqual({key: candidate[key] for key in allocation}, allocation)
        added = set(candidate) - set(allocation)
        self.assertTrue(added)
        self.assertTrue(all(key.startswith("final_axis_hold_") for key in added))
        self.assertTrue(candidate["final_axis_hold_enabled"])
        self.assertEqual(candidate["final_axis_hold_distance_m"], 11000.0)
        self.assertEqual(candidate["final_axis_hold_cross_track_max_distance_m"], 10000.0)
        self.assertFalse(candidate["final_axis_hold_preserve_stronger_existing"])


if __name__ == "__main__":
    unittest.main()
