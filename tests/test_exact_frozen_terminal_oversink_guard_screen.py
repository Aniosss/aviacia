from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FROZEN = ROOT / "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json"
MANIFEST = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/baseline_terminal_oversink_guard_exact_frozen_screen_v1.json"


class ExactFrozenTerminalOversinkGuardScreenTests(unittest.TestCase):
    def test_candidate_is_exact_frozen_with_only_the_arrest_guard_enabled(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]

        self.assertEqual(
            hashlib.sha256(FROZEN.read_bytes()).hexdigest(),
            "ca38d20b4ba90c5cd88410da66efa762e14a8304c748bafecb527e6e606d0f6d",
        )
        self.assertEqual(
            profile["base_config"],
            "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json",
        )
        self.assertEqual(
            profile["overrides"],
            {
                "approach_geometric_oversink_guard_enabled": True,
                "approach_geometric_oversink_guard_distance_m": 7500.0,
                "approach_geometric_oversink_guard_high_path_error_m": 8.0,
                "approach_geometric_oversink_guard_margin_mps": 0.35,
                "approach_geometric_oversink_guard_gain_deg_per_mps": 0.65,
                "approach_geometric_oversink_guard_max_pitch_deg": 1.0,
                "approach_geometric_oversink_guard_pitch_rate_damping_gain": 0.14,
                "approach_geometric_oversink_guard_pitch_rate_deg_s": 3.0,
            },
        )
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])


if __name__ == "__main__":
    unittest.main()
