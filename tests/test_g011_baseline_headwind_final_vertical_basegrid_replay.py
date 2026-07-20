from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / "config" / "pid_profiles" / "g011_baseline_headwind_final_vertical_basegrid_replay_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"
COMMON = {
    "geometric_profile_ils_blend": 0.35,
    "intercept_approach_vertical_blend_distance_m": 3000.0,
}


class G011BaselineHeadwindFinalVerticalBasegridReplayTests(unittest.TestCase):
    def test_grid_is_offline_and_cannot_create_a_label(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]

        self.assertTrue(contract["offline_only"])
        self.assertTrue(contract["diagnostic_only"])
        self.assertTrue(contract["pid_label_forbidden"])
        self.assertTrue(contract["requires_fresh_train_screen_before_live_use"])
        self.assertTrue(contract["requires_independent_coverage_validation"])

    def test_grid_changes_only_mean_descent_and_vertical_stiffness(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        profiles = payload["profiles"]

        self.assertEqual(len(profiles), 4)
        for profile in profiles:
            self.assertEqual(profile["base_config"], FROZEN)
            self.assertEqual(set(profile["overrides"]), {*COMMON, "approach_pitch_base_deg", "glideslope_vs_gain", "pitch_rate_damping_gain"})
            self.assertEqual({key: profile["overrides"][key] for key in COMMON}, COMMON)

        bias = [profile["overrides"]["approach_pitch_base_deg"] for profile in profiles]
        vs_gain = [profile["overrides"]["glideslope_vs_gain"] for profile in profiles]
        q_gain = [profile["overrides"]["pitch_rate_damping_gain"] for profile in profiles]
        self.assertEqual(bias, [-0.75, -0.85, -0.9, -0.95])
        self.assertEqual(vs_gain, [0.9, 0.85, 0.8, 0.75])
        self.assertEqual(q_gain, [0.32, 0.32, 0.36, 0.4])


if __name__ == "__main__":
    unittest.main()
