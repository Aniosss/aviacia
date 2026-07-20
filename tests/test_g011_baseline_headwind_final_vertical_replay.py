from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "config" / "pid_profiles" / "g011_baseline_headwind_final_vertical_replay_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"
HANDOFF = {
    "geometric_profile_ils_blend": 0.35,
    "intercept_approach_vertical_blend_distance_m": 3000.0,
}


class G011BaselineHeadwindFinalVerticalReplayTests(unittest.TestCase):
    def test_surface_is_offline_only_and_uses_one_frozen_base(self) -> None:
        payload = json.loads(REPLAY.read_text(encoding="utf-8"))

        contract = payload["selection_contract"]
        self.assertTrue(contract["offline_only"])
        self.assertTrue(contract["diagnostic_only"])
        self.assertTrue(contract["pid_label_forbidden"])
        self.assertTrue(contract["requires_fresh_train_screen_before_live_use"])
        self.assertEqual(len(payload["profiles"]), 3)
        self.assertTrue(all(item["base_config"] == FROZEN for item in payload["profiles"]))

    def test_variants_only_touch_measured_final_vertical_terms(self) -> None:
        control, vs095, vs090_q032 = json.loads(REPLAY.read_text(encoding="utf-8"))["profiles"]

        self.assertEqual(control["overrides"], HANDOFF)
        self.assertEqual(
            vs095["overrides"], {**HANDOFF, "glideslope_vs_gain": 0.95}
        )
        self.assertEqual(
            vs090_q032["overrides"],
            {**HANDOFF, "glideslope_vs_gain": 0.9, "pitch_rate_damping_gain": 0.32},
        )
        forbidden = {"speed_target_mps", "roll_heading_gain", "flare_enabled", "throttle_max"}
        for profile in (control, vs095, vs090_q032):
            self.assertFalse(forbidden & set(profile["overrides"]))


if __name__ == "__main__":
    unittest.main()
