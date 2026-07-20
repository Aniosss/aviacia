from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/g208_reverse_headwind_vs_feedback_screen_v1.json"


class G208ReverseHeadwindVsFeedbackScreenTests(unittest.TestCase):
    def test_is_diagnostic_and_limits_changes_to_vertical_reference_and_feedback(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["coverage_only"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["requires_three_replicas_for_promotion"])

        profile = payload["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["overrides"],
            {
                "geometric_profile_ils_blend": 0.08,
                "geometric_profile_ils_final_blend": 0.08,
                "glideslope_vs_gain": 0.6,
                "approach_vs_feedback_filter_enabled": True,
                "approach_vs_feedback_filter_tau_s": 0.35,
                "approach_vs_feedback_filter_oversink_margin_mps": 0.7,
            },
        )

    def test_materialized_profile_preserves_inner_pid_and_flare_envelopes(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = load_config(
            ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json"
        )
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            candidate = load_config(str(materialized[0]["config"]))

        self.assertEqual(candidate.glideslope, base.glideslope)
        self.assertEqual(candidate.localizer, base.localizer)
        self.assertEqual(candidate.speed, base.speed)
        self.assertEqual(candidate.flare_radio_altitude_m, base.flare_radio_altitude_m)
        self.assertEqual(candidate.flare_vs_gain, base.flare_vs_gain)
        self.assertEqual(candidate.glideslope_vs_gain, 0.6)
        self.assertTrue(candidate.approach_vs_feedback_filter_enabled)
        self.assertEqual(candidate.approach_vs_feedback_filter_tau_s, 0.35)
        self.assertEqual(candidate.approach_vs_feedback_filter_oversink_margin_mps, 0.7)


if __name__ == "__main__":
    unittest.main()
