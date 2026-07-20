from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "g209_reverse_headwind_final_ils_recovery_screen_v1.json"


class G209ReverseHeadwindFinalIlsRecoveryScreenTests(unittest.TestCase):
    def test_profile_is_diagnostic_and_changes_only_declared_outer_vs_reference_fields(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(
            set(profile["overrides"]),
            {
                "geometric_profile_ils_blend",
                "geometric_profile_ils_final_blend",
                "glideslope_vs_gain",
                "approach_vs_feedback_filter_enabled",
                "approach_vs_feedback_filter_tau_s",
                "approach_vs_feedback_filter_oversink_margin_mps",
            },
        )
        self.assertEqual(profile["overrides"]["geometric_profile_ils_blend"], 0.08)
        self.assertEqual(profile["overrides"]["geometric_profile_ils_final_blend"], 0.5)

    def test_materialized_profile_preserves_all_inner_pid_and_terminal_actuator_settings(self) -> None:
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
        self.assertEqual(candidate.geometric_profile_ils_blend, 0.08)
        self.assertEqual(candidate.geometric_profile_ils_final_blend, 0.5)


if __name__ == "__main__":
    unittest.main()
