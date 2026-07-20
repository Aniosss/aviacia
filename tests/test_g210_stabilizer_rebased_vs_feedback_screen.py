from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _load_profiles, _materialize_profiles
from xp_pid_bridge.glideslope_controller import load_config


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "g210_stabilizer_rebased_vs_feedback_screen_v1.json"
BASELINE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "frozen_baseline_steady_headwind_120.json"


class G210StabilizerRebasedVsFeedbackScreenTests(unittest.TestCase):
    def test_is_shared_diagnostic_only_and_preserves_the_promotion_gate(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]

        self.assertEqual(contract["shared_fault_group"], "stabilizer_bias")
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["requires_three_replicas_for_promotion"])
        self.assertTrue(contract["requires_reference_agreement"])

    def test_keeps_the_reviewed_vertical_stability_layer_instead_of_k04_vertical_gain(self) -> None:
        profiles = _load_profiles(MANIFEST)
        base = load_config(BASELINE)
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles(profiles, profiles[0], Path(tmp))
            candidate = load_config(str(materialized[0]["config"]))

        self.assertEqual(candidate.glideslope_vs_gain, 0.6)
        self.assertTrue(candidate.approach_vs_feedback_filter_enabled)
        self.assertEqual(candidate.approach_vs_feedback_filter_tau_s, 0.35)
        self.assertEqual(candidate.approach_vs_feedback_filter_oversink_margin_mps, 0.7)
        self.assertNotEqual(candidate.glideslope_vs_gain, 1.0636762229704149)
        self.assertEqual(candidate.flare_radio_altitude_m, base.flare_radio_altitude_m)
        self.assertEqual(candidate.flare_vs_gain, base.flare_vs_gain)
        self.assertEqual(candidate.geometric_profile_ils_blend, base.geometric_profile_ils_blend)
        self.assertEqual(candidate.geometric_profile_ils_final_blend, base.geometric_profile_ils_final_blend)

    def test_only_declared_k04_and_reviewed_vertical_fields_change(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        overrides = manifest["profiles"][0]["overrides"]
        self.assertEqual(
            set(overrides),
            {
                "localizer_intercept_deg_per_dot",
                "geometric_lateral_max_correction_deg",
                "roll_heading_gain",
                "glideslope_vs_error_gain_mps_per_dot",
                "geometric_profile_vs_gain",
                "glideslope_vs_gain",
                "pid.speed.kp",
                "pid.speed.ki",
                "max_airbrake_cmd_mm",
                "approach_vs_feedback_filter_enabled",
                "approach_vs_feedback_filter_tau_s",
                "approach_vs_feedback_filter_oversink_margin_mps",
            },
        )


if __name__ == "__main__":
    unittest.main()
