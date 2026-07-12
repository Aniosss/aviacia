from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.neural_pid_shadow_advisory import build_advisory


ROOT = Path(__file__).resolve().parents[1]


class DeliveryModelTests(unittest.TestCase):
    def test_multihead_model_is_shadow_only(self) -> None:
        model_path = ROOT / "models" / "neural_pid_tuner_v1_multihead" / "model.json"
        model = json.loads(model_path.read_text(encoding="utf-8"))

        self.assertEqual(model["algorithm"], "weighted_multihead_ridge_numpy")
        self.assertEqual(model["actor_output_kind"], "pid_correction_deltas")
        self.assertFalse(model["may_output_direct_controls"])

    def test_shadow_advisory_does_not_apply_controls(self) -> None:
        model_path = ROOT / "models" / "neural_pid_tuner_v1_multihead" / "model.json"
        scenario_path = (
            ROOT
            / "examples"
            / "scenarios"
            / "uuee06c_a330_fault_engine_asymmetry_25.json"
        )
        shield_path = ROOT / "config" / "neural_pid_shield_v1.json"

        with tempfile.TemporaryDirectory() as output_dir:
            summary = build_advisory(
                model_path=model_path,
                scenario_path=scenario_path,
                out_dir=Path(output_dir),
                run_id="delivery-test",
                shield_config_path=shield_path,
            )

        self.assertEqual(summary["scenario_count"], 1)
        self.assertFalse(summary["applied_to_controller"])
        self.assertEqual(summary["shield_fallback_count"], 0)

    def test_pid_profiles_are_present(self) -> None:
        strict = (
            ROOT
            / "baselines"
            / "xppython_udp_uuee06r_ils_strict_20260710"
            / "config"
            / "pid_ils_strict.json"
        )
        candidates = list(
            (ROOT / "config" / "pid_profiles" / "tuned_examples").glob("*_candidate.json")
        )

        self.assertTrue(strict.is_file())
        self.assertEqual(len(candidates), 4)
        json.loads(strict.read_text(encoding="utf-8"))
        for path in candidates:
            json.loads(path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
