from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.build_vertical_identifiability_status import build_vertical_identifiability_status


class VerticalIdentifiabilityStatusTests(unittest.TestCase):
    def test_rejects_current_diagnostic_evidence_without_explicit_approvals(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            limit_cycle = root / "limit.json"
            limit_cycle.write_text(json.dumps({"trigger": {"reason": "vertical_oscillation"}}), encoding="utf-8")
            inner_pitch = root / "inner.json"
            inner_pitch.write_text(json.dumps({"causal_fit_allowed": False, "pid_retune_allowed": False}), encoding="utf-8")
            response_model = root / "model.json"
            response_model.write_text(json.dumps({"purpose": "offline_observer_seed_only_not_a_controller_config"}), encoding="utf-8")

            result = build_vertical_identifiability_status(
                limit_cycle_json=limit_cycle,
                inner_pitch_json=inner_pitch,
                response_model_json=response_model,
                out_json=root / "status.json",
                out_md=root / "status.md",
            )

            self.assertFalse(result["ready_for_adaptive_vertical_gain"])
            self.assertFalse(result["approved_for_live_ab"])
            self.assertEqual(
                {blocker["name"] for blocker in result["blockers"]},
                {
                    "vertical_oscillation_resolved",
                    "replicated_stationary_inner_pitch_fit",
                    "closed_loop_vertical_response_model",
                },
            )
            self.assertIn("Fail-closed", (root / "status.md").read_text(encoding="utf-8"))

    def test_allows_only_explicitly_reviewed_multi_source_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            limit_cycle = root / "limit.json"
            limit_cycle.write_text(json.dumps({"vertical_oscillation_resolved": True}), encoding="utf-8")
            inner_pitch = root / "inner.json"
            inner_pitch.write_text(json.dumps({"replicated_stationary_model_fit_approved": True}), encoding="utf-8")
            response_model = root / "model.json"
            response_model.write_text(json.dumps({"adaptive_vertical_gain_model_approved": True}), encoding="utf-8")

            result = build_vertical_identifiability_status(
                limit_cycle_json=limit_cycle,
                inner_pitch_json=inner_pitch,
                response_model_json=response_model,
                out_json=root / "status.json",
                out_md=root / "status.md",
            )

            self.assertTrue(result["ready_for_adaptive_vertical_gain"])
            self.assertTrue(result["approved_for_live_ab"])
            self.assertFalse(result["ready_for_neural_control"])
            self.assertEqual(result["blockers"], [])


if __name__ == "__main__":
    unittest.main()
