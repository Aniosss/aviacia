from __future__ import annotations

import unittest

from scripts.fit_direct_yoke_pitch_rate_observer_seed import fit_pitch_rate_observer_seed


def _row(arm: str, input_ratio: float, q_delta: float, delay: float) -> dict:
    return {
        "arm": arm,
        "timing_trace_eligible": True,
        "response": {
            "pulse_yoke_ratio": input_ratio,
            "pitch_rate_delta_deg_s": q_delta,
            "pitch_response_delay_s": delay,
        },
    }


class DirectYokePitchRateObserverSeedTests(unittest.TestCase):
    def test_builds_signed_seed_without_authorizing_pid(self) -> None:
        review = {
            "kind": "direct_yoke_dynamic_response_design_review",
            "traces": [
                _row("negative", -0.04, -0.041, 0.8),
                _row("negative", -0.04, -0.039, 0.9),
                _row("zero", 0.0, -0.001, 0.0),
                _row("zero", 0.0, -0.001, 0.0),
                _row("positive", 0.04, 0.035, 0.4),
                _row("positive", 0.04, 0.037, 0.5),
            ],
        }
        seed = fit_pitch_rate_observer_seed(review)
        self.assertTrue(seed["observer_seed_design_ready"])
        self.assertGreater(seed["branches"]["negative"]["local_pitch_rate_gain_deg_s_per_yoke_ratio"], 0.0)
        self.assertGreater(seed["branches"]["positive"]["local_pitch_rate_gain_deg_s_per_yoke_ratio"], 0.0)
        self.assertFalse(seed["causal_fit_allowed"])
        self.assertFalse(seed["pid_retune_allowed"])

    def test_rejects_incomplete_signed_coverage(self) -> None:
        seed = fit_pitch_rate_observer_seed({"traces": [_row("negative", -0.04, -0.04, 0.8)]})
        self.assertFalse(seed["observer_seed_design_ready"])
        self.assertIn("insufficient_positive_replicas", seed["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
