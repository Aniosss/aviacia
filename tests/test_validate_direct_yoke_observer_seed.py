from __future__ import annotations

import unittest

from scripts.validate_direct_yoke_observer_seed import validate_observer_seed


def _measurement(negative_gain: float = 1.0, negative_delay: float = 0.9) -> dict:
    return {
        "observer_seed_design_ready": True,
        "branches": {
            "negative": {
                "local_pitch_rate_gain_deg_s_per_yoke_ratio": negative_gain,
                "observed_pitch_delay_s": negative_delay,
            },
            "positive": {
                "local_pitch_rate_gain_deg_s_per_yoke_ratio": 0.9,
                "observed_pitch_delay_s": 0.4,
            },
        },
    }


class DirectYokeObserverSeedValidationTests(unittest.TestCase):
    def setUp(self) -> None:
        self.seed = _measurement()

    def test_passes_independent_consistent_measurement_without_pid_permission(self) -> None:
        result = validate_observer_seed(self.seed, _measurement(1.1, 1.0))
        self.assertTrue(result["observer_seed_validation_passed"])
        self.assertFalse(result["causal_fit_allowed"])
        self.assertFalse(result["pid_retune_allowed"])
        self.assertFalse(result["k_label_allowed"])

    def test_rejects_gain_or_delay_outside_fixed_tolerance(self) -> None:
        result = validate_observer_seed(self.seed, _measurement(1.4, 1.3))
        self.assertFalse(result["observer_seed_validation_passed"])
        self.assertIn("negative_gain_outside_tolerance", result["rejection_reasons"])
        self.assertIn("negative_delay_outside_tolerance", result["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
