from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector
from xp_pid_bridge.stable_controller_library import admit_candidate, deterministic_random_candidates, write_library


def safe_metrics() -> dict[str, float]:
    return {
        "objective_loss": 4.0,
        "pitch_rate_p95": 0.1,
        "roll_rate_p95": 0.1,
        "throttle_rate_p95": 0.01,
        "speedbrake_rate_p95": 0.01,
        "pitch_saturation_ratio": 0.0,
        "roll_saturation_ratio": 0.0,
        "throttle_saturation_ratio": 0.0,
        "min_authority_margin": 0.4,
    }


class StableControllerLibraryTests(unittest.TestCase):
    def test_random_candidates_are_reproducible_and_bounded(self) -> None:
        first = [item.as_dict() for item in deterministic_random_candidates(seed=7, count=4)]
        second = [item.as_dict() for item in deterministic_random_candidates(seed=7, count=4)]
        self.assertEqual(first, second)
        self.assertEqual(first[0], AdaptiveGainVector.identity().as_dict())

    def test_admission_rejects_rough_saturated_or_incomplete_evidence(self) -> None:
        admitted = admit_candidate("good", AdaptiveGainVector.identity(), safe_metrics())
        self.assertTrue(admitted.admitted)
        bad = safe_metrics()
        bad["roll_rate_p95"] = 1.0
        bad["min_authority_margin"] = 0.0
        rejected = admit_candidate("bad", AdaptiveGainVector.identity(), bad)
        self.assertFalse(rejected.admitted)
        self.assertIn("limit_exceeded:roll_rate_p95", rejected.rejection_reasons)
        self.assertIn("authority_margin_low", rejected.rejection_reasons)
        incomplete = admit_candidate("incomplete", AdaptiveGainVector.identity(), {})
        self.assertFalse(incomplete.admitted)
        self.assertTrue(any(reason.startswith("missing_or_nonfinite") for reason in incomplete.rejection_reasons))

    def test_library_persists_admission_without_live_switching(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            payload = write_library(
                Path(temporary) / "library.json",
                [admit_candidate("good", AdaptiveGainVector.identity(), safe_metrics())],
                seed=9,
            )
            self.assertEqual(payload["admitted_count"], 1)
            self.assertFalse(payload["live_switching_allowed"])
            stored = json.loads((Path(temporary) / "library.json").read_text(encoding="utf-8"))
            self.assertEqual(stored["target_vector"], list(AdaptiveGainVector.identity().as_dict()))


if __name__ == "__main__":
    unittest.main()
