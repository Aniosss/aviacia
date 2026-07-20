from __future__ import annotations

import unittest

from scripts.select_shared_pid_profile import select_shared_profile


def candidate(profile: str, accepted: int, required: int, loss: float) -> dict[str, object]:
    return {
        "profile": profile,
        "unsafe_reason": None if accepted >= required else "vertical_oscillation",
        "replica_summary": {
            "accepted": accepted,
            "required_accepted": required,
            "median_objective_loss": loss,
        },
    }


class SharedPidProfileSelectionTests(unittest.TestCase):
    def test_selects_one_profile_only_when_it_passes_all_training_cases(self) -> None:
        result = select_shared_profile(
            [
                {"scenario": {"name": "calm"}, "candidate_results": [candidate("a", 1, 1, 4.0), candidate("b", 1, 1, 2.0)]},
                {"scenario": {"name": "headwind"}, "candidate_results": [candidate("a", 1, 1, 6.0), candidate("b", 0, 1, 1.0)]},
            ]
        )

        self.assertTrue(result["per_scenario_pid_forbidden"])
        self.assertTrue(result["selection_allowed"])
        self.assertEqual(result["shared_winner"], "a")

    def test_refuses_to_combine_different_scenario_winners(self) -> None:
        result = select_shared_profile(
            [
                {"scenario": {"name": "calm"}, "candidate_results": [candidate("a", 1, 1, 1.0), candidate("b", 0, 1, 2.0)]},
                {"scenario": {"name": "crosswind"}, "candidate_results": [candidate("a", 0, 1, 3.0), candidate("b", 1, 1, 1.0)]},
            ]
        )

        self.assertFalse(result["selection_allowed"])
        self.assertIsNone(result["shared_winner"])
        self.assertEqual(result["reason"], "no_single_profile_passed_every_required_scenario")

    def test_rejects_missing_required_training_case(self) -> None:
        with self.assertRaisesRegex(ValueError, "absent"):
            select_shared_profile(
                [{"scenario": {"name": "calm"}, "candidate_results": [candidate("a", 1, 1, 1.0)]}],
                required_scenarios=["calm", "headwind"],
            )

    def test_rejects_screening_only_candidate_as_shared_winner(self) -> None:
        screening_only = candidate("a", 1, 1, 1.0)
        screening_only["screening_only"] = True
        result = select_shared_profile(
            [
                {"scenario": {"name": "calm"}, "candidate_results": [screening_only]},
                {"scenario": {"name": "headwind"}, "candidate_results": [screening_only]},
            ]
        )

        self.assertFalse(result["selection_allowed"])
        self.assertIsNone(result["shared_winner"])


if __name__ == "__main__":
    unittest.main()
