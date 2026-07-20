from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.aggregate_g011_staged_pid_search import aggregate_plan


def _accepted_row(profile: str = "bounded_k_01") -> dict:
    replicas = [
        {
            "quality": {"strict_tz_accepted": True},
            "reference_agreement": {"diagnosis": "reference_agreement_ok"},
        }
        for _ in range(3)
    ]
    return {
        "best_profile": profile,
        "best_quality_accepted": True,
        "candidate_results": [
            {
                "profile": profile,
                "replica_summary": {
                    "requested": 3,
                    "completed": 3,
                    "accepted": 3,
                    "required_accepted": 3,
                    "reference_agreement_failures": 0,
                },
                "replicas": replicas,
            }
        ],
    }


def _accepted_screen_row(profile: str, score: float) -> dict:
    return {
        "best_profile": profile,
        "best_score": score,
        "best_quality_accepted": True,
        "candidate_results": [
            {
                "profile": profile,
                "replica_summary": {
                    "requested": 1,
                    "completed": 1,
                    "accepted": 1,
                    "required_accepted": 1,
                    "reference_agreement_failures": 0,
                },
                "replicas": [
                    {
                        "quality": {"strict_tz_accepted": True},
                        "reference_agreement": {"diagnosis": "reference_agreement_ok"},
                    }
                ],
            }
        ],
    }


class AggregateG011StagedPidSearchTests(unittest.TestCase):
    def test_accepts_one_shared_strict_winner_per_stage(self) -> None:
        with tempfile.TemporaryDirectory(dir=str(Path.cwd() / "runs")) as temp_dir:
            root = Path(temp_dir)
            first = root / "engine_left.json"
            second = root / "engine_right.json"
            first.write_text(json.dumps([_accepted_row()]), encoding="utf-8")
            second.write_text(json.dumps([_accepted_row()]), encoding="utf-8")
            plan = {
                "jobs": [
                    {"stage": "engine", "fault_group": "engine", "scenario_name": "left", "expected_profile_results": str(first)},
                    {"stage": "engine", "fault_group": "engine", "scenario_name": "right", "expected_profile_results": str(second)},
                ]
            }
            plan_path = root / "plan.json"
            plan_path.write_text(json.dumps(plan), encoding="utf-8")
            aggregate = aggregate_plan(plan_path)

        self.assertTrue(aggregate["admission_proposal_allowed"])
        self.assertEqual(aggregate["stage_results"][0]["shared_profile"], "bounded_k_01")

    def test_rejects_mixed_winners_and_missing_receipts(self) -> None:
        with tempfile.TemporaryDirectory(dir=str(Path.cwd() / "runs")) as temp_dir:
            root = Path(temp_dir)
            first = root / "first.json"
            first.write_text(json.dumps([_accepted_row("bounded_k_01")]), encoding="utf-8")
            plan = {
                "jobs": [
                    {"stage": "stabilizer", "fault_group": "stabilizer", "scenario_name": "first", "expected_profile_results": str(first)},
                    {"stage": "stabilizer", "fault_group": "stabilizer", "scenario_name": "second", "expected_profile_results": str(root / "missing.json")},
                ]
            }
            plan_path = root / "plan.json"
            plan_path.write_text(json.dumps(plan), encoding="utf-8")
            aggregate = aggregate_plan(plan_path)

        self.assertFalse(aggregate["admission_proposal_allowed"])
        self.assertIn("missing_profile_results", aggregate["stage_results"][0]["reasons"])

    def test_screening_plan_selects_common_candidate_without_promoting_it(self) -> None:
        with tempfile.TemporaryDirectory(dir=str(Path.cwd() / "runs")) as temp_dir:
            root = Path(temp_dir)
            jobs = []
            for scenario in ("left", "right"):
                for profile, score in (("candidate_a", 2.0), ("candidate_b", 1.0)):
                    path = root / f"{scenario}_{profile}.json"
                    path.write_text(json.dumps([_accepted_screen_row(profile, score)]), encoding="utf-8")
                    jobs.append(
                        {
                            "phase": "screening",
                            "stage": "engine",
                            "fault_group": "engine",
                            "scenario_name": scenario,
                            "candidate_profile": profile,
                            "expected_profile_results": str(path),
                        }
                    )
            plan_path = root / "plan.json"
            plan_path.write_text(json.dumps({"schema_version": 2, "jobs": jobs}), encoding="utf-8")
            aggregate = aggregate_plan(plan_path)

        self.assertTrue(aggregate["validation_proposal_allowed"])
        self.assertFalse(aggregate["admission_proposal_allowed"])
        self.assertEqual(aggregate["stage_results"][0]["shared_profile"], "candidate_b")
