"""Fail-closed shared-profile admission gate for staged PID-K search receipts.

The runner chooses a screen winner for each development state.  This script
does not tune, switch, or promote anything: it only verifies whether one
candidate was selected and strictly accepted in *every* state of a declared
fault-group pack.  A mixed set of winners is useful future scheduler evidence,
but it is not evidence for a compact static PID library.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _resolve(value: str | Path) -> Path:
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        return str(path.resolve())


def _strict_winner(row: dict[str, Any]) -> tuple[str | None, list[str]]:
    reasons: list[str] = []
    profile = row.get("best_profile")
    if not isinstance(profile, str) or not profile:
        return None, ["missing_best_profile"]
    if row.get("best_quality_accepted") is not True:
        reasons.append("best_quality_not_strict_accepted")
    candidates = row.get("candidate_results")
    if not isinstance(candidates, list):
        return profile, [*reasons, "missing_candidate_results"]
    matches = [candidate for candidate in candidates if isinstance(candidate, dict) and candidate.get("profile") == profile]
    if len(matches) != 1:
        return profile, [*reasons, "winner_candidate_not_unique"]
    candidate = matches[0]
    summary = candidate.get("replica_summary") if isinstance(candidate.get("replica_summary"), dict) else {}
    if int(summary.get("requested") or 0) != 3:
        reasons.append("replica_request_not_three")
    if int(summary.get("completed") or 0) != 3:
        reasons.append("replica_completion_not_three")
    if int(summary.get("accepted") or 0) != 3:
        reasons.append("replica_acceptance_not_three")
    if int(summary.get("required_accepted") or 0) != 3:
        reasons.append("replica_requirement_not_three")
    if int(summary.get("reference_agreement_failures") or 0) != 0:
        reasons.append("reference_agreement_failure")
    replicas = candidate.get("replicas")
    if not isinstance(replicas, list) or len(replicas) != 3:
        reasons.append("replica_receipts_missing")
    else:
        for replica in replicas:
            if not isinstance(replica, dict):
                reasons.append("invalid_replica_receipt")
                continue
            quality = replica.get("quality") if isinstance(replica.get("quality"), dict) else {}
            agreement = replica.get("reference_agreement") if isinstance(replica.get("reference_agreement"), dict) else {}
            if quality.get("strict_tz_accepted") is not True:
                reasons.append("replica_strict_tz_failed")
            if agreement.get("diagnosis") != "reference_agreement_ok":
                reasons.append("replica_reference_agreement_failed")
    return profile, sorted(set(reasons))


def _screened_candidate(
    row: dict[str, Any],
    expected_profile: str,
) -> tuple[float | None, list[str]]:
    """Check a one-replica screen without pretending it is validation evidence."""
    reasons: list[str] = []
    if row.get("best_profile") != expected_profile:
        reasons.append("screen_profile_not_selected")
    if row.get("best_quality_accepted") is not True:
        reasons.append("screen_quality_not_strict_accepted")
    candidates = row.get("candidate_results")
    if not isinstance(candidates, list):
        return None, [*reasons, "missing_candidate_results"]
    matches = [item for item in candidates if isinstance(item, dict) and item.get("profile") == expected_profile]
    if len(matches) != 1:
        return None, [*reasons, "screen_candidate_not_unique"]
    candidate = matches[0]
    summary = candidate.get("replica_summary") if isinstance(candidate.get("replica_summary"), dict) else {}
    for key in ("requested", "completed", "accepted", "required_accepted"):
        if int(summary.get(key) or 0) != 1:
            reasons.append(f"screen_{key}_not_one")
    if int(summary.get("reference_agreement_failures") or 0) != 0:
        reasons.append("screen_reference_agreement_failure")
    replicas = candidate.get("replicas")
    if not isinstance(replicas, list) or len(replicas) != 1:
        reasons.append("screen_replica_receipt_missing")
    else:
        replica = replicas[0]
        quality = replica.get("quality") if isinstance(replica, dict) and isinstance(replica.get("quality"), dict) else {}
        agreement = replica.get("reference_agreement") if isinstance(replica, dict) and isinstance(replica.get("reference_agreement"), dict) else {}
        if quality.get("strict_tz_accepted") is not True:
            reasons.append("screen_replica_strict_tz_failed")
        if agreement.get("diagnosis") != "reference_agreement_ok":
            reasons.append("screen_replica_reference_agreement_failed")
    score = row.get("best_score")
    numeric_score = float(score) if isinstance(score, (int, float)) and not isinstance(score, bool) and math.isfinite(float(score)) else None
    if numeric_score is None:
        reasons.append("screen_score_missing")
    return numeric_score, sorted(set(reasons))


def _aggregate_screening_plan(plan_path: Path, plan: dict[str, Any]) -> dict[str, Any]:
    grouped: dict[str, dict[str, list[dict[str, Any]]]] = defaultdict(lambda: defaultdict(list))
    stage_groups: dict[str, str] = {}
    for job in plan["jobs"]:
        if not isinstance(job, dict):
            raise ValueError("plan job must be an object")
        stage = job.get("stage")
        group = job.get("fault_group")
        scenario_name = job.get("scenario_name")
        candidate = job.get("candidate_profile")
        result_value = job.get("expected_profile_results")
        if not all(isinstance(value, str) and value for value in (stage, group, scenario_name, candidate, result_value)):
            raise ValueError("screening job is missing stage/fault/scenario/candidate/result path")
        stage_groups[stage] = group
        result_path = _resolve(result_value)
        receipt: dict[str, Any] = {
            "candidate_profile": candidate,
            "result_path": _relative(result_path),
            "result_exists": result_path.is_file(),
        }
        if result_path.is_file():
            rows = _read_json(result_path)
            if not isinstance(rows, list) or len(rows) != 1 or not isinstance(rows[0], dict):
                receipt["reasons"] = ["invalid_profile_results"]
            else:
                score, reasons = _screened_candidate(rows[0], candidate)
                receipt["score"] = score
                receipt["reasons"] = reasons
        else:
            receipt["reasons"] = ["missing_profile_results"]
        grouped[stage][scenario_name].append(receipt)

    stage_results: list[dict[str, Any]] = []
    for stage, states in grouped.items():
        state_receipts: list[dict[str, Any]] = []
        state_winners: set[str] = set()
        stage_reasons: list[str] = []
        for scenario_name, candidates in sorted(states.items()):
            eligible = [
                item for item in candidates
                if not item["reasons"] and isinstance(item.get("score"), float)
            ]
            winner = min(eligible, key=lambda item: (float(item["score"]), str(item["candidate_profile"]))) if eligible else None
            if winner is None:
                stage_reasons.append(f"no_accepted_screen_candidate:{scenario_name}")
            else:
                state_winners.add(str(winner["candidate_profile"]))
            state_receipts.append(
                {
                    "scenario_name": scenario_name,
                    "screen_winner": None if winner is None else winner["candidate_profile"],
                    "candidate_receipts": candidates,
                }
            )
        all_states_have_winner = all(item["screen_winner"] is not None for item in state_receipts)
        shared_profile = next(iter(state_winners)) if len(state_winners) == 1 and all_states_have_winner else None
        if len(state_winners) > 1:
            stage_reasons.append("mixed_state_screen_winners")
        stage_results.append(
            {
                "stage": stage,
                "fault_group": stage_groups[stage],
                "shared_profile": shared_profile,
                "state_count": len(state_receipts),
                "validation_proposal_allowed": bool(shared_profile and not stage_reasons),
                "admission_proposal_allowed": False,
                "reasons": sorted(set(stage_reasons)),
                "states": state_receipts,
            }
        )
    validation_ready = bool(stage_results) and all(item["validation_proposal_allowed"] for item in stage_results)
    return {
        "schema_version": 2,
        "kind": "g011_staged_pid_screening_aggregation",
        "plan": _relative(plan_path),
        "validation_proposal_allowed": validation_ready,
        "admission_proposal_allowed": False,
        "stage_results": stage_results,
        "safety_statement": "A screen winner is not promoted. It must still pass three fresh strict 1x replicas per state, immutable admission, and Pilot40 validation.",
    }


def aggregate_plan(plan_path: Path) -> dict[str, Any]:
    """Return a promotion-proposal verdict from completed staged-search jobs."""

    plan_path = plan_path.resolve()
    plan = _read_json(plan_path)
    if not isinstance(plan, dict) or not isinstance(plan.get("jobs"), list):
        raise ValueError("plan must contain jobs")
    if any(isinstance(job, dict) and job.get("phase") == "screening" for job in plan["jobs"]):
        return _aggregate_screening_plan(plan_path, plan)

    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for job in plan["jobs"]:
        if not isinstance(job, dict):
            raise ValueError("plan job must be an object")
        stage = job.get("stage")
        group = job.get("fault_group")
        scenario_name = job.get("scenario_name")
        result_value = job.get("expected_profile_results")
        if not all(isinstance(value, str) and value for value in (stage, group, scenario_name, result_value)):
            raise ValueError("plan job is missing stage/fault/scenario/result path")
        result_path = _resolve(result_value)
        receipt: dict[str, Any] = {
            "scenario_name": scenario_name,
            "result_path": _relative(result_path),
            "result_exists": result_path.is_file(),
        }
        if result_path.is_file():
            rows = _read_json(result_path)
            if not isinstance(rows, list) or len(rows) != 1 or not isinstance(rows[0], dict):
                receipt["reasons"] = ["invalid_profile_results"]
            else:
                winner, reasons = _strict_winner(rows[0])
                receipt["winner"] = winner
                receipt["reasons"] = reasons
        else:
            receipt["reasons"] = ["missing_profile_results"]
        grouped[str(stage)].append({"fault_group": group, **receipt})

    stage_results: list[dict[str, Any]] = []
    for stage, receipts in grouped.items():
        winners = {receipt.get("winner") for receipt in receipts if receipt.get("winner")}
        receipt_reasons = [reason for receipt in receipts for reason in receipt.get("reasons", [])]
        shared_profile = next(iter(winners)) if len(winners) == 1 else None
        admitted = bool(shared_profile and not receipt_reasons and len(winners) == 1)
        stage_results.append(
            {
                "stage": stage,
                "fault_group": receipts[0]["fault_group"],
                "shared_profile": shared_profile,
                "state_count": len(receipts),
                "admission_proposal_allowed": admitted,
                "reasons": sorted(set(receipt_reasons + ([] if len(winners) <= 1 else ["mixed_state_winners"]))),
                "receipts": receipts,
            }
        )

    overall = bool(stage_results) and all(item["admission_proposal_allowed"] for item in stage_results)
    return {
        "schema_version": 1,
        "kind": "g011_staged_pid_search_aggregation",
        "plan": _relative(plan_path),
        "admission_proposal_allowed": overall,
        "stage_results": stage_results,
        "safety_statement": "This is not a library promotion or a training label. Separate immutable admission and Pilot40 validation remain required.",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    plan_path = args.plan if args.plan.is_absolute() else ROOT / args.plan
    out_path = args.out if args.out.is_absolute() else ROOT / args.out
    aggregate = aggregate_plan(plan_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(aggregate, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(aggregate, ensure_ascii=False, indent=2))
    if not aggregate["admission_proposal_allowed"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
