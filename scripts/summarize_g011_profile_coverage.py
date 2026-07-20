"""Summarize strict G011 profile-coverage evidence without promoting a PID profile.

The coverage suite is diagnostic-only.  A passing one-replica screen is useful
evidence, but it is not equivalent to the required three-replica confirmation.
This script makes that distinction explicit and leaves library routing unchanged.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SUITE = ROOT / "config" / "scenario_sets" / "g011_profile_coverage_v1" / "suite.json"
DEFAULT_RUNS = ROOT / "runs"
DEFAULT_OUT = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "profile_coverage.current.json"
DEFAULT_REPORT = ROOT / "docs" / "g011_profile_coverage_status.md"


@dataclass(frozen=True)
class Attempt:
    run_dir: str
    scenario_name: str
    accepted: bool
    strict_tz_accepted: bool | None
    status: str
    reason: str | None
    score: float | None
    replicas_accepted: int | None
    replicas_required: int | None
    restored: bool | None
    reference_diagnosis: str | None
    shield_abort_count: int
    shield_abort_runtime_verified: bool


def _read_json(path: Path) -> Any | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    return value


def _as_single_result(value: Any) -> dict[str, Any] | None:
    if isinstance(value, dict):
        return value
    # Older sweep writers persisted a one-item list, while current writers
    # persist the same result object directly. Both represent one coverage row.
    if isinstance(value, list) and len(value) == 1 and isinstance(value[0], dict):
        return value[0]
    return None


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _refreshed_reanalysis_path(source: Path) -> Path:
    """Return the newest provenance-matched refreshed evaluator result.

    The raw live result remains immutable. A derivative may replace it for
    coverage reporting only when it records the exact source hash and has
    recomputed execution quality as well as reference agreement.
    """

    source_hash = _sha256(source)
    candidates = sorted(
        source.parent.glob("profile_results.reference_v*_refresh.json"),
        key=lambda path: path.stat().st_mtime,
        reverse=True,
    )
    for candidate_path in candidates:
        payload = _as_single_result(_read_json(candidate_path))
        if payload is None:
            continue
        reanalysis = payload.get("reference_reanalysis")
        if not isinstance(reanalysis, dict):
            continue
        if not bool(reanalysis.get("execution_evaluation_refreshed")):
            continue
        if reanalysis.get("source_profile_results_sha256") != source_hash:
            continue
        return candidate_path
    return source


def _selected_candidate(payload: dict[str, Any]) -> dict[str, Any]:
    best_profile = payload.get("best_profile")
    candidates = [
        candidate
        for candidate in payload.get("candidate_results") or []
        if isinstance(candidate, dict)
    ]
    for candidate in candidates:
        if isinstance(candidate, dict) and candidate.get("profile") == best_profile:
            return candidate
    # An early safety/collection failure has no selected winner, but its lone
    # candidate still contains the cause needed for a truthful coverage row.
    if len(candidates) == 1:
        return candidates[0]
    return {}


def _verified_gear_abort(candidate: dict[str, Any]) -> bool:
    """Require the measured gear interlock, not merely an abort-string match."""
    if candidate.get("unsafe_reason") != "controller_abort:gear_misconfig":
        return False
    if candidate.get("fault_activation_mode") != "pre_spawn_required_gear_misconfig":
        return False
    status = candidate.get("fault_runtime_status")
    runtime = status.get("runtime") if isinstance(status, dict) else None
    if not isinstance(runtime, dict):
        return False
    try:
        deploy_ratio = float(runtime.get("gear_deploy_ratio_max"))
    except (TypeError, ValueError):
        return False
    return (
        runtime.get("gear_down_command_blocked") is True
        and runtime.get("gear_handle_down") is False
        and deploy_ratio <= 0.1
    )


def _gear_abort_evidence(candidate: dict[str, Any]) -> tuple[int, bool]:
    replicas = candidate.get("replicas")
    observations = replicas if isinstance(replicas, list) and replicas else [candidate]
    verified = [_verified_gear_abort(item) for item in observations if isinstance(item, dict)]
    return sum(verified), bool(verified) and all(verified)


def _attempt_from_run(run_dir: Path) -> Attempt | None:
    source_path = run_dir / "sweep" / "profile_results.json"
    if not source_path.is_file():
        return None
    payload = _as_single_result(_read_json(_refreshed_reanalysis_path(source_path)))
    if payload is None:
        return None
    scenario = payload.get("scenario")
    if not isinstance(scenario, dict) or not isinstance(scenario.get("name"), str):
        return None
    candidate = _selected_candidate(payload)
    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    replicas = quality.get("replica_summary") if isinstance(quality.get("replica_summary"), dict) else {}
    accepted = bool(payload.get("best_quality_accepted"))
    strict_tz_accepted = quality.get("strict_tz_accepted")
    strict_tz_accepted = bool(strict_tz_accepted) if strict_tz_accepted is not None else None
    accepted_replicas = replicas.get("accepted")
    required_replicas = replicas.get("required_accepted")
    try:
        accepted_replicas = int(accepted_replicas) if accepted_replicas is not None else None
        required_replicas = int(required_replicas) if required_replicas is not None else None
    except (TypeError, ValueError):
        accepted_replicas = required_replicas = None

    contract = _as_single_result(_read_json(run_dir / "strict_sweep_contract.json")) or {}
    restore = contract.get("runtime_restore")
    restored = bool(restore.get("ok")) if isinstance(restore, dict) else None
    reason = candidate.get("unsafe_reason") if isinstance(candidate.get("unsafe_reason"), str) else None
    reference = candidate.get("reference_agreement")
    reference_diagnosis = reference.get("diagnosis") if isinstance(reference, dict) else None
    if reference_diagnosis is None:
        diagnosis = candidate.get("reference_diagnosis")
        reference_diagnosis = diagnosis.get("diagnosis") if isinstance(diagnosis, dict) else None
    if not accepted and reason is None:
        if reference_diagnosis and reference_diagnosis != "reference_agreement_ok":
            reason = f"reference_agreement_not_ok:{reference_diagnosis}"
        else:
            reason = str(payload.get("label_quality") or "rejected")
    score = payload.get("best_score")
    score = float(score) if isinstance(score, (int, float)) else None
    if not accepted:
        status = "rejected"
    elif accepted_replicas is not None and required_replicas is not None and accepted_replicas >= max(3, required_replicas):
        status = "confirmed_3x"
    else:
        status = "screen_passed"
    if restored is False:
        status = "invalid_runtime_restore"
    shield_abort_count, shield_abort_runtime_verified = _gear_abort_evidence(candidate)
    return Attempt(
        run_dir=run_dir.name,
        scenario_name=scenario["name"],
        accepted=accepted,
        strict_tz_accepted=strict_tz_accepted,
        status=status,
        reason=reason,
        score=score,
        replicas_accepted=accepted_replicas,
        replicas_required=required_replicas,
        restored=restored,
        reference_diagnosis=reference_diagnosis,
        shield_abort_count=shield_abort_count,
        shield_abort_runtime_verified=shield_abort_runtime_verified,
    )


def scan_attempts(runs_root: Path) -> dict[str, list[Attempt]]:
    attempts: dict[str, list[Attempt]] = {}
    for run_dir in sorted(runs_root.glob("g011_coverage_*"), key=lambda item: item.stat().st_mtime):
        attempt = _attempt_from_run(run_dir)
        if attempt is not None:
            attempts.setdefault(attempt.scenario_name, []).append(attempt)
    return attempts


def _profile_coverage_summary(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Turn cell evidence into a leakage-safe next action for each profile."""
    grouped: dict[str, list[dict[str, Any]]] = {}
    for row in rows:
        profile = str(row.get("library_profile") or "gear_fail_closed_shield")
        grouped.setdefault(profile, []).append(row)

    summaries: list[dict[str, Any]] = []
    for profile, profile_rows in grouped.items():
        statuses = [str(row["status"]) for row in profile_rows]
        is_shield = all(row.get("fault_category") == "gear_misconfig" for row in profile_rows)
        confirmed_status = "shield_confirmed_3x" if is_shield else "confirmed_3x"
        if any(status in {"rejected", "invalid_runtime_restore"} for status in statuses):
            next_action = "training_repair_required_no_validation_retest"
        elif any(status in {"missing", "screen_passed", "shield_screen_passed"} for status in statuses):
            next_action = "coverage_confirmation_required"
        elif all(status == confirmed_status for status in statuses):
            next_action = "coverage_complete_pending_library_promotion_review"
        else:
            next_action = "coverage_evidence_incomplete"
        summaries.append(
            {
                "profile": profile,
                "fault_category": profile_rows[0].get("fault_category"),
                "is_shield_policy": is_shield,
                "cell_count": len(profile_rows),
                "status_counts": {status: statuses.count(status) for status in sorted(set(statuses))},
                "next_action": next_action,
                "validation_outcomes_cannot_modify_pid": True,
            }
        )
    return summaries


def summarize(suite: list[dict[str, Any]], attempts: dict[str, list[Attempt]]) -> dict[str, Any]:
    rows: list[dict[str, Any]] = []
    counts: dict[str, int] = {
        "missing": 0,
        "screen_passed": 0,
        "confirmed_3x": 0,
        "shield_screen_passed": 0,
        "shield_confirmed_3x": 0,
        "rejected": 0,
        "invalid_runtime_restore": 0,
    }
    for row in suite:
        name = str(row["name"])
        cell_attempts = attempts.get(name, [])
        latest = cell_attempts[-1] if cell_attempts else None
        is_gear_shield = row.get("fault_category") == "gear_misconfig"
        status = latest.status if latest else "missing"
        if latest is not None and is_gear_shield and latest.restored is not False:
            if latest.shield_abort_runtime_verified and latest.shield_abort_count >= 3:
                status = "shield_confirmed_3x"
            elif latest.shield_abort_runtime_verified and latest.shield_abort_count >= 1:
                status = "shield_screen_passed"
            else:
                status = "rejected"
        counts[status] = counts.get(status, 0) + 1
        rows.append({
            "name": name,
            "library_profile": row.get("library_profile"),
            "fault_category": row.get("fault_category"),
            "fault_variant": row.get("fault_variant"),
            "coverage_condition": row.get("coverage_condition"),
            "status": status,
            "attempt_count": len(cell_attempts),
            "latest_attempt": None if latest is None else {
                "run_dir": latest.run_dir,
                "accepted": latest.accepted,
                "strict_tz_accepted": latest.strict_tz_accepted,
                "reason": latest.reason,
                "score": latest.score,
                "replicas_accepted": latest.replicas_accepted,
                "replicas_required": latest.replicas_required,
                "runtime_restored": latest.restored,
                "reference_diagnosis": latest.reference_diagnosis,
                "shield_abort_count": latest.shield_abort_count,
                "shield_abort_runtime_verified": latest.shield_abort_runtime_verified,
            },
        })
    return {
        "schema_version": 1,
        "kind": "g011_profile_coverage_status",
        "coverage_is_complete": (
            counts.get("confirmed_3x", 0) + counts.get("shield_confirmed_3x", 0) == len(rows)
        ),
        "counts": counts,
        "rows": rows,
        "profile_summaries": _profile_coverage_summary(rows),
        "invariants": [
            "Coverage evidence cannot create a PID label or modify profile routing.",
            "A one-replica screen_passed cell is not a three-replica coverage confirmation.",
            "A missing or rejected PID cell leaves the profile frozen_pending_coverage_validation.",
            "A gear shield cell is confirmed only after three measured fail-closed aborts with the physical interlock verified.",
        ],
    }


def render_markdown(summary: dict[str, Any]) -> str:
    counts = summary["counts"]
    lines = [
        "# G011 Profile Coverage Status",
        "",
        "Coverage is diagnostic-only. A screen pass does not promote a PID profile or create a training label.",
        "",
        f"- Complete (every cell confirmed at 3x): `{summary['coverage_is_complete']}`",
        f"- PID cells: confirmed `{counts.get('confirmed_3x', 0)}`, screen-passed `{counts.get('screen_passed', 0)}`. Shield cells: confirmed `{counts.get('shield_confirmed_3x', 0)}`, screen-passed `{counts.get('shield_screen_passed', 0)}`. Rejected `{counts.get('rejected', 0)}`, missing `{counts.get('missing', 0)}`, invalid runtime restore `{counts.get('invalid_runtime_restore', 0)}`.",
        "",
        "| Profile | Variant | Condition | Status | Strict TZ | Attempts | Latest reason |",
        "| --- | --- | --- | --- | --- | ---: | --- |",
    ]
    for row in summary["rows"]:
        latest = row["latest_attempt"] or {}
        reason = latest.get("reason") or "-"
        lines.append(
            f"| {row.get('library_profile') or 'shield'} | {row['fault_variant']} | {row['coverage_condition']} | "
            f"{row['status']} | {latest.get('strict_tz_accepted', '-')} | {row['attempt_count']} | {reason} |"
        )
    lines.extend(["", "## Next Safe Actions", ""])
    for profile in summary["profile_summaries"]:
        lines.append(
            f"- `{profile['profile']}`: `{profile['next_action']}` "
            f"({profile['status_counts']})."
        )
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, default=DEFAULT_SUITE)
    parser.add_argument("--runs", type=Path, default=DEFAULT_RUNS)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--report", type=Path, default=DEFAULT_REPORT)
    args = parser.parse_args()
    suite = json.loads(args.suite.read_text(encoding="utf-8"))
    if not isinstance(suite, list) or not all(isinstance(row, dict) for row in suite):
        raise SystemExit("coverage suite must be a JSON array of objects")
    summary = summarize(suite, scan_attempts(args.runs))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(render_markdown(summary), encoding="utf-8")
    print(json.dumps({"out": str(args.out), "report": str(args.report), "counts": summary["counts"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
