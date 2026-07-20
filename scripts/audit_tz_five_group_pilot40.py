"""Fail-closed completion audit for the active five-group Pilot40 objective."""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.flight_envelope import violations as flight_envelope_violations
from xp_pid_bridge.profile_routing import load_routing_manifest, validate_routing_coverage


SCENARIO_ROOT = ROOT / "config" / "scenario_sets" / "tz_five_group_pilot40_v1"
ROUTING_PATH = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "profile_routing.json"
CANDIDATE_LIBRARY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "candidate_library.json"
STATUS_PATH = ROOT / "datasets" / "tz_five_group_pilot40_v1" / "status.json"
GOALS_PATH = ROOT / ".omx" / "ultragoal" / "goals.json"
GROUPS = ("gear", "stabilizer", "engine", "nose_gear", "reverse")
PID_LABEL_GROUPS = ("nominal", "stabilizer", "engine")
SHIELD_ONLY_GROUPS = ("gear",)
ROLLOUT_SAFETY_ONLY_GROUPS = ("nose_gear", "reverse")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _check(name: str, passed: bool, evidence: str) -> dict[str, Any]:
    return {"requirement": name, "passed": bool(passed), "evidence": evidence}


def _durable_scope_matches_pilot40(goals: dict[str, Any]) -> tuple[bool, str]:
    scope = goals.get("activeScopeCorrection")
    if not isinstance(scope, dict):
        return False, "activeScopeCorrection missing"
    groups = tuple(str(item) for item in (scope.get("faultGroups") or []))
    pid_labels = tuple(str(item) for item in (scope.get("pidLabelGroups") or []))
    shield_only = tuple(str(item) for item in (scope.get("shieldOnlyGroups") or []))
    rollout_only = tuple(str(item) for item in (scope.get("rolloutSafetyOnlyGroups") or []))
    excluded = {str(item) for item in (scope.get("excluded") or [])}
    passed = (
        groups == GROUPS
        and pid_labels == PID_LABEL_GROUPS
        and shield_only == SHIELD_ONLY_GROUPS
        and rollout_only == ROLLOUT_SAFETY_ONLY_GROUPS
        and "ILS/LOC/GS invalidity" in excluded
    )
    return (
        passed,
        "groups="
        f"{list(groups)}, pid_labels={list(pid_labels)}, shield_only={list(shield_only)}, "
        f"rollout_safety_only={list(rollout_only)}, ils_excluded={'ILS/LOC/GS invalidity' in excluded}",
    )


def build_audit(
    manifest: dict[str, Any],
    catalog: list[dict[str, Any]],
    routing_path: Path,
    candidate_library: dict[str, Any],
    status: dict[str, Any],
    goals: dict[str, Any] | None = None,
) -> dict[str, Any]:
    routing, contract = load_routing_manifest(routing_path, ROOT)
    if routing is None:
        routing = {}
    provisional = validate_routing_coverage(routing, contract, catalog, allow_pending_profile_routes=True)
    strict = validate_routing_coverage(routing, contract, catalog)
    scope = tuple(str(item) for item in ((manifest.get("scope") or {}).get("fault_groups") or []))
    excluded = set(str(item) for item in ((manifest.get("scope") or {}).get("excluded") or []))
    faults = [str(token) for row in catalog for token in ((row.get("faults") or {}).get("enabled") or [])]
    weather_violations = [
        issue
        for row in catalog
        for issue in flight_envelope_violations(row)
    ]
    split_counts = Counter(str(row.get("dataset_split") or "") for row in catalog)
    route_ids = {
        str(route_id)
        for item in provisional.get("coverage", [])
        for route_id in (item.get("route_ids") or [])
    }
    selected_hashes = {
        str(route.get("effective_sha256"))
        for route in contract.get("routes", [])
        if isinstance(route, dict) and route.get("id") in route_ids and route.get("effective_sha256")
    }
    profile_status = {
        str(route.get("id")): str(route.get("profile_status") or "legacy")
        for route in routing.get("routes", [])
        if isinstance(route, dict)
    }
    outcomes_by_group = status.get("outcomes_by_fault_group") if isinstance(status.get("outcomes_by_fault_group"), dict) else {}
    measured = int(status.get("measured_outcome_count") or 0)
    target = int(manifest.get("target_measured_outcomes") or 0)
    candidate_ids = {
        str(item.get("candidate_id"))
        for item in candidate_library.get("candidates", [])
        if isinstance(item, dict)
    }
    durable_goal_ok, durable_goal_evidence = _durable_scope_matches_pilot40(
        _read_json(GOALS_PATH) if goals is None else goals
    )

    checks = [
        _check(
            "Durable goal agrees with Pilot40 five-group control contract",
            durable_goal_ok,
            durable_goal_evidence,
        ),
        _check(
            "Five TZ groups only; ILS failure excluded",
            scope == GROUPS and "ILS validity failures" in excluded and not any("ils" in token.lower() for token in faults),
            f"scope={list(scope)}, ILS fault tokens={sum('ils' in token.lower() for token in faults)}",
        ),
        _check(
            "Pilot split is 27/6/7 with 40 immutable scenarios",
            len(catalog) == 40 and dict(split_counts) == {"train": 27, "validation": 6, "test": 7},
            f"count={len(catalog)}, splits={dict(split_counts)}",
        ),
        _check(
            "Weather envelope is within first-stage bounds",
            not weather_violations,
            f"violations={len(weather_violations)}",
        ),
        _check(
            "Compact 3-5 PID configurations cover every scenario",
            provisional["ok"] and 3 <= len(selected_hashes) <= 5,
            f"routing errors={len(provisional['errors'])}, unique_profiles={len(selected_hashes)}",
        ),
        _check(
            "No per-scenario PID routing",
            len(selected_hashes) < len(catalog) and len(selected_hashes) == 4,
            f"unique_profiles={len(selected_hashes)}, scenarios={len(catalog)}",
        ),
        _check(
            "Candidate PID library is complete and shield/rollout routes are excluded",
            candidate_ids == {"baseline", "engine_mild", "engine_severe", "stabilizer_all"}
            and candidate_library.get("selection_contract", {}).get("per_scenario_pid_forbidden") is True,
            f"candidate_ids={sorted(candidate_ids)}",
        ),
        _check(
            "Every selected airborne profile passed three strict 1x replicas",
            strict["ok"],
            f"pending_routes={[route_id for route_id, value in profile_status.items() if value not in {'frozen', 'coverage_validated', 'legacy'}]}",
        ),
        _check(
            "Pilot dataset contains 40 measured outcomes across five groups",
            measured >= target and all(int(outcomes_by_group.get(group) or 0) > 0 for group in GROUPS),
            f"measured={measured}/{target}, by_group={outcomes_by_group}",
        ),
    ]
    incomplete = [item["requirement"] for item in checks if not item["passed"]]
    return {
        "schema_version": 1,
        "kind": "tz_five_group_pilot40_completion_audit",
        "complete": not incomplete,
        "checks": checks,
        "incomplete_requirements": incomplete,
        "safety_statement": "Classical PID remains the live controller; future neural models may only propose bounded gain corrections.",
    }


def render_markdown(audit: dict[str, Any]) -> str:
    lines = [
        "# Five-Group Pilot40 Completion Audit",
        "",
        f"Complete: `{audit['complete']}`.",
        "",
        "| Requirement | Status | Evidence |",
        "| --- | --- | --- |",
    ]
    for item in audit["checks"]:
        lines.append(f"| {item['requirement']} | {'pass' if item['passed'] else 'pending'} | {item['evidence']} |")
    lines.extend(["", audit["safety_statement"], ""])
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario-root", type=Path, default=SCENARIO_ROOT)
    parser.add_argument("--routing-manifest", type=Path, default=ROUTING_PATH)
    parser.add_argument("--candidate-library", type=Path, default=CANDIDATE_LIBRARY)
    parser.add_argument("--status", type=Path, default=STATUS_PATH)
    parser.add_argument("--goals", type=Path, default=GOALS_PATH)
    parser.add_argument("--out-json", type=Path, default=ROOT / "datasets" / "tz_five_group_pilot40_v1" / "completion_audit.json")
    parser.add_argument("--out-md", type=Path, default=ROOT / "docs" / "tz_five_group_pilot40_completion_audit.md")
    args = parser.parse_args()
    audit = build_audit(
        _read_json(args.scenario_root / "manifest.json"),
        _read_json(args.scenario_root / "all.json"),
        args.routing_manifest,
        _read_json(args.candidate_library),
        _read_json(args.status),
        _read_json(args.goals),
    )
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_md.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(audit, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    args.out_md.write_text(render_markdown(audit) + "\n", encoding="utf-8")
    print(json.dumps(audit, ensure_ascii=False, indent=2))
    if not audit["complete"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
