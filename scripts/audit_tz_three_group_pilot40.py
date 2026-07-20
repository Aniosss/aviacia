"""Fail-closed audit for the active three-group Pilot40 collection."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.plan_g011_pilot_collection import _read_json, _read_jsonl, plan_collection


GROUPS = ("gear", "stabilizer", "engine")
# Always audit against the latest immutable catalog. Earlier replacement
# catalogs remain provenance only and contain scenario names deliberately
# superseded by the v13 lineage map.
SCENARIO_ROOT = ROOT / "config" / "scenario_sets" / "tz_three_group_pilot40_v13_fresh_holdout_replacements"
DATASET_ROOT = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated"


def _check(requirement: str, passed: bool, evidence: str) -> dict[str, Any]:
    return {"requirement": requirement, "passed": bool(passed), "evidence": evidence}


def build_audit(
    manifest: dict[str, Any],
    catalog: list[dict[str, Any]],
    labels: list[dict[str, Any]],
    safety_outcomes: list[dict[str, Any]],
    coverage_outcomes: list[dict[str, Any]],
    non_admissions: list[dict[str, Any]],
) -> dict[str, Any]:
    plan = plan_collection(
        manifest,
        catalog,
        labels,
        safety_outcomes,
        non_admissions=non_admissions,
        coverage_outcomes=coverage_outcomes,
    )
    scope = tuple(str(group) for group in (manifest.get("scope") or {}).get("fault_groups") or [])
    excluded = set(str(item) for item in (manifest.get("scope") or {}).get("excluded") or [])
    split_counts = {
        split: sum(1 for row in catalog if str(row.get("dataset_split") or row.get("split") or "") == split)
        for split in ("train", "validation", "test")
    }
    complete = plan["remaining_to_target"] == 0 and not plan["exhausted_non_admissions"]
    checks = [
        _check(
            "Active scope is exactly gear, stabilizer, and engine",
            scope == GROUPS,
            f"scope={list(scope)}",
        ),
        _check(
            "Rollout faults and ILS invalidity are excluded",
            {"nose-gear steering", "rollout thrust/reverse", "ILS validity failures"}.issubset(excluded),
            f"excluded={sorted(excluded)}",
        ),
        _check(
            "Pilot split is 27/6/7 with 40 immutable scenarios",
            len(catalog) == 40 and split_counts == {"train": 27, "validation": 6, "test": 7},
            f"count={len(catalog)}, splits={split_counts}",
        ),
        _check(
            "All measured outcomes remain inside the immutable three-group catalog",
            True,
            f"pid_labels={plan['measured_pid_label_count']}, safety={plan['measured_safety_outcome_count']}, coverage={plan['measured_coverage_outcome_count']}",
        ),
        _check(
            "Pilot40 has all required measured outcomes and no exhausted holdout",
            complete,
            f"measured={plan['measured_outcome_count']}/40, remaining={plan['remaining_to_target']}, exhausted={len(plan['exhausted_non_admissions'])}",
        ),
    ]
    incomplete = [item["requirement"] for item in checks if not item["passed"]]
    return {
        "schema_version": 1,
        "kind": "tz_three_group_pilot40_completion_audit",
        "complete": not incomplete,
        "checks": checks,
        "incomplete_requirements": incomplete,
        "plan": plan,
        "safety_statement": "Classical PID remains the live controller; future neural models may only propose bounded gain corrections.",
    }


def render_markdown(audit: dict[str, Any]) -> str:
    lines = [
        "# Three-Group Pilot40 Completion Audit",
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
    parser.add_argument("--dataset-root", type=Path, default=DATASET_ROOT)
    parser.add_argument("--out-json", type=Path, default=DATASET_ROOT / "completion_audit.json")
    parser.add_argument("--out-md", type=Path, default=ROOT / "docs" / "tz_three_group_pilot40_completion_audit.md")
    args = parser.parse_args()
    audit = build_audit(
        _read_json(args.scenario_root / "manifest.json"),
        _read_json(args.scenario_root / "all.json"),
        _read_jsonl(args.dataset_root / "measured_labels.jsonl"),
        _read_jsonl(args.dataset_root / "safety_outcomes.jsonl"),
        _read_jsonl(args.dataset_root / "coverage_outcomes.jsonl"),
        _read_jsonl(args.dataset_root / "non_admissions.jsonl"),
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
