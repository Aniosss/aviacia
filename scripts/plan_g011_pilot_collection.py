"""Plan the immutable three-group, 40-run pilot collection without leakage.

The planner is deliberately read-only: it schedules existing scenario rows but
never writes a label or selects a PID correction.  Positive labels are emitted
later only by the strict-replica measurement path.
"""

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


PILOT_GROUPS = ("gear", "stabilizer", "engine")
SEVERITY_ORDER = {"low": 0, "medium": 1, "high": 2}
DEFAULT_ROOT = ROOT / "config" / "scenario_sets" / "tz_three_group_pilot40_v4_bounded_holdout"
DEFAULT_MANIFEST = DEFAULT_ROOT / "manifest.json"
DEFAULT_CATALOG = DEFAULT_ROOT / "all.json"
DEFAULT_LABELS = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "measured_labels.jsonl"
DEFAULT_SAFETY_OUTCOMES = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "safety_outcomes.jsonl"


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _name(row: dict[str, Any]) -> str:
    return str(row.get("scenario_name") or row.get("name") or "")


def _split(row: dict[str, Any]) -> str:
    return str(row.get("dataset_split") or row.get("split") or "")


def _fault_group(row: dict[str, Any]) -> str | None:
    explicit = row.get("fault_category")
    if explicit in PILOT_GROUPS:
        return str(explicit)
    enabled = ((row.get("faults") or {}).get("enabled")) or row.get("fault_groups") or []
    for fault in enabled:
        name = str(fault)
        if name.startswith("gear_"):
            return "gear"
        if name.startswith("stabilizer_"):
            return "stabilizer"
        if name.startswith("engine_"):
            return "engine"
    return None


def _supervision_role(row: dict[str, Any]) -> str:
    return str(row.get("supervision_role") or "")


def _non_admission_name(row: dict[str, Any]) -> str:
    return str(row.get("scenario_name") or (row.get("scenario") or {}).get("name") or "")


def plan_collection(
    manifest: dict[str, Any],
    catalog: list[dict[str, Any]],
    labels: list[dict[str, Any]],
    safety_outcomes: list[dict[str, Any]] | None = None,
    non_admissions: list[dict[str, Any]] | None = None,
    coverage_outcomes: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    scope = tuple((manifest.get("scope") or {}).get("fault_groups") or [])
    if scope != PILOT_GROUPS:
        raise ValueError(f"pilot manifest must declare exactly {list(PILOT_GROUPS)}")
    if int(manifest.get("target_measured_labels") or 0) != 40:
        raise ValueError("pilot manifest must target exactly 40 measured labels")

    by_name = {_name(row): row for row in catalog}
    if "" in by_name or len(by_name) != len(catalog):
        raise ValueError("catalog scenario names must be non-empty and unique")
    for row in catalog:
        group = _fault_group(row)
        if group not in PILOT_GROUPS:
            raise ValueError(f"pilot scenario {_name(row) or '<unnamed>'} has out-of-scope fault group")
        if _supervision_role(row) not in {"pid_correction", "shield_safety_only"}:
            raise ValueError(f"pilot scenario {_name(row) or '<unnamed>'} has an invalid supervision role")
        if str(manifest.get("scenario_envelope") or "").startswith("flight_validated_capture"):
            problems = flight_envelope_violations(row)
            if problems:
                raise ValueError("; ".join(problems))
    if any(_split(row) not in {"train", "validation", "test"} for row in catalog):
        raise ValueError("pilot catalog contains an invalid split")
    safety_outcomes = safety_outcomes or []
    non_admissions = non_admissions or []
    coverage_outcomes = coverage_outcomes or []
    pid_labeled = {_name(row) for row in labels}
    safety_labeled = {_name(row) for row in safety_outcomes}
    coverage_labeled = {_name(row) for row in coverage_outcomes}
    non_admitted = {_non_admission_name(row) for row in non_admissions}
    if "" in non_admitted:
        raise ValueError("non-admission evidence must include a scenario name")
    replacement_map = ((manifest.get("lineage") or {}).get("non_admission_replacement_map") or {})
    if not isinstance(replacement_map, dict):
        raise ValueError("non-admission replacement map must be an object")
    archived_non_admitted = {
        name: str(replacement_map[name])
        for name in non_admitted
        if name not in by_name and name in replacement_map and str(replacement_map[name]) in by_name
    }
    unresolved_non_admitted = non_admitted - set(archived_non_admitted)
    if any(name not in by_name for name in pid_labeled | safety_labeled | coverage_labeled | unresolved_non_admitted):
        raise ValueError("measured outcomes contain a scenario outside the immutable pilot catalog")
    if pid_labeled & safety_labeled or pid_labeled & coverage_labeled or safety_labeled & coverage_labeled:
        raise ValueError("a scenario cannot be both a PID label and another measured outcome type")
    if unresolved_non_admitted & (pid_labeled | safety_labeled | coverage_labeled):
        raise ValueError("a non-admission scenario cannot also be a measured outcome")
    for row in safety_outcomes:
        source = by_name[_name(row)]
        if _supervision_role(source) != "shield_safety_only":
            raise ValueError("safety outcome does not match a shield_safety_only scenario")
        enabled = ((source.get("faults") or {}).get("enabled")) or []
        if "gear_misconfig" in enabled and source.get("gear_down") is not False:
            raise ValueError("gear safety outcome started with gear already down")
    for row in coverage_outcomes:
        source = by_name[_name(row)]
        if _supervision_role(source) != "pid_correction":
            raise ValueError("coverage outcome does not match a pid_correction scenario")
        if _split(source) not in {"validation", "test"}:
            raise ValueError("coverage outcome must come from a validation or test scenario")

    counts = Counter(_fault_group(row) for row in labels)
    safety_counts = Counter(_fault_group(by_name[_name(row)]) for row in safety_outcomes)
    coverage_counts = Counter(_fault_group(by_name[_name(row)]) for row in coverage_outcomes)
    measured = pid_labeled | safety_labeled | coverage_labeled
    pending = [row for row in catalog if _name(row) not in measured | unresolved_non_admitted]

    def entry(row: dict[str, Any], operation: str) -> dict[str, Any]:
        return {
            "scenario_name": _name(row),
            "random_seed": row.get("random_seed"),
            "split": _split(row),
            "fault_group": _fault_group(row),
            "severity": row.get("fault_severity_level"),
            "replica_index": row.get("replica_index"),
            "supervision_role": _supervision_role(row),
            "operation": operation,
        }

    train = [row for row in pending if _split(row) == "train"]
    train.sort(
        key=lambda row: (
            counts[_fault_group(row)],
            SEVERITY_ORDER.get(str(row.get("fault_severity_level")), len(SEVERITY_ORDER)),
            _name(row),
        )
    )
    validation = [row for row in pending if _split(row) == "validation"]
    test = [row for row in pending if _split(row) == "test"]
    return {
        "schema_version": 1,
        "kind": "g011_three_group_pilot_collection_plan",
        "manifest_name": manifest.get("name"),
        "target_labels": 40,
        "measured_label_count": len(labels),
        "measured_pid_label_count": len(labels),
        "measured_safety_outcome_count": len(safety_outcomes),
        "measured_coverage_outcome_count": len(coverage_outcomes),
        "measured_outcome_count": len(measured),
        "remaining_to_target": 40 - len(measured),
        "non_admitted_count": len(non_admitted),
        "archived_non_admission_count": len(archived_non_admitted),
        "replacement_required_count": max(0, 40 - len(measured) - len(pending)),
        "scope": {"fault_groups": list(PILOT_GROUPS), "excluded": (manifest.get("scope") or {}).get("excluded", [])},
        "measured_labels_by_fault_group": {group: counts[group] for group in PILOT_GROUPS},
        "measured_safety_outcomes_by_fault_group": {group: safety_counts[group] for group in PILOT_GROUPS},
        "measured_coverage_outcomes_by_fault_group": {group: coverage_counts[group] for group in PILOT_GROUPS},
        "next_train_queue": [
            entry(
                row,
                "strict_three_replica_candidate_selection"
                if _supervision_role(row) == "pid_correction"
                else "strict_three_replica_shield_safety_outcome",
            )
            for row in train
        ],
        "validation_queue": [entry(row, "frozen_library_validation_only") for row in validation],
        "held_out_test_queue": [entry(row, "holdout_only_no_optimization_or_training") for row in test],
        "exhausted_non_admissions": [
            {
                "scenario_name": name,
                "split": _split(by_name[name]),
                "fault_group": _fault_group(by_name[name]),
                "reason": str(next(row.get("reason") for row in non_admissions if _non_admission_name(row) == name)),
            }
            for name in sorted(unresolved_non_admitted)
        ],
        "archived_non_admissions": [
            {
                "scenario_name": name,
                "replacement_scenario_name": replacement,
                "reason": str(next(row.get("reason") for row in non_admissions if _non_admission_name(row) == name)),
            }
            for name, replacement in sorted(archived_non_admitted.items())
        ],
        "invariants": [
            "Calibration runs and safe-degrade outcomes are not positive tuning labels.",
            "Frozen validation/test coverage outcomes count toward pilot completeness but cannot create PID-K labels or change routing.",
            "Train cases use only bounded offline candidate selection with strict three-replica acceptance.",
            "Validation cases cannot expand the candidate library.",
            "Test cases stay out of optimization and supervised training until final unseen evaluation.",
            "The classical PID remains the live controller; any learned output is advisory and bounded.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--catalog", type=Path, default=DEFAULT_CATALOG)
    parser.add_argument("--labels", type=Path, default=DEFAULT_LABELS)
    parser.add_argument("--safety-outcomes", type=Path, default=DEFAULT_SAFETY_OUTCOMES)
    parser.add_argument("--coverage-outcomes", type=Path)
    parser.add_argument("--non-admissions", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = plan_collection(
        _read_json(args.manifest),
        _read_json(args.catalog),
        _read_jsonl(args.labels),
        _read_jsonl(args.safety_outcomes),
        _read_jsonl(args.non_admissions) if args.non_admissions else [],
        _read_jsonl(args.coverage_outcomes) if args.coverage_outcomes else [],
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
