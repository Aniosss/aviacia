"""Plan leakage-safe live collection for the immutable G006 five-group catalog.

This planner is intentionally separate from legacy Neural-PID planners.  It
only reads ``tz_five_group_v1`` and measured G006 labels, so legacy LOC/GS or
sensor-fault datasets cannot leak into the active collection queue.  It never
creates a label or chooses PID gains.
"""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "config" / "scenario_sets" / "tz_five_group_v1" / "manifest.json"
DEFAULT_CATALOG = ROOT / "config" / "scenario_sets" / "tz_five_group_v1" / "all.json"
DEFAULT_LABELS = ROOT / "datasets" / "g006_tz_five_group_v1" / "measured_labels.jsonl"

APPROACH_PID_GROUPS = frozenset({"engine", "stabilizer"})
SHIELD_ONLY_GROUPS = frozenset({"gear"})
ROLLOUT_SAFETY_GROUPS = frozenset({"nose_gear", "reverse"})


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows


def _scenario_name(row: dict[str, Any]) -> str:
    return str(row.get("scenario_name") or row.get("name") or "")


def _fault_groups(row: dict[str, Any]) -> tuple[str, ...]:
    values = row.get("fault_groups")
    if not isinstance(values, list):
        values = ((row.get("conditions") or {}).get("fault_groups"))
    if isinstance(values, list):
        return tuple(sorted(str(value) for value in values))
    enabled = ((row.get("faults") or {}).get("enabled")) or []
    derived: set[str] = set()
    for fault in enabled:
        name = str(fault)
        if name.startswith("gear_"):
            derived.add("gear")
        elif name.startswith("stabilizer_"):
            derived.add("stabilizer")
        elif name.startswith("engine_"):
            derived.add("engine")
        elif name.startswith("nose_gear_"):
            derived.add("nose_gear")
        elif name.startswith("reverse_"):
            derived.add("reverse")
        else:
            derived.add(name)
    return tuple(sorted(derived))


def _split(row: dict[str, Any]) -> str:
    return str(row.get("split") or row.get("dataset_split") or "")


def _supervision_role(row: dict[str, Any]) -> str:
    """Classify a catalog row before it enters a PID tuning queue."""
    groups = set(_fault_groups(row))
    scope = str(row.get("evaluation_scope") or "")
    expected = str(row.get("expected_controller_response") or "")
    if scope == "rollout" or groups & ROLLOUT_SAFETY_GROUPS:
        return "rollout_safety_only"
    if expected and expected != "track_to_threshold":
        return "shield_safety_only"
    if groups & SHIELD_ONLY_GROUPS:
        return "shield_safety_only"
    if not groups or groups & APPROACH_PID_GROUPS:
        return "pid_correction"
    return "shield_safety_only"


def _operation(row: dict[str, Any], split: str) -> str:
    if split == "test":
        return "holdout_only_no_optimization"
    role = _supervision_role(row)
    if role == "pid_correction":
        return "bounded_candidate_selection" if split == "train" else "frozen_library_validation"
    if role == "rollout_safety_only":
        return "rollout_safety_measurement" if split == "train" else "rollout_safety_validation"
    return "shield_safety_measurement" if split == "train" else "shield_safety_validation"


def _validate_scope(manifest: dict[str, Any], catalog: list[dict[str, Any]]) -> tuple[str, ...]:
    scope = manifest.get("scope") or {}
    groups = tuple(str(value) for value in scope.get("fault_groups") or [])
    if len(groups) != 5 or len(set(groups)) != len(groups):
        raise ValueError("G006 manifest must declare exactly five distinct fault groups")
    allowed = set(groups)
    for scenario in catalog:
        unexpected = set(_fault_groups(scenario)) - allowed
        if unexpected:
            name = _scenario_name(scenario) or "<unnamed>"
            raise ValueError(f"Out-of-scope fault groups in {name}: {sorted(unexpected)}")
    return groups


def _coverage(groups: tuple[str, ...], rows: list[dict[str, Any]]) -> dict[str, int]:
    counts = Counter(group for row in rows for group in _fault_groups(row))
    return {group: int(counts[group]) for group in groups}


def _queue_sort_key(scenario: dict[str, Any], counts: dict[str, int]) -> tuple[Any, ...]:
    groups = _fault_groups(scenario)
    least_covered = min((counts[group] for group in groups), default=max(counts.values(), default=0) + 1)
    return (
        least_covered,
        float(scenario.get("fault_severity") or 0.0),
        _scenario_name(scenario),
    )


def plan_collection(
    manifest: dict[str, Any],
    catalog: list[dict[str, Any]],
    labels: list[dict[str, Any]],
    *,
    target_labels: int | None = None,
    batch_size: int = 5,
) -> dict[str, Any]:
    """Return a deterministic collection plan without mutating dataset state."""
    groups = _validate_scope(manifest, catalog)
    catalog_by_name = {_scenario_name(row): row for row in catalog}
    if "" in catalog_by_name or len(catalog_by_name) != len(catalog):
        raise ValueError("Scenario catalog names must be non-empty and unique")

    labeled_names = {_scenario_name(row) for row in labels}
    unknown_labels = sorted(name for name in labeled_names if name and name not in catalog_by_name)
    if unknown_labels:
        raise ValueError(f"Measured labels outside immutable G006 catalog: {unknown_labels}")
    label_scope_errors = [
        _scenario_name(row)
        for row in labels
        if set(_fault_groups(row)) - set(groups)
    ]
    if label_scope_errors:
        raise ValueError(f"Measured labels contain out-of-scope faults: {label_scope_errors}")

    target = int(
        target_labels
        or manifest.get("target_measured_outcomes")
        or manifest.get("target_measured_labels")
        or len(catalog)
    )
    if target <= 0:
        raise ValueError("target_labels must be positive")
    counts = _coverage(groups, labels)
    unlabeled = [row for row in catalog if _scenario_name(row) not in labeled_names]
    train = sorted((row for row in unlabeled if _split(row) == "train"), key=lambda row: _queue_sort_key(row, counts))
    validation = sorted((row for row in unlabeled if _split(row) == "validation"), key=lambda row: _queue_sort_key(row, counts))
    test = sorted((row for row in unlabeled if _split(row) == "test"), key=lambda row: _queue_sort_key(row, counts))

    def entry(scenario: dict[str, Any], operation: str) -> dict[str, Any]:
        return {
            "scenario_name": _scenario_name(scenario),
            "random_seed": scenario.get("random_seed"),
            "split": _split(scenario),
            "fault_groups": list(_fault_groups(scenario)),
            "fault_severity": scenario.get("fault_severity"),
            "evaluation_scope": scenario.get("evaluation_scope"),
            "supervision_role": _supervision_role(scenario),
            "operation": operation,
        }

    # First fill the least represented in-scope groups round-robin; nominal
    # scenarios are only considered after every group has a representative.
    # This avoids a filename-order bias such as five gear cases before the
    # first stabilizer or engine observation.
    prioritized_train: list[dict[str, Any]] = []
    scheduled_names: set[str] = set()
    for group in sorted(groups, key=lambda name: (counts[name], groups.index(name))):
        candidates = [row for row in train if group in _fault_groups(row)]
        if candidates:
            selected = min(candidates, key=lambda row: _queue_sort_key(row, counts))
            prioritized_train.append(selected)
            scheduled_names.add(_scenario_name(selected))
    prioritized_train.extend(
        row
        for row in sorted(train, key=lambda row: (not bool(_fault_groups(row)), _queue_sort_key(row, counts)))
        if _scenario_name(row) not in scheduled_names
    )
    pid_train_candidates = [row for row in prioritized_train if _supervision_role(row) == "pid_correction"]
    pid_train: list[dict[str, Any]] = []
    scheduled_pid_names: set[str] = set()
    for group in ("stabilizer", "engine"):
        candidates = [row for row in pid_train_candidates if group in _fault_groups(row)]
        if candidates:
            selected = min(candidates, key=lambda row: _queue_sort_key(row, counts))
            pid_train.append(selected)
            scheduled_pid_names.add(_scenario_name(selected))
    nominal_candidates = [row for row in pid_train_candidates if not _fault_groups(row)]
    if nominal_candidates:
        selected = min(nominal_candidates, key=lambda row: _queue_sort_key(row, counts))
        pid_train.append(selected)
        scheduled_pid_names.add(_scenario_name(selected))
    pid_train.extend(
        row for row in pid_train_candidates if _scenario_name(row) not in scheduled_pid_names
    )
    safety_train = [row for row in prioritized_train if _supervision_role(row) != "pid_correction"]
    pid_validation = [row for row in validation if _supervision_role(row) == "pid_correction"]
    safety_validation = [row for row in validation if _supervision_role(row) != "pid_correction"]
    return {
        "schema_version": 1,
        "kind": "g006_five_group_live_collection_plan",
        "manifest_name": manifest.get("name"),
        "target_measured_outcomes": target,
        "target_labels": target,
        "measured_outcome_count": len(labels),
        "measured_label_count": len(labels),
        "remaining_to_target": max(0, target - len(labels)),
        "scope": {
            "fault_groups": list(groups),
            "excluded": (manifest.get("scope") or {}).get("excluded") or [],
            "ils_role": (manifest.get("scope") or {}).get("ils_role"),
        },
        "measured_labels_by_fault_group": counts,
        "unlabeled_by_split": {"train": len(train), "validation": len(validation), "test": len(test)},
        "next_train_batch": [entry(row, _operation(row, "train")) for row in prioritized_train[:max(0, batch_size)]],
        "next_validation_batch": [entry(row, _operation(row, "validation")) for row in validation[:max(0, batch_size)]],
        "next_train_pid_batch": [entry(row, _operation(row, "train")) for row in pid_train[:max(0, batch_size)]],
        "next_train_safety_batch": [entry(row, _operation(row, "train")) for row in safety_train[:max(0, batch_size)]],
        "next_validation_pid_batch": [entry(row, _operation(row, "validation")) for row in pid_validation[:max(0, batch_size)]],
        "next_validation_safety_batch": [entry(row, _operation(row, "validation")) for row in safety_validation[:max(0, batch_size)]],
        "held_out_test_queue": [entry(row, _operation(row, "test")) for row in test],
        "invariants": [
            "Only scenarios from the selected immutable five-group catalog are planned.",
            "Only nominal, engine, and stabilizer approach rows may use bounded PID candidate selection.",
            "Gear rows measure shield behavior; nose-gear and reverse rows measure rollout safety and never tune approach PID gains.",
            "Validation PID rows validate the frozen candidate library and do not expand it.",
            "Test scenarios stay out of optimization and supervised training until final unseen evaluation.",
            "A queue entry is not a measured label; labels require live strict-TZ acceptance and provenance.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--catalog", type=Path, default=DEFAULT_CATALOG)
    parser.add_argument("--labels", type=Path, default=DEFAULT_LABELS)
    parser.add_argument("--target-labels", type=int, default=None)
    parser.add_argument("--batch-size", type=int, default=5)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = plan_collection(
        _read_json(args.manifest),
        _read_json(args.catalog),
        _read_jsonl(args.labels),
        target_labels=args.target_labels,
        batch_size=args.batch_size,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
