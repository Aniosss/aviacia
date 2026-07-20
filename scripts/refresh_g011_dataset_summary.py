"""Refresh the canonical aggregate for the immutable G011 pilot dataset.

The aggregate is derived from three append-only outcome files: PID labels,
safety outcomes, and frozen-profile coverage outcomes.  It is not a source of
labels and cannot make an unverified run admissible.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
# Direct execution (``python scripts/...py``) needs the repository root for
# the planner import, while tests already provide it.
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.plan_g011_pilot_collection import _read_json, _read_jsonl, plan_collection


DEFAULT_SCENARIO_ROOT = ROOT / "config" / "scenario_sets" / "tz_three_group_pilot40_v4_bounded_holdout"
DEFAULT_DATASET_ROOT = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated"
DEFAULT_COVERAGE_OUTCOMES = DEFAULT_DATASET_ROOT / "coverage_outcomes.jsonl"


def _names(rows: list[dict[str, Any]]) -> list[str]:
    names = [str(row.get("scenario_name") or row.get("name") or "") for row in rows]
    if any(not name for name in names):
        raise ValueError("measured dataset row is missing scenario_name")
    if len(set(names)) != len(names):
        raise ValueError("measured dataset has duplicate scenario_name values")
    return sorted(names)


def build_summary(
    manifest: dict[str, Any],
    catalog: list[dict[str, Any]],
    labels: list[dict[str, Any]],
    safety_outcomes: list[dict[str, Any]],
    coverage_outcomes: list[dict[str, Any]] | None = None,
    *,
    generated_at: str | None = None,
) -> dict[str, Any]:
    """Return a validated, derived aggregate without mutating measured rows."""

    coverage_outcomes = coverage_outcomes or []
    plan = plan_collection(manifest, catalog, labels, safety_outcomes, coverage_outcomes=coverage_outcomes)
    return {
        "schema_version": 2,
        "kind": "g011_dataset_aggregate",
        "updated_at": generated_at or datetime.now().astimezone().isoformat(),
        "source_of_truth": "measured_labels.jsonl + safety_outcomes.jsonl + coverage_outcomes.jsonl",
        "measured_label_count": plan["measured_label_count"],
        "measured_safety_outcome_count": plan["measured_safety_outcome_count"],
        "measured_coverage_outcome_count": plan["measured_coverage_outcome_count"],
        "measured_outcome_count": plan["measured_outcome_count"],
        "remaining_to_target": plan["remaining_to_target"],
        "scope": plan["scope"],
        "measured_labels_by_fault_group": plan["measured_labels_by_fault_group"],
        "measured_safety_outcomes_by_fault_group": plan["measured_safety_outcomes_by_fault_group"],
        "measured_coverage_outcomes_by_fault_group": plan["measured_coverage_outcomes_by_fault_group"],
        "label_scenarios": _names(labels),
        "safety_scenarios": _names(safety_outcomes),
        "coverage_scenarios": _names(coverage_outcomes),
        "notes": [
            "Positive PID labels require the independent strict three-replica gate.",
            "Gear shield outcomes count toward pilot coverage but are excluded from PID-K regression.",
            "Frozen validation/test coverage outcomes count toward pilot coverage but are excluded from PID-K regression and profile selection.",
            "This file is derived evidence only; collection_plan.current.json schedules remaining work.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_SCENARIO_ROOT / "manifest.json")
    parser.add_argument("--catalog", type=Path, default=DEFAULT_SCENARIO_ROOT / "all.json")
    parser.add_argument("--labels", type=Path, default=DEFAULT_DATASET_ROOT / "measured_labels.jsonl")
    parser.add_argument("--safety-outcomes", type=Path, default=DEFAULT_DATASET_ROOT / "safety_outcomes.jsonl")
    parser.add_argument("--coverage-outcomes", type=Path, default=DEFAULT_COVERAGE_OUTCOMES)
    parser.add_argument("--out", type=Path, default=DEFAULT_DATASET_ROOT / "summary.json")
    args = parser.parse_args()

    summary = build_summary(
        _read_json(args.manifest),
        _read_json(args.catalog),
        _read_jsonl(args.labels),
        _read_jsonl(args.safety_outcomes),
        _read_jsonl(args.coverage_outcomes),
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
