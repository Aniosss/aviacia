"""Safely merge independently built shield/safe-degrade outcome JSONL batches."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.exists():
        return rows
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        row = json.loads(line)
        if not isinstance(row, dict) or not isinstance(row.get("outcome_id"), str):
            raise ValueError(f"{path}:{line_number} is missing string outcome_id")
        rows.append(row)
    return rows


def merge_safety_outcomes(target: Path, incoming: Path) -> dict[str, Any]:
    existing = _read_jsonl(target)
    candidates = _read_jsonl(incoming)
    existing_ids = {str(row["outcome_id"]) for row in existing}
    incoming_ids = [str(row["outcome_id"]) for row in candidates]
    duplicates = sorted(existing_ids.intersection(incoming_ids))
    repeated_incoming = sorted(
        outcome_id for outcome_id in set(incoming_ids) if incoming_ids.count(outcome_id) > 1
    )
    if duplicates or repeated_incoming:
        details: list[str] = []
        if duplicates:
            details.append("already present: " + ", ".join(duplicates))
        if repeated_incoming:
            details.append("repeated incoming: " + ", ".join(repeated_incoming))
        raise ValueError("refusing safety outcome merge; " + "; ".join(details))

    target.parent.mkdir(parents=True, exist_ok=True)
    existing_text = target.read_text(encoding="utf-8") if target.exists() else ""
    incoming_text = incoming.read_text(encoding="utf-8")
    normalized_incoming = "".join(line + "\n" for line in incoming_text.splitlines() if line.strip())
    if existing_text and not existing_text.endswith("\n"):
        existing_text += "\n"
    target.write_text(existing_text + normalized_incoming, encoding="utf-8")
    return {
        "schema_version": 1,
        "target": str(target),
        "incoming": str(incoming),
        "existing_count": len(existing),
        "added_count": len(candidates),
        "merged_count": len(existing) + len(candidates),
        "added_outcome_ids": incoming_ids,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", type=Path, required=True)
    parser.add_argument("--incoming", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()

    report = merge_safety_outcomes(args.target, args.incoming)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
