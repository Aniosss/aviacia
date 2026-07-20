"""Merge immutable measured PID-label JSONL files without silent replacement."""

from __future__ import annotations

import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not all(isinstance(row, dict) for row in rows):
        raise ValueError(f"label file must contain JSON objects: {path}")
    return rows


def _label_id(row: dict[str, Any]) -> str:
    value = row.get("label_id")
    if not isinstance(value, str) or not value:
        raise ValueError("label row is missing label_id")
    return value


def merge_labels(*, sources: list[Path], out_path: Path, summary_path: Path) -> dict[str, Any]:
    """Merge sources by label id, rejecting any duplicate rather than overwriting it."""

    if not sources:
        raise ValueError("at least one source is required")
    merged: list[dict[str, Any]] = []
    seen: set[str] = set()
    source_summaries: list[dict[str, Any]] = []
    for source in sources:
        rows = _read_jsonl(source)
        ids = [_label_id(row) for row in rows]
        duplicates = sorted({label_id for label_id in ids if ids.count(label_id) > 1})
        if duplicates:
            raise ValueError(f"source contains duplicate label ids: {', '.join(duplicates)}")
        conflicts = sorted(set(ids) & seen)
        if conflicts:
            raise ValueError(f"label ids already exist in prior source: {', '.join(conflicts)}")
        seen.update(ids)
        merged.extend(rows)
        source_summaries.append({"path": str(source), "sha256": _sha256(source), "label_count": len(rows)})
    merged.sort(key=lambda row: _label_id(row))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("".join(json.dumps(row, ensure_ascii=False) + "\n" for row in merged), encoding="utf-8")
    summary = {
        "schema_version": 1,
        "created_at": datetime.now(timezone.utc).isoformat(),
        "sources": source_summaries,
        "merged_label_count": len(merged),
        "out": str(out_path),
        "out_sha256": _sha256(out_path),
    }
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, nargs="+", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--summary", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(merge_labels(sources=args.source, out_path=args.out, summary_path=args.summary), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
