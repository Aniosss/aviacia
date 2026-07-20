"""Summarize the control state that triggered a vertical-oscillation rejection.

The collector intentionally stops an unsafe run early.  This tool makes that
short trace useful for tuning without looking at the frozen holdout result as
an optimization target: it reports phase ownership, vertical state, command
range, and the approach geometry at the triggering window.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any


def _number(record: dict[str, Any], field: str) -> float | None:
    value = record.get(field)
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _range(records: list[dict[str, Any]], field: str) -> dict[str, float | None]:
    values = [value for record in records if (value := _number(record, field)) is not None]
    if not values:
        return {"min": None, "max": None, "peak_to_peak": None}
    return {"min": min(values), "max": max(values), "peak_to_peak": max(values) - min(values)}


def _last_snapshot(records: list[dict[str, Any]]) -> dict[str, float | str | None]:
    if not records:
        return {}
    record = records[-1]
    fields = (
        "elapsed_after_spawn_s",
        "phase",
        "pitch_deg",
        "pitch_cmd_deg",
        "vertical_speed_mps",
        "distance_to_threshold_m",
        "geometric_error_m",
        "real_geometric_error_m",
        "ias_kt",
        "throttle_cmd",
    )
    return {field: record.get(field) for field in fields}


def analyze_snapshots(snapshots: list[dict[str, Any]], trigger: dict[str, Any] | None = None) -> dict[str, Any]:
    """Produce a compact, JSON-serializable diagnosis for one rejected trace."""
    ordered = [record for record in snapshots if isinstance(record, dict)]
    if not ordered:
        return {"ok": False, "reason": "controller_snapshots_missing"}

    trigger = trigger or {}
    start_s = _number(trigger, "from_elapsed_after_spawn_s")
    end_s = _number(trigger, "to_elapsed_after_spawn_s")
    recent = [
        record
        for record in ordered
        if (start_s is None or (_number(record, "elapsed_after_spawn_s") or -math.inf) >= start_s)
        and (end_s is None or (_number(record, "elapsed_after_spawn_s") or math.inf) <= end_s)
    ]
    if not recent:
        recent = ordered

    phase_counts = Counter(str(record.get("phase") or "UNKNOWN") for record in recent)
    geometry = {
        field: _range(recent, field)
        for field in (
            "vertical_speed_mps",
            "geometric_error_m",
            "real_geometric_error_m",
            "distance_to_threshold_m",
            "ias_kt",
        )
    }
    return {
        "ok": True,
        "sample_count": len(recent),
        "window": {
            "from_elapsed_after_spawn_s": _number(recent[0], "elapsed_after_spawn_s"),
            "to_elapsed_after_spawn_s": _number(recent[-1], "elapsed_after_spawn_s"),
        },
        "phase_counts": dict(sorted(phase_counts.items())),
        "phase_at_trigger": str(recent[-1].get("phase") or "UNKNOWN"),
        "attitude": {
            "pitch_deg": _range(recent, "pitch_deg"),
            "pitch_cmd_deg": _range(recent, "pitch_cmd_deg"),
        },
        "vertical_state": geometry,
        "first_snapshot": _last_snapshot(recent[:1]),
        "last_snapshot": _last_snapshot(recent),
        "trigger": trigger,
    }


def _load_json_object(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"expected JSON object: {path}")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario_dir", type=Path, help="Directory containing controller_snapshots.json.")
    parser.add_argument("--out", type=Path, help="Write the result to this JSON file instead of stdout.")
    args = parser.parse_args()

    scenario_dir = args.scenario_dir.resolve()
    snapshots_path = scenario_dir / "controller_snapshots.json"
    trigger_path = scenario_dir / "vertical_oscillation.json"
    snapshots_raw = json.loads(snapshots_path.read_text(encoding="utf-8"))
    if not isinstance(snapshots_raw, list):
        raise SystemExit(f"controller snapshots must be a JSON list: {snapshots_path}")
    trigger = _load_json_object(trigger_path) if trigger_path.is_file() else None
    result = analyze_snapshots(snapshots_raw, trigger)
    result.update(
        {
            "scenario_dir": str(scenario_dir),
            "controller_snapshots_path": str(snapshots_path),
            "vertical_oscillation_path": str(trigger_path) if trigger_path.is_file() else None,
        }
    )
    encoded = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.out is None:
        print(encoded, end="")
    else:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(encoded, encoding="utf-8")


if __name__ == "__main__":
    main()
