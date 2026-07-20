"""Classify latched high-path recovery timing from recorded controller ticks.

This is a diagnostic-only reader. It does not replay dynamics, change a PID
profile, or approve a live candidate. Its purpose is to distinguish a recovery
that remains continuously active from one that releases and must re-enter close
to the threshold, where the remaining distance may be inadequate to recover
the geometric path.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _records(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip() and isinstance(payload := json.loads(line), dict):
            rows.append(payload)
    return rows


def _snapshot(record: dict[str, Any]) -> dict[str, float | bool | None]:
    state = record.get("state") if isinstance(record.get("state"), dict) else {}
    guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
    return {
        "sim_time_s": _number(record.get("sim_time_s")) or _number(state.get("sim_time_s")),
        "distance_to_threshold_m": _number(state.get("distance_to_threshold_m")),
        "radio_altitude_m": _number(state.get("radio_altitude_m")),
        "geometric_altitude_error_m": _number(guidance.get("geometric_altitude_error_m")),
        "raw_ils_glideslope_dots": _number(state.get("glideslope_deviation_dots")),
        "vertical_speed_mps": _number(state.get("vertical_speed_mps")),
        "target_vs_mps": _number(guidance.get("glideslope_target_vs_mps")),
        "recovery_active": bool(_number(guidance.get("intercept_high_path_recovery_active")) or 0.0),
        "extra_descent_mps": _number(guidance.get("intercept_high_path_recovery_extra_descent_mps")),
        "pitch_assist_deg": _number(guidance.get("intercept_high_path_recovery_pitch_assist_deg")),
    }


def _airborne_approach(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    return [
        record
        for record in records
        if record.get("phase") == "APPROACH"
        and isinstance(record.get("state"), dict)
        and _number(record["state"].get("radio_altitude_m")) not in (None, 0.0)
        and _number(record["state"].get("weight_on_wheels")) in (None, 0.0)
    ]


def _nearest_radio_altitude(rows: list[dict[str, float | bool | None]], marker_m: float) -> dict[str, float | bool | None] | None:
    candidates = [row for row in rows if row["radio_altitude_m"] is not None]
    return min(candidates, key=lambda row: abs(float(row["radio_altitude_m"]) - marker_m)) if candidates else None


def analyze_timeline(
    path: Path,
    *,
    late_reentry_distance_m: float = 1000.0,
    terminal_marker_tolerance_m: float = 5.0,
) -> dict[str, Any]:
    """Summarize high-path recovery latch transitions in one approach trace."""
    snapshots = [_snapshot(record) for record in _airborne_approach(_records(path))]
    transitions: list[dict[str, Any]] = []
    previous_active: bool | None = None
    for snapshot in snapshots:
        active = bool(snapshot["recovery_active"])
        if previous_active is None:
            if active:
                transitions.append({"kind": "entry", **snapshot})
        elif active != previous_active:
            transitions.append({"kind": "entry" if active else "release", **snapshot})
        previous_active = active

    entries = [item for item in transitions if item["kind"] == "entry"]
    releases = [item for item in transitions if item["kind"] == "release"]
    reentries = entries[1:]
    terminal_reentry = next(
        (
            item
            for item in reversed(reentries)
            if isinstance(item.get("distance_to_threshold_m"), float)
            and float(item["distance_to_threshold_m"]) <= late_reentry_distance_m
        ),
        None,
    )
    at_100 = _nearest_radio_altitude(snapshots, 100.0)
    at_30 = _nearest_radio_altitude(snapshots, 30.0)
    terminal_sample_available = bool(
        at_30
        and isinstance(at_30.get("radio_altitude_m"), float)
        and abs(float(at_30["radio_altitude_m"]) - 30.0) <= terminal_marker_tolerance_m
    )
    terminal_high = bool(
        terminal_sample_available
        and at_30
        and isinstance(at_30.get("geometric_altitude_error_m"), float)
        and float(at_30["geometric_altitude_error_m"]) <= -6.0
    )
    if not snapshots:
        diagnosis = "no_airborne_approach_samples"
    elif not entries:
        diagnosis = "high_path_recovery_not_observed"
    elif not terminal_sample_available:
        diagnosis = "aborted_before_terminal_window"
    elif terminal_reentry is not None and terminal_high:
        diagnosis = "terminal_reentry_after_release"
    elif reentries:
        diagnosis = "reentry_before_terminal_window"
    else:
        diagnosis = "continuous_or_single_entry_recovery"
    return {
        "schema_version": 1,
        "kind": "high_path_recovery_timeline_diagnostic",
        "telemetry": str(path),
        "approach_sample_count": len(snapshots),
        "late_reentry_distance_m": late_reentry_distance_m,
        "transitions": transitions,
        "samples": {
            "ra100": at_100,
            "ra30": at_30,
            "terminal_marker_tolerance_m": terminal_marker_tolerance_m,
            "terminal_sample_available": terminal_sample_available,
        },
        "diagnosis": diagnosis,
        "interpretation": (
            "Observed latch timing only. This does not establish a causal flight-dynamics model, "
            "approve a PID change, or authorize a live flight."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--late-reentry-distance-m", type=float, default=1000.0)
    parser.add_argument("--terminal-marker-tolerance-m", type=float, default=5.0)
    args = parser.parse_args()
    report = analyze_timeline(
        args.telemetry,
        late_reentry_distance_m=args.late_reentry_distance_m,
        terminal_marker_tolerance_m=args.terminal_marker_tolerance_m,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "diagnosis": report["diagnosis"]}))


if __name__ == "__main__":
    main()
