"""Explain why a bounded pitch-response diagnostic did not arm.

The system-identification pulse is deliberately protected by the live
controller.  A trace without a pulse is useful only when the blocked admission
condition is made explicit; this read-only analyzer turns that controller
telemetry into a compact, reproducible report.  It never changes a profile,
PID gain, baseline, or live command.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _guidance(record: dict[str, Any]) -> dict[str, Any]:
    value = record.get("guidance")
    return value if isinstance(value, dict) else {}


def _state(record: dict[str, Any]) -> dict[str, Any]:
    value = record.get("state")
    return value if isinstance(value, dict) else {}


def _reason(record: dict[str, Any]) -> str | None:
    value = _guidance(record).get("system_id_pitch_pulse_reason")
    return value if isinstance(value, str) and value else None


def _snapshot(record: dict[str, Any]) -> dict[str, float | str | None]:
    guidance = _guidance(record)
    state = _state(record)
    return {
        "reason": _reason(record),
        "sim_time_s": _number(record.get("sim_time_s")),
        "phase": record.get("phase") if isinstance(record.get("phase"), str) else None,
        "distance_to_threshold_m": _number(state.get("distance_to_threshold_m")),
        "vertical_speed_mps": _number(state.get("vertical_speed_mps")),
        "geometric_altitude_error_m": _number(guidance.get("geometric_altitude_error_m")),
        "target_vs_error_mps": _number(guidance.get("system_id_pitch_pulse_target_vs_error_mps")),
        "vertical_accel_mps2": _number(guidance.get("system_id_pitch_pulse_vertical_accel_mps2")),
        "pitch_rate_deg_s": _number(state.get("q_deg_s")),
    }


def _best_example(reason: str, records: list[dict[str, Any]]) -> dict[str, float | str | None] | None:
    candidates = [record for record in records if _reason(record) == reason]
    if not candidates:
        return None
    if reason == "distance_low":
        selected = max(candidates, key=lambda record: _number(_state(record).get("distance_to_threshold_m")) or -math.inf)
    elif reason == "distance_high":
        selected = min(candidates, key=lambda record: _number(_state(record).get("distance_to_threshold_m")) or math.inf)
    elif reason == "vertical_speed":
        selected = min(candidates, key=lambda record: abs(_number(_state(record).get("vertical_speed_mps")) or math.inf))
    elif reason == "geometric_error":
        selected = min(candidates, key=lambda record: abs(_number(_guidance(record).get("geometric_altitude_error_m")) or math.inf))
    else:
        selected = candidates[0]
    return _snapshot(selected)


def analyze_records(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Summarize pulse admission evidence from parsed controller ticks."""

    enabled = [record for record in records if bool(_guidance(record).get("system_id_pitch_pulse_enabled"))]
    active = [record for record in enabled if bool(_guidance(record).get("system_id_pitch_pulse_active"))]
    reasons = Counter(reason for record in enabled if (reason := _reason(record)) not in {None, "active", "complete"})
    examples = {reason: _best_example(reason, enabled) for reason in sorted(reasons)}

    if active:
        diagnosis = "pulse_observed"
    elif not enabled:
        diagnosis = "pulse_not_enabled_or_not_logged"
    elif reasons:
        diagnosis = "pulse_not_admitted"
    else:
        diagnosis = "pulse_not_observed_without_reason"

    return {
        "schema_version": 1,
        "kind": "system_id_pitch_pulse_admission_diagnostic",
        "record_count": len(records),
        "pulse_enabled_record_count": len(enabled),
        "pulse_active_record_count": len(active),
        "diagnosis": diagnosis,
        "blocking_reason_counts": dict(sorted(reasons.items())),
        "closest_blocking_examples": examples,
        "pid_retune_allowed": False,
        "analysis_limit": (
            "Admission telemetry identifies which safety condition blocked a bounded diagnostic pulse. "
            "It does not identify a plant, authorize a PID/K change, or create a training label."
        ),
    }


def _load(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            item = json.loads(line)
            if isinstance(item, dict):
                records.append(item)
    return records


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    report = analyze_records(_load(args.ticks))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "diagnosis": report["diagnosis"]}))


if __name__ == "__main__":
    main()
