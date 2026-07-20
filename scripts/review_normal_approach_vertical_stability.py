"""Review repeated normal-approach traces for vertical hunting evidence only."""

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


def _ticks(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip() and isinstance(payload := json.loads(line), dict):
            rows.append(payload)
    return rows


def _reversals(values: list[float], minimum_turn_delta_deg: float) -> int:
    direction = 0
    count = 0
    for previous, current in zip(values, values[1:]):
        delta = current - previous
        if abs(delta) < minimum_turn_delta_deg:
            continue
        next_direction = 1 if delta > 0.0 else -1
        if direction and next_direction != direction:
            count += 1
        direction = next_direction
    return count


def review_normal_approach_vertical_stability(
    traces: list[tuple[Path, list[dict[str, Any]]]],
    *,
    minimum_replicas: int = 3,
    minimum_approach_duration_s: float = 120.0,
    minimum_turn_delta_deg: float = 0.25,
    maximum_reversals: int = 2,
) -> dict[str, Any]:
    """Fail closed unless each supplied normal approach is free of hunting."""
    rows: list[dict[str, Any]] = []
    for path, ticks in traces:
        approach = [tick for tick in ticks if tick.get("phase") == "APPROACH"]
        controller_tick_trace = any(
            isinstance(tick.get("guidance"), dict)
            and _number((tick.get("guidance") or {}).get("pitch_raw_cmd_deg")) is not None
            for tick in approach
        )
        times = [_number(tick.get("sim_time_s")) for tick in approach]
        finite_times = [value for value in times if value is not None]
        pitch = [_number((tick.get("state") or {}).get("pitch_deg")) for tick in approach]
        command = [_number((tick.get("guidance") or {}).get("pitch_raw_cmd_deg")) for tick in approach]
        pitch_values = [value for value in pitch if value is not None]
        command_values = [value for value in command if value is not None]
        duration_s = (finite_times[-1] - finite_times[0]) if len(finite_times) >= 2 else 0.0
        pitch_span = max(pitch_values) - min(pitch_values) if pitch_values else math.inf
        command_span = max(command_values) - min(command_values) if command_values else math.inf
        reversal_count = _reversals(command_values, minimum_turn_delta_deg)
        vertical_trigger = path.parent / "vertical_oscillation.json"
        abort_seen = any(tick.get("phase") == "ABORT" for tick in ticks)
        reasons: list[str] = []
        if not controller_tick_trace:
            reasons.append("not_controller_tick_trace")
        if len(approach) < 2 or duration_s < minimum_approach_duration_s:
            reasons.append("approach_window_too_short")
        if vertical_trigger.is_file():
            reasons.append("vertical_oscillation_triggered")
        if abort_seen:
            reasons.append("abort_phase_observed")
        if reversal_count > maximum_reversals:
            reasons.append("pitch_command_reversal_count_exceeded")
        rows.append(
            {
                "controller_ticks": str(path),
                "controller_tick_trace": controller_tick_trace,
                "approach_sample_count": len(approach),
                "approach_duration_s": duration_s,
                "pitch_peak_to_peak_deg": pitch_span if math.isfinite(pitch_span) else None,
                "pitch_command_peak_to_peak_deg": command_span if math.isfinite(command_span) else None,
                "pitch_command_reversals": reversal_count,
                "vertical_oscillation_path": str(vertical_trigger) if vertical_trigger.is_file() else None,
                "abort_seen": abort_seen,
                "passed": not reasons,
                "rejection_reasons": reasons,
            }
        )
    reasons = []
    if len(traces) < minimum_replicas:
        reasons.append("insufficient_replicas")
    if any(not row["passed"] for row in rows):
        reasons.append("replica_vertical_stability_failed")
    return {
        "schema_version": 1,
        "kind": "normal_approach_vertical_stability_review",
        "minimum_replicas": minimum_replicas,
        "thresholds": {
            "minimum_approach_duration_s": minimum_approach_duration_s,
            "minimum_turn_delta_deg": minimum_turn_delta_deg,
            "maximum_reversals": maximum_reversals,
        },
        "replicas": rows,
        "vertical_oscillation_resolved": not reasons,
        "rejection_reasons": reasons,
        "analysis_limit": (
            "Pitch and command peak-to-peak spans are recorded as diagnostics, not rejection gates: a monotonic "
            "glidepath/flare transition may have a large span without being an oscillation. This checks only the "
            "repeated normal-approach hunting gate and cannot approve a vertical PID change, a training label, "
            "a profile promotion, or neural control."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--minimum-replicas", type=int, default=3)
    args = parser.parse_args()
    report = review_normal_approach_vertical_stability(
        [(path, _ticks(path)) for path in args.ticks], minimum_replicas=args.minimum_replicas
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "vertical_oscillation_resolved": report["vertical_oscillation_resolved"]}))


if __name__ == "__main__":
    main()
