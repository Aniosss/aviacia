from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


def _finite_values(values: list[Any]) -> list[float]:
    return [float(value) for value in values if isinstance(value, (int, float)) and math.isfinite(value)]


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = round((len(ordered) - 1) * min(max(fraction, 0.0), 1.0))
    return ordered[index]


def summarize(
    records: list[dict[str, Any]],
    pitch_axis_sign: float = 1.0,
    max_yoke_pitch_ratio: float = 0.8,
) -> dict[str, Any]:
    effective_yoke_limit = max(abs(float(max_yoke_pitch_ratio)), 0.05)
    yoke_saturation_threshold = 0.98 * effective_yoke_limit
    feedback_rows = [
        record.get("actuator_feedback")
        for record in records
        if isinstance(record.get("actuator_feedback"), dict)
    ]
    yokes = _finite_values([row.get("yoke_pitch_ratio") for row in feedback_rows])
    cockpit_yokes = _finite_values([row.get("cockpit_yoke_pitch_ratio") for row in feedback_rows])
    trims = _finite_values([row.get("elevator_trim_ratio") for row in feedback_rows])
    override_rows = [row for row in feedback_rows if isinstance(row.get("override_joystick"), bool)]
    override_pitch_rows = [row for row in feedback_rows if isinstance(row.get("override_joystick_pitch"), bool)]

    direction_total = 0
    direction_matches = 0
    for record in records:
        feedback = record.get("actuator_feedback")
        command = record.get("command")
        state = record.get("state")
        if not isinstance(feedback, dict) or not isinstance(command, dict) or not isinstance(state, dict):
            continue
        yoke = feedback.get("yoke_pitch_ratio")
        target = command.get("pitch_cmd_deg")
        actual = state.get("pitch_deg")
        if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in (yoke, target, actual)):
            continue
        pitch_error = float(target) - float(actual)
        if abs(pitch_error) < 0.3 or abs(float(yoke)) < 0.02:
            continue
        direction_total += 1
        if float(yoke) * pitch_error * pitch_axis_sign > 0.0:
            direction_matches += 1

    override_coverage = (
        None
        if not override_rows
        else sum(bool(row["override_joystick"]) for row in override_rows) / len(override_rows)
    )
    override_pitch_coverage = (
        None
        if not override_pitch_rows
        else sum(bool(row["override_joystick_pitch"]) for row in override_pitch_rows) / len(override_pitch_rows)
    )
    direction_agreement = None if not direction_total else direction_matches / direction_total
    yoke_p95_abs = _percentile([abs(value) for value in yokes], 0.95)

    by_phase: dict[str, dict[str, Any]] = {}
    for phase in sorted({str(record.get("phase") or "UNKNOWN") for record in records}):
        phase_rows = [record for record in records if str(record.get("phase") or "UNKNOWN") == phase]
        phase_yokes = _finite_values(
            [
                (record.get("actuator_feedback") or {}).get("yoke_pitch_ratio")
                for record in phase_rows
                if isinstance(record.get("actuator_feedback"), dict)
            ]
        )
        by_phase[phase] = {
            "record_count": len(phase_rows),
            "yoke_p95_abs": _percentile([abs(value) for value in phase_yokes], 0.95),
            "yoke_saturation_coverage": (
                None
                if not phase_yokes
                else sum(abs(value) >= yoke_saturation_threshold for value in phase_yokes) / len(phase_yokes)
            ),
        }

    reasons: list[str] = []
    if not yokes:
        reasons.append("missing_yoke_feedback")
    if override_coverage is None or override_coverage < 0.95:
        reasons.append("joystick_override_not_confirmed")
    if override_pitch_coverage is None or override_pitch_coverage < 0.95:
        reasons.append("pitch_override_not_confirmed")
    if yoke_p95_abs is None or yoke_p95_abs < 0.03:
        reasons.append("yoke_response_too_small")
    if direction_agreement is not None and direction_agreement < 0.55:
        reasons.append("pitch_direction_inconsistent")
    warnings = [
        f"{phase.lower()}_yoke_saturation"
        for phase, phase_report in by_phase.items()
        if isinstance(phase_report["yoke_saturation_coverage"], float)
        and phase_report["yoke_saturation_coverage"] >= 0.05
    ]

    return {
        "record_count": len(records),
        "feedback_record_count": len(feedback_rows),
        "override_joystick_coverage": override_coverage,
        "override_joystick_pitch_coverage": override_pitch_coverage,
        "yoke_pitch_ratio": {
            "count": len(yokes),
            "min": min(yokes) if yokes else None,
            "max": max(yokes) if yokes else None,
            "p95_abs": yoke_p95_abs,
            "configured_limit_abs": effective_yoke_limit,
            "saturation_threshold_abs": yoke_saturation_threshold,
        },
        "cockpit_yoke_pitch_ratio": {
            "count": len(cockpit_yokes),
            "min": min(cockpit_yokes) if cockpit_yokes else None,
            "max": max(cockpit_yokes) if cockpit_yokes else None,
        },
        "elevator_trim_ratio": {
            "count": len(trims),
            "min": min(trims) if trims else None,
            "max": max(trims) if trims else None,
        },
        "pitch_direction_agreement": {
            "pitch_axis_sign": pitch_axis_sign,
            "sample_count": direction_total,
            "matching_count": direction_matches,
            "ratio": direction_agreement,
            "note": "Feedback is sampled before the newly calculated command, so this is a health signal, not a servo-identification metric.",
        },
        "by_phase": by_phase,
        "verdict": "confirmed" if not reasons else "inconclusive",
        "reasons": reasons,
        "warnings": warnings,
    }


def _load_records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate XPPython PID actuator-feedback telemetry.")
    parser.add_argument("telemetry_jsonl", type=Path)
    parser.add_argument("--pitch-axis-sign", type=float, default=1.0)
    parser.add_argument("--max-yoke-pitch-ratio", type=float, default=0.8)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()

    report = summarize(
        _load_records(args.telemetry_jsonl),
        args.pitch_axis_sign,
        args.max_yoke_pitch_ratio,
    )
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.out:
        args.out.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
