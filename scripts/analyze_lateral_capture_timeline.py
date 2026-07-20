"""Diagnose early cross-axis overshoot from controller-tick telemetry."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


DEFAULT_DISTANCE_GATES_M = (15000.0, 12000.0, 9000.0, 6500.0, 5500.0)


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _nested(record: dict[str, Any], *keys: str) -> Any:
    value: Any = record
    for key in keys:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    return value


def _sample(record: dict[str, Any]) -> dict[str, Any]:
    return {
        "seq": _number(record.get("seq")),
        "phase": record.get("phase"),
        "distance_to_threshold_m": _number(_nested(record, "state", "distance_to_threshold_m")),
        "lateral_deviation_m": _number(_nested(record, "state", "lateral_deviation_m")),
        "heading_error_deg": _number(_nested(record, "errors", "heading_deg")),
        "guidance_source": _nested(record, "guidance", "lateral_guidance_source"),
        "intercept_angle_deg": _number(_nested(record, "guidance", "lateral_intercept_angle_deg")),
        "localizer_intercept_angle_deg": _number(_nested(record, "guidance", "localizer_intercept_angle_deg")),
        "geometric_intercept_angle_deg": _number(_nested(record, "guidance", "geometric_lateral_intercept_angle_deg")),
        "roll_cmd_deg": _number(_nested(record, "command", "roll_cmd_deg")),
        "rudder_cmd_deg": _number(_nested(record, "command", "rudder_cmd_deg")),
    }


def _closest(samples: list[dict[str, Any]], distance_m: float) -> dict[str, Any] | None:
    available = [sample for sample in samples if sample["distance_to_threshold_m"] is not None]
    if not available:
        return None
    return min(available, key=lambda sample: abs(float(sample["distance_to_threshold_m"]) - distance_m))


def analyze(records: list[dict[str, Any]], gates_m: tuple[float, ...] = DEFAULT_DISTANCE_GATES_M) -> dict[str, Any]:
    samples = [_sample(record) for record in records]
    samples = [sample for sample in samples if sample["distance_to_threshold_m"] is not None]
    samples.sort(key=lambda sample: sample["seq"] if sample["seq"] is not None else math.inf)
    crossing: dict[str, Any] | None = None
    for previous, current in zip(samples, samples[1:]):
        previous_xte = previous["lateral_deviation_m"]
        current_xte = current["lateral_deviation_m"]
        if previous_xte is None or current_xte is None or previous_xte == 0.0 or current_xte == 0.0:
            continue
        if previous_xte * current_xte < 0.0:
            crossing = {
                "before": previous,
                "after": current,
                "distance_to_threshold_m": current["distance_to_threshold_m"],
            }
            break

    gates = {str(int(gate)): _closest(samples, gate) for gate in gates_m}
    gate_12000 = gates.get("12000")
    gate_9000 = gates.get("9000")
    overshoot = bool(
        crossing
        and _number(crossing["distance_to_threshold_m"]) is not None
        and float(crossing["distance_to_threshold_m"]) > 8500.0
        and gate_12000 is not None
        and gate_9000 is not None
        and _number(gate_12000["lateral_deviation_m"]) is not None
        and _number(gate_9000["lateral_deviation_m"]) is not None
        and abs(float(gate_12000["lateral_deviation_m"])) >= 100.0
        and abs(float(gate_9000["lateral_deviation_m"])) >= 35.0
    )
    diagnosis = "early_geometric_cross_axis_overshoot" if overshoot else "no_early_cross_axis_overshoot"
    return {
        "schema_version": 1,
        "record_count": len(records),
        "distance_gates_m": list(gates_m),
        "gates": gates,
        "axis_crossing": crossing,
        "diagnosis": diagnosis,
        "recommended_action": (
            "Screen bounded early geometric-intercept braking before changing final-axis or rudder authority."
            if overshoot
            else "Do not infer an early geometric overshoot from this trace."
        ),
    }


def _load_records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry_jsonl", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    report = analyze(_load_records(args.telemetry_jsonl))
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.out:
        args.out.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
