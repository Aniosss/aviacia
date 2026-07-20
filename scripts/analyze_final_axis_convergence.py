from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


FINAL_DISTANCE_M = 6500.0
LATERAL_ACCEPTANCE_M = 5.0
RADIO_ALTITUDE_TARGET_M = 30.0
RADIO_ALTITUDE_TOLERANCE_M = 2.0
BANDS = (
    ("outer_final", 3000.0, 6500.0),
    ("mid_final", 1000.0, 3000.0),
    ("near_final", 0.0, 1000.0),
)


def _finite(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    numeric = float(value)
    return numeric if math.isfinite(numeric) else None


def _nested(record: dict[str, Any], *keys: str) -> Any:
    value: Any = record
    for key in keys:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    return value


def _value(record: dict[str, Any], *paths: tuple[str, ...]) -> float | None:
    for path in paths:
        value = _finite(_nested(record, *path))
        if value is not None:
            return value
    return None


def _mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _rms(values: list[float]) -> float | None:
    return math.sqrt(statistics.fmean([value * value for value in values])) if values else None


def _max_abs(values: list[float]) -> float | None:
    return max((abs(value) for value in values), default=None)


def _series(records: list[dict[str, Any]], path: tuple[str, ...]) -> list[float]:
    return [value for record in records if (value := _value(record, path)) is not None]


def _first_last(values: list[float]) -> dict[str, float | None]:
    if not values:
        return {"first": None, "last": None, "delta": None, "abs_delta": None}
    first = values[0]
    last = values[-1]
    return {
        "first": first,
        "last": last,
        "delta": last - first,
        "abs_delta": abs(last) - abs(first),
    }


def _band_report(records: list[dict[str, Any]]) -> dict[str, Any]:
    lateral = _series(records, ("state", "lateral_deviation_m"))
    heading = _series(records, ("errors", "heading_deg"))
    correction = _series(records, ("guidance", "final_axis_convergence_lateral_correction_deg"))
    intercept = _series(records, ("guidance", "final_axis_convergence_intercept_angle_deg"))
    closure_rate = _series(records, ("guidance", "final_axis_convergence_lateral_closure_rate_mps"))
    roll_command = _series(records, ("command", "roll_cmd_deg"))
    roll = _series(records, ("state", "roll_deg"))
    axis_active = [
        bool(_nested(record, "guidance", "final_axis_convergence_active"))
        for record in records
        if isinstance(_nested(record, "guidance", "final_axis_convergence_active"), bool)
    ]
    closure_boost = [
        bool(_nested(record, "guidance", "final_axis_convergence_closure_boost_applied"))
        for record in records
        if isinstance(_nested(record, "guidance", "final_axis_convergence_closure_boost_applied"), bool)
    ]
    return {
        "records": len(records),
        "lateral_deviation_m": {
            "mean": _mean(lateral),
            "rms": _rms(lateral),
            "max_abs": _max_abs(lateral),
            **_first_last(lateral),
        },
        "heading_error_deg": {"mean": _mean(heading), "rms": _rms(heading), "max_abs": _max_abs(heading)},
        "final_axis_correction_deg": {"mean": _mean(correction), "max_abs": _max_abs(correction)},
        "final_axis_intercept_deg": {"mean": _mean(intercept), "max_abs": _max_abs(intercept)},
        "lateral_closure_rate_mps": {
            "mean": _mean(closure_rate),
            "min": min(closure_rate) if closure_rate else None,
            "max": max(closure_rate) if closure_rate else None,
        },
        "roll_command_deg": {"mean": _mean(roll_command), "max_abs": _max_abs(roll_command)},
        "roll_deg": {"mean": _mean(roll), "max_abs": _max_abs(roll)},
        "final_axis_active_ratio": None if not axis_active else sum(axis_active) / len(axis_active),
        "closure_boost_ratio": None if not closure_boost else sum(closure_boost) / len(closure_boost),
    }


def _closest_ra_record(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    ranked: list[tuple[float, dict[str, Any]]] = []
    for record in records:
        radio_altitude = _value(record, ("state", "radio_altitude_m"))
        distance = _value(record, ("state", "distance_to_threshold_m"))
        if radio_altitude is None or distance is None:
            continue
        ranked.append((abs(radio_altitude - RADIO_ALTITUDE_TARGET_M), record))
    return min(ranked, key=lambda item: item[0])[1] if ranked else None


def analyze(records: list[dict[str, Any]]) -> dict[str, Any]:
    final = [
        record
        for record in records
        if (distance := _value(record, ("state", "distance_to_threshold_m"))) is not None
        and 0.0 <= distance <= FINAL_DISTANCE_M
        and str(record.get("phase") or "") in {"APPROACH", "FLARE"}
    ]
    final.sort(key=lambda record: int(record.get("seq") or 0))
    bands: dict[str, Any] = {}
    for name, lower, upper in BANDS:
        bands[name] = _band_report(
            [
                record
                for record in final
                if (distance := _value(record, ("state", "distance_to_threshold_m"))) is not None
                and lower <= distance < upper
            ]
        )

    gate = _closest_ra_record(final)
    gate_radio_altitude = _value(gate or {}, ("state", "radio_altitude_m"))
    gate_lateral = _value(gate or {}, ("state", "lateral_deviation_m"))
    gate_heading = _value(gate or {}, ("errors", "heading_deg"))
    gate_distance = _value(gate or {}, ("state", "distance_to_threshold_m"))
    gate_axis_active = _nested(gate or {}, "guidance", "final_axis_convergence_active")
    gate_boost = _nested(gate or {}, "guidance", "final_axis_convergence_closure_boost_applied")
    near = bands["near_final"]
    near_abs_delta = near["lateral_deviation_m"]["abs_delta"]
    near_axis_active = near["final_axis_active_ratio"]
    near_roll_command = near["roll_command_deg"]["max_abs"]
    late_underclosure = (
        gate_lateral is not None
        and abs(gate_lateral) > LATERAL_ACCEPTANCE_M
        and near_axis_active is not None
        and near_axis_active >= 0.8
        and near_abs_delta is not None
        and near_abs_delta >= -2.0
    )
    if late_underclosure:
        diagnosis = "late_lateral_underclosure"
        action = (
            "Keep vertical and energy gains fixed. Screen one scenario-local final-axis candidate that only adds bounded "
            "near-final closure authority, then require a fresh strict nominal replica."
        )
    elif gate_lateral is not None and abs(gate_lateral) <= LATERAL_ACCEPTANCE_M:
        diagnosis = "lateral_acceptance_met"
        action = "No final-axis gain change is justified by this run."
    elif near_axis_active is not None and near_axis_active < 0.8:
        diagnosis = "final_axis_not_owned"
        action = "Inspect final-axis activation gates and source arbitration before changing lateral gains."
    else:
        diagnosis = "insufficient_final_axis_evidence"
        action = "Collect another reproducible nominal trace before selecting a lateral candidate."
    return {
        "schema_version": 1,
        "record_count": len(records),
        "final_record_count": len(final),
        "final_distance_m": FINAL_DISTANCE_M,
        "lateral_acceptance_m": LATERAL_ACCEPTANCE_M,
        "bands": bands,
        "gate_30m": {
            "radio_altitude_m": gate_radio_altitude,
            "within_target_tolerance": (
                gate_radio_altitude is not None
                and abs(gate_radio_altitude - RADIO_ALTITUDE_TARGET_M) <= RADIO_ALTITUDE_TOLERANCE_M
            ),
            "distance_to_threshold_m": gate_distance,
            "lateral_deviation_m": gate_lateral,
            "heading_error_deg": gate_heading,
            "final_axis_active": gate_axis_active,
            "closure_boost_applied": gate_boost,
        },
        "gates": {
            "lateral_at_30m_abs_le_5m": gate_lateral is not None and abs(gate_lateral) <= LATERAL_ACCEPTANCE_M,
            "near_final_axis_active_ratio_ge_0_8": near_axis_active is not None and near_axis_active >= 0.8,
            "near_final_roll_command_max_abs_deg": near_roll_command,
            "near_final_abs_lateral_delta_m": near_abs_delta,
        },
        "diagnosis": diagnosis,
        "recommended_action": action,
    }


def _load_records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze final-axis lateral convergence from controller telemetry.")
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
