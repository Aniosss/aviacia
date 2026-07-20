"""Summarize pre-flare and terminal vertical behavior from controller ticks.

This diagnostic is intentionally read-only.  It turns the previously manual
inspection of 100..25 m radio-altitude samples into reproducible evidence
before another late-final PID or guidance change is considered.
"""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path
from typing import Any


# The first three markers cover the ILS/geometry handoff before flare starts.
# The remaining samples retain the original terminal diagnostic surface.
RADIO_ALTITUDE_MARKERS_M = (250.0, 200.0, 150.0, 100.0, 80.0, 60.0, 50.0, 40.0, 30.0, 25.0)


def _number(value: object) -> float | None:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _raw_number(record: dict[str, Any], key: str) -> float | None:
    raw = record.get("raw")
    if not isinstance(raw, str):
        return None
    match = re.search(rf"(?:^|\s){re.escape(key)}=([^\s]+)", raw)
    if match is None:
        return None
    token = re.sub(r"[^0-9+\-.eE]", "", match.group(1))
    try:
        value = float(token)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def _raw_text(record: dict[str, Any], key: str) -> str | None:
    raw = record.get("raw")
    if not isinstance(raw, str):
        return None
    match = re.search(rf"(?:^|\s){re.escape(key)}=([^\s]+)", raw)
    return match.group(1) if match is not None else None


def _first_number(*values: object) -> float | None:
    """Return the first finite number without treating a valid zero as absent."""
    for value in values:
        number = _number(value)
        if number is not None:
            return number
    return None


def _load_records(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        item = json.loads(line)
        if isinstance(item, dict):
            records.append(item)
    return records


def _sample_at_ra(records: list[dict[str, Any]], marker_m: float) -> dict[str, Any] | None:
    airborne: list[dict[str, Any]] = []
    for record in records:
        state = record.get("state")
        if not isinstance(state, dict) or _number(state.get("weight_on_wheels")) not in (0.0, None):
            continue
        radio_altitude_m = _number(state.get("radio_altitude_m"))
        if radio_altitude_m is not None and radio_altitude_m > 0.0:
            airborne.append(record)
    if not airborne:
        return None
    return min(
        airborne,
        key=lambda record: abs(_number(record["state"].get("radio_altitude_m")) - marker_m),
    )


def _snapshot(record: dict[str, Any] | None) -> dict[str, float | str | bool | None] | None:
    if record is None:
        return None
    state = record.get("state") if isinstance(record.get("state"), dict) else {}
    guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
    errors = record.get("errors") if isinstance(record.get("errors"), dict) else {}
    command = record.get("command") if isinstance(record.get("command"), dict) else {}
    vertical_guidance_mode = guidance.get("vertical_guidance_mode")
    if not isinstance(vertical_guidance_mode, str):
        vertical_guidance_mode = _raw_text(record, "vg")
    final_guard_active = bool(_number(guidance.get("final_above_profile_guard_active")))
    if isinstance(vertical_guidance_mode, str):
        final_guard_active = final_guard_active or vertical_guidance_mode.endswith("_final_above_guard")
    target_vs_mps = _first_number(
        guidance.get("glideslope_target_vs_mps"),
        _raw_number(record, "gsvt"),
    )
    vertical_speed_mps = _number(state.get("vertical_speed_mps"))
    throttle_left_norm = _number(command.get("throttle_left_norm"))
    throttle_right_norm = _number(command.get("throttle_right_norm"))
    commanded_throttle_norm = (
        (throttle_left_norm + throttle_right_norm) / 2.0
        if throttle_left_norm is not None and throttle_right_norm is not None
        else _first_number(throttle_left_norm, throttle_right_norm)
    )
    return {
        "phase": record.get("phase") if isinstance(record.get("phase"), str) else None,
        "sim_time_s": _number(record.get("sim_time_s")) or _number(state.get("sim_time_s")),
        "radio_altitude_m": _number(state.get("radio_altitude_m")),
        "distance_to_threshold_m": _number(state.get("distance_to_threshold_m")),
        "raw_ils_glideslope_dots": _first_number(
            state.get("glideslope_deviation_dots"),
            errors.get("glideslope_dots"),
            _raw_number(record, "vdef"),
        ),
        "geometric_altitude_error_m": _first_number(
            guidance.get("geometric_altitude_error_m"),
            errors.get("geometric_error_m"),
            _raw_number(record, "gerr"),
        ),
        "target_vs_mps": target_vs_mps,
        "ils_target_vs_mps": _first_number(guidance.get("glideslope_ils_target_vs_mps"), _raw_number(record, "gsvils")),
        "geometric_target_vs_mps": _first_number(
            guidance.get("glideslope_geometric_target_vs_mps"), _raw_number(record, "gsvgeo")
        ),
        "vertical_speed_mps": vertical_speed_mps,
        "vertical_speed_tracking_error_mps": (
            vertical_speed_mps - target_vs_mps
            if vertical_speed_mps is not None and target_vs_mps is not None
            else None
        ),
        "pitch_deg": _number(state.get("pitch_deg")),
        "elevator_command": _first_number(command.get("elevator_cmd_g"), command.get("pitch_cmd_deg")),
        "commanded_throttle_norm": commanded_throttle_norm,
        "indicated_airspeed_mps": _number(state.get("indicated_airspeed_mps")),
        "indicated_airspeed_kt": (
            _number(state.get("indicated_airspeed_mps")) * 1.9438444924406
            if _number(state.get("indicated_airspeed_mps")) is not None
            else None
        ),
        "speed_target_mps": _number(guidance.get("speed_target_mps")),
        "speed_error_mps": _number(guidance.get("speed_error_mps")),
        "final_speed_schedule_active": bool(_number(guidance.get("final_speed_schedule_active"))),
        "final_speed_schedule_progress": _number(guidance.get("final_speed_schedule_progress")),
        "vertical_guidance_mode": vertical_guidance_mode,
        "final_above_profile_guard_active": final_guard_active,
        "effective_ils_blend": _first_number(
            guidance.get("glideslope_ils_blend_effective"), _raw_number(record, "gsbe")
        ),
        "effective_glideslope_vs_gain": _first_number(
            guidance.get("glideslope_effective_vs_gain"), _raw_number(record, "gsvg")
        ),
    }


def _diagnose(samples: dict[str, dict[str, float | str | bool | None] | None]) -> str:
    at_30 = samples["30"]
    at_100 = samples["100"]
    if at_30 is None or at_100 is None:
        return "insufficient_terminal_samples"
    gerr = _number(at_30["geometric_altitude_error_m"])
    gs = _number(at_30["raw_ils_glideslope_dots"])
    if gerr is None or gs is None:
        return "insufficient_terminal_reference"
    if gerr <= -6.0:
        return (
            "terminal_high_path_residual"
            if gs <= -0.5
            else "terminal_high_geometric_residual"
        )
    if gerr >= 6.0:
        return (
            "terminal_low_path_residual"
            if gs >= 0.5
            else "terminal_low_geometric_residual"
        )
    if abs(gerr) <= 2.0 and abs(gs) >= 0.5:
        return "terminal_reference_divergence"
    return "terminal_response_within_diagnostic_band"


def _preflare_summary(samples: dict[str, dict[str, float | str | bool | None] | None]) -> dict[str, Any]:
    """Report observed pre-flare facts; it deliberately makes no causal claim."""
    first_ils_deviation = None
    largest_vs_tracking = None
    for marker in RADIO_ALTITUDE_MARKERS_M:
        sample = samples[str(int(marker))]
        if sample is None:
            continue
        raw_ils = _number(sample["raw_ils_glideslope_dots"])
        if first_ils_deviation is None and raw_ils is not None and abs(raw_ils) >= 0.5:
            first_ils_deviation = {
                "radio_altitude_marker_m": marker,
                "raw_ils_glideslope_dots": raw_ils,
            }
        tracking_error = _number(sample["vertical_speed_tracking_error_mps"])
        if tracking_error is not None and (
            largest_vs_tracking is None
            or abs(tracking_error) > abs(float(largest_vs_tracking["vertical_speed_tracking_error_mps"]))
        ):
            largest_vs_tracking = {
                "radio_altitude_marker_m": marker,
                "vertical_speed_tracking_error_mps": tracking_error,
            }
    return {
        "first_raw_ils_deviation_at_or_above_0_5_dots": first_ils_deviation,
        "largest_sampled_vertical_speed_tracking_error": largest_vs_tracking,
    }


def _speed_schedule_summary(records: list[dict[str, Any]]) -> dict[str, float | int | None]:
    """Summarize observed active speed scheduling without judging its safety."""
    active_samples = [
        snapshot
        for record in records
        if (snapshot := _snapshot(record)) is not None and snapshot["final_speed_schedule_active"]
    ]
    targets = [_number(snapshot["speed_target_mps"]) for snapshot in active_samples]
    errors = [_number(snapshot["speed_error_mps"]) for snapshot in active_samples]
    finite_targets = [value for value in targets if value is not None]
    finite_errors = [value for value in errors if value is not None]
    return {
        "active_sample_count": len(active_samples),
        "target_min_mps": min(finite_targets) if finite_targets else None,
        "target_max_mps": max(finite_targets) if finite_targets else None,
        "speed_error_mean_mps": sum(finite_errors) / len(finite_errors) if finite_errors else None,
        "speed_error_rms_mps": (
            math.sqrt(sum(error * error for error in finite_errors) / len(finite_errors))
            if finite_errors
            else None
        ),
        "speed_error_max_abs_mps": max((abs(error) for error in finite_errors), default=None),
    }


def analyze_trace(path: Path) -> dict[str, Any]:
    records = _load_records(path)
    samples = {
        str(int(marker)): _snapshot(_sample_at_ra(records, marker))
        for marker in RADIO_ALTITUDE_MARKERS_M
    }
    return {
        "telemetry": str(path),
        "record_count": len(records),
        "samples": samples,
        "preflare_summary": _preflare_summary(samples),
        "speed_schedule_summary": _speed_schedule_summary(records),
        "diagnosis": _diagnose(samples),
    }


def build_report(paths: list[Path]) -> dict[str, Any]:
    traces = [analyze_trace(path) for path in paths]
    counts: dict[str, int] = {}
    for trace in traces:
        diagnosis = trace["diagnosis"]
        counts[diagnosis] = counts.get(diagnosis, 0) + 1
    return {
        "schema_version": 1,
        "kind": "terminal_vertical_response_diagnostic",
        "marker_radio_altitudes_m": list(RADIO_ALTITUDE_MARKERS_M),
        "trace_count": len(traces),
        "diagnosis_counts": counts,
        "traces": traces,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", nargs="+", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    report = build_report(args.telemetry)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "diagnosis_counts": report["diagnosis_counts"]}))


if __name__ == "__main__":
    main()
