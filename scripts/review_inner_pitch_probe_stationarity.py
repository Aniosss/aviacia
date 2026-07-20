"""Reject pitch-pulse traces whose bridge inner loop was moving during the test.

The XPPython bridge converts the outer pitch demand into sidestick from the
attitude error ``pitch_cmd - current_pitch``.  A pulse can therefore be
partly cancelled or amplified when the aircraft attitude is still drifting.
This review measures that condition from recorded ticks.  It is deliberately
read-only: it never estimates a plant, changes a PID value, or permits a live
candidate.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any

try:
    from scripts.analyze_stationary_system_id import load_records
except ModuleNotFoundError:  # Direct `python scripts/...` execution on Windows.
    from analyze_stationary_system_id import load_records


_STAGES = ("prehold", "pulse", "posthold")


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _median(values: list[float]) -> float | None:
    return float(statistics.median(values)) if values else None


def _stage_median(records: list[dict[str, Any]], stage: str, section: str, field: str) -> float | None:
    values: list[float] = []
    for record in records:
        guidance = record.get("guidance")
        payload = record.get(section)
        if not isinstance(guidance, dict) or not isinstance(payload, dict):
            continue
        if guidance.get("system_id_pitch_pulse_experiment_stage") != stage:
            continue
        value = _number(payload.get(field))
        if value is not None:
            values.append(value)
    return _median(values)


def _difference(after: float | None, before: float | None) -> float | None:
    return after - before if after is not None and before is not None else None


def _stage_summary(records: list[dict[str, Any]], stage: str) -> dict[str, float | None]:
    return {
        "elevator_cmd_g": _stage_median(records, stage, "command", "elevator_cmd_g"),
        "yoke_pitch_ratio": _stage_median(records, stage, "state", "yoke_pitch_ratio"),
        "pitch_deg": _stage_median(records, stage, "state", "pitch_deg"),
        "q_deg_s": _stage_median(records, stage, "state", "q_deg_s"),
    }


def _comparison(
    prehold: dict[str, float | None],
    stage: dict[str, float | None],
    *,
    reference_pulse_amplitude_deg: float | None,
    pitch_hold_kp: float,
    inner_pitch_rate_kd: float,
    max_pitch_drift_fraction: float,
) -> dict[str, Any]:
    command_delta = _difference(stage["elevator_cmd_g"], prehold["elevator_cmd_g"])
    pitch_delta = _difference(stage["pitch_deg"], prehold["pitch_deg"])
    q_delta = _difference(stage["q_deg_s"], prehold["q_deg_s"])
    measured_yoke_delta = _difference(stage["yoke_pitch_ratio"], prehold["yoke_pitch_ratio"])
    drift_fraction = (
        abs(pitch_delta) / abs(reference_pulse_amplitude_deg)
        if reference_pulse_amplitude_deg is not None
        and pitch_delta is not None
        and abs(reference_pulse_amplitude_deg) > 1e-9
        else None
    )
    expected_yoke_delta = (
        pitch_hold_kp * (command_delta - pitch_delta) - inner_pitch_rate_kd * q_delta
        if command_delta is not None and pitch_delta is not None and q_delta is not None
        else None
    )
    return {
        "command_delta_deg": command_delta,
        "physical_pitch_delta_deg": pitch_delta,
        "pitch_rate_delta_deg_s": q_delta,
        "measured_yoke_delta": measured_yoke_delta,
        "bridge_expected_yoke_delta_before_slew": expected_yoke_delta,
        "physical_pitch_drift_fraction_of_command": drift_fraction,
        "inner_loop_stationary": drift_fraction is not None and drift_fraction <= max_pitch_drift_fraction,
    }


def review_traces(
    traces: list[tuple[Path, list[dict[str, Any]]]],
    *,
    pitch_hold_kp: float = 0.14,
    inner_pitch_rate_kd: float = 0.0,
    max_pitch_drift_fraction: float = 0.25,
) -> dict[str, Any]:
    """Measure inner-loop stationarity for every supplied pre/pulse/post trace."""
    rows: list[dict[str, Any]] = []
    reasons: list[str] = []
    for path, records in traces:
        stages = {stage: _stage_summary(records, stage) for stage in _STAGES}
        reference_pulse_amplitude = _difference(
            stages["pulse"]["elevator_cmd_g"], stages["prehold"]["elevator_cmd_g"]
        )
        pulse = _comparison(
            stages["prehold"],
            stages["pulse"],
            reference_pulse_amplitude_deg=reference_pulse_amplitude,
            pitch_hold_kp=pitch_hold_kp,
            inner_pitch_rate_kd=inner_pitch_rate_kd,
            max_pitch_drift_fraction=max_pitch_drift_fraction,
        )
        posthold = _comparison(
            stages["prehold"],
            stages["posthold"],
            reference_pulse_amplitude_deg=reference_pulse_amplitude,
            pitch_hold_kp=pitch_hold_kp,
            inner_pitch_rate_kd=inner_pitch_rate_kd,
            max_pitch_drift_fraction=max_pitch_drift_fraction,
        )
        stage_data_complete = all(
            all(value is not None for value in summary.values()) for summary in stages.values()
        )
        trace_stationary = stage_data_complete and pulse["inner_loop_stationary"] and posthold["inner_loop_stationary"]
        trace_reasons: list[str] = []
        if not stage_data_complete:
            trace_reasons.append("inner_loop_stage_data_missing")
        if not pulse["inner_loop_stationary"]:
            trace_reasons.append("physical_pitch_drift_exceeds_bound_during_pulse")
        if not posthold["inner_loop_stationary"]:
            trace_reasons.append("physical_pitch_drift_exceeds_bound_during_posthold")
        if trace_reasons:
            reasons.append(f"trace_rejected:{path.name}")
        rows.append(
            {
                "path": str(path),
                "stages": stages,
                "pulse_vs_prehold": pulse,
                "posthold_vs_prehold": posthold,
                "inner_loop_stationary": trace_stationary,
                "rejection_reasons": trace_reasons,
            }
        )
    return {
        "schema_version": 1,
        "kind": "inner_pitch_loop_stationarity_review",
        "bridge_mapping": "yoke = pitch_hold_kp * (pitch_cmd - current_pitch) - inner_pitch_rate_kd * q, before slew",
        "pitch_hold_kp": pitch_hold_kp,
        "inner_pitch_rate_kd": inner_pitch_rate_kd,
        "max_physical_pitch_drift_fraction_of_command": max_pitch_drift_fraction,
        "traces": rows,
        "inner_loop_stationary_for_direct_vs_model": not reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "rejection_reasons": reasons,
        "analysis_limit": (
            "A rejected trace proves only that its closed-loop bridge mapping was moving during the pulse. "
            "It must not be used to infer a direct pitch-command-to-VS model or to retune PID gains."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path, nargs="+")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--pitch-hold-kp", type=float, default=0.14)
    parser.add_argument("--inner-pitch-rate-kd", type=float, default=0.0)
    parser.add_argument("--max-pitch-drift-fraction", type=float, default=0.25)
    args = parser.parse_args()
    if args.pitch_hold_kp < 0.0 or args.inner_pitch_rate_kd < 0.0 or args.max_pitch_drift_fraction < 0.0:
        raise ValueError("review bounds must be non-negative")
    report = review_traces(
        [(path, load_records(path)) for path in args.ticks],
        pitch_hold_kp=args.pitch_hold_kp,
        inner_pitch_rate_kd=args.inner_pitch_rate_kd,
        max_pitch_drift_fraction=args.max_pitch_drift_fraction,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "inner_loop_stationary": report["inner_loop_stationary_for_direct_vs_model"]}))


if __name__ == "__main__":
    main()
