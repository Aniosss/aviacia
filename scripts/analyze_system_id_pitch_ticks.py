"""Describe exact controller-tick pitch-pulse data without overclaiming causality.

The controller is still a closed feedback loop during the safe, bounded pulse.
This tool preserves the measured local response and explicitly refuses to mark
one such trace as a plant model or permission to retune PID gains.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _value(record: dict[str, Any], section: str, key: str) -> float | None:
    payload = record.get(section)
    return _finite(payload.get(key)) if isinstance(payload, dict) else None


def _median(values: list[float | None]) -> float | None:
    finite = [value for value in values if value is not None]
    return statistics.median(finite) if finite else None


def _window_summary(records: list[dict[str, Any]]) -> dict[str, float | int | None]:
    return {
        "sample_count": len(records),
        "sim_time_start_s": _finite(records[0].get("sim_time_s")) if records else None,
        "sim_time_end_s": _finite(records[-1].get("sim_time_s")) if records else None,
        "elevator_cmd_g": _median([_value(record, "command", "elevator_cmd_g") for record in records]),
        "yoke_pitch_ratio": _median([_value(record, "state", "yoke_pitch_ratio") for record in records]),
        "pitch_deg": _median([_value(record, "state", "pitch_deg") for record in records]),
        "q_deg_s": _median([_value(record, "state", "q_deg_s") for record in records]),
        "vertical_speed_mps": _median([_value(record, "state", "vertical_speed_mps") for record in records]),
    }


def _difference(after: object, before: object) -> float | None:
    after_number = _finite(after)
    before_number = _finite(before)
    if after_number is None or before_number is None:
        return None
    return after_number - before_number


def _active_segments(active: list[int]) -> list[list[int]]:
    """Split active rows into contiguous controller-tick segments."""
    segments: list[list[int]] = []
    for index in active:
        if not segments or index != segments[-1][-1] + 1:
            segments.append([index])
        else:
            segments[-1].append(index)
    return segments


def _quasi_stationary_admission(record: dict[str, Any]) -> dict[str, Any]:
    guidance = record.get("guidance")
    if not isinstance(guidance, dict):
        return {"enabled": False, "recorded": False}
    enabled = bool(guidance.get("system_id_pitch_pulse_require_quasi_stationary"))
    values = {
        "target_vs_error_mps": _finite(
            guidance.get("system_id_pitch_pulse_target_vs_error_mps")
        ),
        "vertical_accel_mps2": _finite(
            guidance.get("system_id_pitch_pulse_vertical_accel_mps2")
        ),
        "pitch_rate_deg_s": _value(record, "state", "q_deg_s"),
    }
    limits = {
        "max_abs_target_vs_error_mps": _finite(
            guidance.get("system_id_pitch_pulse_max_abs_target_vs_error_mps")
        ),
        "max_abs_vs_accel_mps2": _finite(
            guidance.get("system_id_pitch_pulse_max_abs_vs_accel_mps2")
        ),
        "max_abs_pitch_rate_deg_s": _finite(
            guidance.get("system_id_pitch_pulse_max_abs_pitch_rate_deg_s")
        ),
    }
    context = {
        "stationary_use_measured_vs": bool(
            guidance.get("system_id_pitch_pulse_stationary_use_measured_vs")
        ),
        "guidance_vs_error_mps": _finite(
            guidance.get("system_id_pitch_pulse_guidance_vs_error_mps")
        ),
    }
    recorded = all(value is not None for value in (*values.values(), *limits.values()))
    within_limits = recorded and (
        abs(values["target_vs_error_mps"]) <= limits["max_abs_target_vs_error_mps"]
        and abs(values["vertical_accel_mps2"]) <= limits["max_abs_vs_accel_mps2"]
        and abs(values["pitch_rate_deg_s"]) <= limits["max_abs_pitch_rate_deg_s"]
    )
    return {
        "enabled": enabled,
        "recorded": recorded,
        "within_limits_at_first_active_tick": within_limits if enabled else None,
        "values": values,
        "limits": limits,
        "context": context,
    }


def analyze_records(records: list[dict[str, Any]], source: str) -> dict[str, Any]:
    times = [_finite(record.get("sim_time_s")) for record in records]
    deltas = [later - earlier for earlier, later in zip(times, times[1:]) if earlier is not None and later is not None and later > earlier]
    active = [
        index
        for index, record in enumerate(records)
        if isinstance(record.get("guidance"), dict)
        and bool(record["guidance"].get("system_id_pitch_pulse_active"))
    ]
    result: dict[str, Any] = {
        "schema_version": 1,
        "kind": "controller_tick_pitch_pulse_analysis",
        "source": source,
        "record_count": len(records),
        "median_dt_s": statistics.median(deltas) if deltas else None,
        "sample_rate_hz": (1.0 / statistics.median(deltas)) if deltas else None,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": (
            "This is a single bounded pulse inside the closed-loop approach controller. "
            "It is descriptive evidence, not a stationary plant experiment or a PID-tuning label."
        ),
    }
    if not active:
        result.update({"pulse_observed": False, "reason": "no_active_pulse_record"})
        return result

    segments = _active_segments(active)
    segment_summaries = []
    for segment in segments:
        start, end = segment[0], segment[-1]
        segment_summaries.append(
            {
                "sample_count": len(segment),
                "sim_time_start_s": _finite(records[start].get("sim_time_s")),
                "sim_time_end_s": _finite(records[end].get("sim_time_s")),
                "duration_s": _difference(
                    _finite(records[end].get("sim_time_s")),
                    _finite(records[start].get("sim_time_s")),
                ),
            }
        )
    if len(segments) != 1:
        result.update(
            {
                "pulse_observed": True,
                "pulse_contiguous": False,
                "pulse_segment_count": len(segments),
                "pulse_segments": segment_summaries,
                "reason": "noncontiguous_active_records",
                "blockers": [
                    "noncontiguous_pulse_records",
                    "single_pulse",
                    "closed_loop_feedback_active",
                    "nonstationary_geometric_intercept",
                ],
            }
        )
        return result

    first, last = segments[0][0], segments[0][-1]
    pulse_start = _finite(records[first].get("sim_time_s"))
    pulse_end = _finite(records[last].get("sim_time_s"))
    pre = records[max(0, first - 12):first]
    pulse = records[first:last + 1]
    post = records[last + 1:min(len(records), last + 13)]
    pre_summary = _window_summary(pre)
    pulse_summary = _window_summary(pulse)
    post_summary = _window_summary(post)
    result.update(
        {
            "pulse_observed": True,
            "pulse_contiguous": True,
            "pulse_segment_count": 1,
            "pulse_segments": segment_summaries,
            "pulse_start_sim_time_s": pulse_start,
            "pulse_end_sim_time_s": pulse_end,
            "pulse_duration_s": _difference(pulse_end, pulse_start),
            "pulse_delta_requested_deg": _finite(
                pulse[0].get("guidance", {}).get("system_id_pitch_pulse_delta_deg")
            ),
            "quasi_stationary_admission": _quasi_stationary_admission(pulse[0]),
            "pre": pre_summary,
            "pulse": pulse_summary,
            "post": post_summary,
            "measured_delta": {
                key: _difference(post_summary.get(key), pre_summary.get(key))
                for key in ("elevator_cmd_g", "yoke_pitch_ratio", "pitch_deg", "q_deg_s", "vertical_speed_mps")
            },
            "blockers": [
                "single_pulse",
                "closed_loop_feedback_active",
                "nonstationary_geometric_intercept",
            ],
        }
    )
    return result


def load_records(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if isinstance(payload, dict):
            rows.append(payload)
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = analyze_records(load_records(args.ticks), str(args.ticks))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
