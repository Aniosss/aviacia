"""Review direct-sidestick timing before any vertical-model design.

The reviewer consumes raw controller ticks from matched negative, zero, and
positive level-INTERCEPT probes. It checks that the mode-5 input was delivered
and that every stage has enough time samples to describe a local pitch-response
shape. It never fits a controller model and never authorizes PID changes.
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


STAGES = ("prehold", "pulse", "posthold")
ARMS = ("negative", "zero", "positive")


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _median(values: list[float]) -> float | None:
    return float(statistics.median(values)) if values else None


def _arm(amplitude: float | None) -> str | None:
    if amplitude is None:
        return None
    if amplitude < -1e-9:
        return "negative"
    if amplitude > 1e-9:
        return "positive"
    return "zero"


def _stage_records(records: list[dict[str, Any]], stage: str) -> list[dict[str, Any]]:
    return [
        record
        for record in records
        if isinstance(record.get("guidance"), dict)
        and record["guidance"].get("system_id_pitch_pulse_experiment_stage") == stage
    ]


def _stage_values(records: list[dict[str, Any]], section: str, field: str) -> list[float]:
    values: list[float] = []
    for record in records:
        payload = record.get(section)
        if not isinstance(payload, dict):
            continue
        value = _number(payload.get(field))
        if value is not None:
            values.append(value)
    return values


def _response_delay_s(pulse: list[dict[str, Any]], baseline_pitch: float | None) -> float | None:
    if baseline_pitch is None:
        return None
    samples: list[tuple[float, float]] = []
    for record in pulse:
        state = record.get("state")
        if not isinstance(state, dict):
            continue
        time_s = _number(record.get("sim_time_s"))
        pitch = _number(state.get("pitch_deg"))
        if time_s is not None and pitch is not None:
            samples.append((time_s, pitch - baseline_pitch))
    if len(samples) < 3:
        return None
    start = samples[0][0]
    terminal = _median([value for _, value in samples[-max(1, len(samples) // 3) :]])
    if terminal is None or abs(terminal) <= 1e-6:
        return None
    threshold = 0.25 * abs(terminal)
    sign = 1.0 if terminal > 0.0 else -1.0
    for time_s, delta in samples:
        if sign * delta >= threshold:
            return time_s - start
    return None


def review_trace(path: Path, records: list[dict[str, Any]], *, minimum_stage_samples: int = 5) -> dict[str, Any]:
    """Return a descriptive, fail-closed timing review for one probe trace."""

    amplitudes = {
        _number((record.get("guidance") or {}).get("system_id_direct_yoke_pulse_amplitude_ratio"))
        for record in records
        if isinstance(record.get("guidance"), dict)
    }
    amplitudes.discard(None)
    amplitude = next(iter(amplitudes)) if len(amplitudes) == 1 else None
    arm = _arm(amplitude)
    stage_map = {stage: _stage_records(records, stage) for stage in STAGES}
    prehold = stage_map["prehold"]
    pulse = stage_map["pulse"]
    posthold = stage_map["posthold"]
    pre_pitch = _median(_stage_values(prehold, "state", "pitch_deg"))
    pre_q = _median(_stage_values(prehold, "state", "q_deg_s"))
    pre_vs = _median(_stage_values(prehold, "state", "vertical_speed_mps"))
    pulse_yoke = _median(_stage_values(pulse, "state", "yoke_pitch_ratio"))
    pulse_pitch = _median(_stage_values(pulse, "state", "pitch_deg"))
    pulse_q = _median(_stage_values(pulse, "state", "q_deg_s"))
    post_vs = _median(_stage_values(posthold, "state", "vertical_speed_mps"))
    applied_samples = sum(
        1
        for record in pulse
        if _number((record.get("guidance") or {}).get("system_id_direct_yoke_pulse_applied")) == 1.0
    )
    times = [_number(record.get("sim_time_s")) for record in pulse]
    finite_times = [value for value in times if value is not None]
    monotonic = all(right > left for left, right in zip(finite_times, finite_times[1:]))
    stage_counts = {stage: len(rows) for stage, rows in stage_map.items()}
    reasons: list[str] = []
    if arm is None:
        reasons.append("ambiguous_or_missing_input_amplitude")
    if not all(count >= minimum_stage_samples for count in stage_counts.values()):
        reasons.append("insufficient_stage_samples")
    if applied_samples < minimum_stage_samples:
        reasons.append("insufficient_direct_input_delivery")
    if len(finite_times) < minimum_stage_samples or not monotonic:
        reasons.append("invalid_pulse_sim_time")
    if None in (pre_pitch, pre_q, pre_vs, pulse_yoke, pulse_pitch, pulse_q, post_vs):
        reasons.append("required_state_series_missing")
    input_delta = pulse_yoke if pulse_yoke is not None else None
    pitch_delta = pulse_pitch - pre_pitch if pulse_pitch is not None and pre_pitch is not None else None
    q_delta = pulse_q - pre_q if pulse_q is not None and pre_q is not None else None
    vs_delta_post = post_vs - pre_vs if post_vs is not None and pre_vs is not None else None
    signed_input_response = (
        arm == "zero"
        or (
            input_delta is not None
            and q_delta is not None
            and abs(input_delta) > 1e-6
            and input_delta * q_delta > 0.0
        )
    )
    if not signed_input_response:
        reasons.append("pitch_rate_response_not_signed_to_direct_input")
    return {
        "path": str(path),
        "arm": arm,
        "input_amplitude_ratio": amplitude,
        "stage_sample_counts": stage_counts,
        "direct_yoke_applied_samples": applied_samples,
        "pulse_sim_time_monotonic": monotonic,
        "response": {
            "pulse_yoke_ratio": pulse_yoke,
            "pitch_delta_deg": pitch_delta,
            "pitch_rate_delta_deg_s": q_delta,
            "vertical_speed_delta_post_mps": vs_delta_post,
            "pitch_response_delay_s": _response_delay_s(pulse, pre_pitch),
        },
        "timing_trace_eligible": not reasons,
        "rejection_reasons": reasons,
    }


def review_dynamic_response(
    traces: list[tuple[Path, list[dict[str, Any]]]], *, minimum_per_arm: int = 2, minimum_stage_samples: int = 5
) -> dict[str, Any]:
    """Aggregate matched trace checks without approving a dynamic plant fit."""

    rows = [review_trace(path, records, minimum_stage_samples=minimum_stage_samples) for path, records in traces]
    grouped = {arm: [row for row in rows if row["arm"] == arm] for arm in ARMS}
    reasons: list[str] = []
    for arm, arm_rows in grouped.items():
        if len(arm_rows) < minimum_per_arm:
            reasons.append(f"insufficient_{arm}_replicas")
        if any(not row["timing_trace_eligible"] for row in arm_rows):
            reasons.append(f"ineligible_{arm}_trace")
    signed_rows = grouped["negative"] + grouped["positive"]
    if signed_rows and not all(row["response"]["pitch_response_delay_s"] is not None for row in signed_rows):
        reasons.append("signed_pitch_delay_unresolved")
    arm_summary = {
        arm: {
            "count": len(arm_rows),
            "median_pitch_delay_s": _median(
                [
                    float(row["response"]["pitch_response_delay_s"])
                    for row in arm_rows
                    if row["response"]["pitch_response_delay_s"] is not None
                ]
            ),
            "median_pitch_delta_deg": _median(
                [
                    float(row["response"]["pitch_delta_deg"])
                    for row in arm_rows
                    if row["response"]["pitch_delta_deg"] is not None
                ]
            ),
        }
        for arm, arm_rows in grouped.items()
    }
    return {
        "schema_version": 1,
        "kind": "direct_yoke_dynamic_response_design_review",
        "minimum_replicas_per_arm": minimum_per_arm,
        "minimum_stage_samples": minimum_stage_samples,
        "traces": rows,
        "arm_summary": arm_summary,
        "dynamic_model_design_ready": not reasons,
        "causal_fit_allowed": False,
        "adaptive_vertical_gain_model_approved": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "rejection_reasons": reasons,
        "analysis_limit": (
            "This is a raw-trace timing and input-delivery review for offline model design only. "
            "It cannot authorize a causal plant fit, controller update, profile promotion, label, or neural control."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--minimum-per-arm", type=int, default=2)
    parser.add_argument("--minimum-stage-samples", type=int, default=5)
    args = parser.parse_args()
    if args.minimum_per_arm < 1 or args.minimum_stage_samples < 1:
        raise ValueError("minimum sample requirements must be positive")
    review = review_dynamic_response(
        [(path, load_records(path)) for path in args.ticks],
        minimum_per_arm=args.minimum_per_arm,
        minimum_stage_samples=args.minimum_stage_samples,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(review, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "design_ready": review["dynamic_model_design_ready"]}))


if __name__ == "__main__":
    main()
