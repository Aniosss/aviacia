"""Measure whether a stationary pitch-pulse trace contains usable VS excitation.

The existing reduced-order review identifies pitch-rate response. This companion
analysis deliberately stops short of fitting a VS plant: it first checks whether
the short, bounded pulse or its pre-declared held response tail moves vertical
speed farther than the held pre-pulse variation on every independent replica.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any

try:
    from scripts.analyze_stationary_system_id import analyze_records, load_records
except ModuleNotFoundError:  # Direct `python scripts/...` execution on Windows.
    from analyze_stationary_system_id import analyze_records, load_records


_STAGES = ("prehold", "pulse", "posthold")


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _stage_values(records: list[dict[str, Any]], stage: str, field: str) -> list[float]:
    values: list[float] = []
    for record in records:
        guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
        if guidance.get("system_id_pitch_pulse_experiment_stage") != stage:
            continue
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        value = _number(state.get(field))
        if value is not None:
            values.append(value)
    return values


def _median(values: list[float]) -> float | None:
    return float(statistics.median(values)) if values else None


def _span(values: list[float]) -> float | None:
    return max(values) - min(values) if values else None


def analyze_traces(traces: list[tuple[Path, list[dict[str, Any]]]], *, min_replicas: int = 3) -> dict[str, Any]:
    """Return fail-closed observability evidence for a later VS-model review."""
    replica_results: list[dict[str, Any]] = []
    rejection_reasons: list[str] = []
    for path, records in traces:
        stationary = analyze_records(records)
        stage_vs = {stage: _stage_values(records, stage, "vertical_speed_mps") for stage in _STAGES}
        stage_q = {stage: _stage_values(records, stage, "q_deg_s") for stage in _STAGES}
        medians = {stage: _median(values) for stage, values in stage_vs.items()}
        prehold_span = _span(stage_vs["prehold"])
        pulse_delta = (
            medians["pulse"] - medians["prehold"]
            if medians["pulse"] is not None and medians["prehold"] is not None
            else None
        )
        post_delta = (
            medians["posthold"] - medians["prehold"]
            if medians["posthold"] is not None and medians["prehold"] is not None
            else None
        )
        pulse_amplitudes = [
            _number((record.get("guidance") if isinstance(record.get("guidance"), dict) else {}).get("system_id_pitch_pulse_delta_deg"))
            for record in records
            if (record.get("guidance") if isinstance(record.get("guidance"), dict) else {}).get("system_id_pitch_pulse_experiment_stage") == "pulse"
        ]
        finite_amplitudes = [value for value in pulse_amplitudes if value is not None]
        pulse_amplitude = _median(finite_amplitudes)
        response_candidates = {
            "pulse": pulse_delta,
            "posthold": post_delta,
        }
        signed_candidates = {
            stage: delta
            for stage, delta in response_candidates.items()
            if pulse_amplitude is not None and delta is not None and pulse_amplitude * delta > 0.0
        }
        response_stage = (
            max(signed_candidates, key=lambda stage: abs(signed_candidates[stage]))
            if signed_candidates
            else None
        )
        response_delta = signed_candidates.get(response_stage) if response_stage is not None else None
        response_signal_to_prehold_span = (
            abs(response_delta) / prehold_span
            if response_delta is not None and prehold_span is not None and prehold_span > 1e-9
            else None
        )
        pulse_signal_to_prehold_span = (
            abs(pulse_delta) / prehold_span
            if pulse_delta is not None and prehold_span is not None and prehold_span > 1e-9
            else None
        )
        expected_sink_direction = response_delta is not None
        # Negative pitch pulse should cause more negative VS; the product is positive for both signs.
        trace_reasons = list(stationary["rejection_reasons"])
        if prehold_span is None or (pulse_delta is None and post_delta is None):
            trace_reasons.append("vertical_speed_stage_data_missing")
        elif response_signal_to_prehold_span is None or response_signal_to_prehold_span < 2.0:
            trace_reasons.append("vertical_speed_pulse_not_separated_from_prehold_variation")
        if not expected_sink_direction:
            trace_reasons.append("vertical_speed_response_wrong_or_unresolved_sign")
        if trace_reasons:
            rejection_reasons.append(f"trace_rejected:{path.name}")
        replica_results.append(
            {
                "path": str(path),
                "stationary_trace_eligible": stationary["stationary_reduced_order_trace_eligible"],
                "vertical_speed_stage_medians_mps": medians,
                "vertical_speed_prehold_span_mps": prehold_span,
                "vertical_speed_pulse_minus_prehold_mps": pulse_delta,
                "vertical_speed_posthold_minus_prehold_mps": post_delta,
                "vertical_speed_response_minus_prehold_mps": response_delta,
                "vertical_speed_response_stage": response_stage,
                "pulse_delta_deg": pulse_amplitude,
                "q_stage_medians_deg_s": {stage: _median(values) for stage, values in stage_q.items()},
                "signal_to_prehold_span": response_signal_to_prehold_span,
                "pulse_signal_to_prehold_span": pulse_signal_to_prehold_span,
                "expected_sink_direction": expected_sink_direction,
                "eligible_for_later_vs_model_review": not trace_reasons,
                "rejection_reasons": trace_reasons,
            }
        )

    if len(traces) < max(int(min_replicas), 1):
        rejection_reasons.append("insufficient_replicas")
    return {
        "schema_version": 1,
        "kind": "stationary_pitch_pulse_vertical_speed_observability_review",
        "replicas_required": max(int(min_replicas), 1),
        "replicas_provided": len(traces),
        "replicas": replica_results,
        "vertical_speed_observable_for_model_review": not rejection_reasons,
        "rejection_reasons": rejection_reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": (
            "This only tests excitation against held pre-pulse variation. Even a positive result requires "
            "a separate closed-loop model review and never authorizes a PID change or live switch."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-replicas", type=int, default=3)
    args = parser.parse_args()
    report = analyze_traces(
        [(path, load_records(path)) for path in args.ticks], min_replicas=args.min_replicas
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "vertical_speed_observable_for_model_review": report["vertical_speed_observable_for_model_review"]}))


if __name__ == "__main__":
    main()
