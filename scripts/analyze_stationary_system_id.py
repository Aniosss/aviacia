"""Fail-closed analysis for a bounded stationary reduced-order pitch trace.

The trace is only eligible as input to a later offline reduced-order model. It
never authorizes a PID change, K-label, baseline update, or live switching.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


STAGES = ("prehold", "pulse", "posthold")


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _guidance(record: dict[str, Any]) -> dict[str, Any]:
    payload = record.get("guidance")
    return payload if isinstance(payload, dict) else {}


def _state(record: dict[str, Any]) -> dict[str, Any]:
    payload = record.get("state")
    return payload if isinstance(payload, dict) else {}


def _contiguous(indices: list[int]) -> bool:
    return bool(indices) and all(right == left + 1 for left, right in zip(indices, indices[1:]))


def _stage_indices(records: list[dict[str, Any]], stage: str) -> list[int]:
    return [
        index
        for index, record in enumerate(records)
        if _guidance(record).get("system_id_pitch_pulse_experiment_stage") == stage
    ]


def _window_summary(records: list[dict[str, Any]]) -> dict[str, float | int | None]:
    def bounds(section: str, key: str) -> tuple[float | None, float | None]:
        values = [
            _finite((record.get(section) if isinstance(record.get(section), dict) else {}).get(key))
            for record in records
        ]
        finite = [value for value in values if value is not None]
        return (min(finite), max(finite)) if finite else (None, None)

    vs_low, vs_high = bounds("state", "vertical_speed_mps")
    pitch_low, pitch_high = bounds("state", "pitch_deg")
    return {
        "sample_count": len(records),
        "vertical_speed_min_mps": vs_low,
        "vertical_speed_max_mps": vs_high,
        "pitch_min_deg": pitch_low,
        "pitch_max_deg": pitch_high,
    }


def analyze_records(records: list[dict[str, Any]], *, min_samples_per_stage: int = 5) -> dict[str, Any]:
    reasons: list[str] = []
    stage_rows: dict[str, list[dict[str, Any]]] = {}
    stage_indices: dict[str, list[int]] = {}
    for stage in STAGES:
        indices = _stage_indices(records, stage)
        stage_indices[stage] = indices
        stage_rows[stage] = [records[index] for index in indices]
        if len(indices) < min_samples_per_stage:
            reasons.append(f"{stage}_insufficient_samples")
        elif not _contiguous(indices):
            reasons.append(f"{stage}_noncontiguous")

    ordered_starts = [indices[0] for indices in stage_indices.values() if indices]
    if len(ordered_starts) == len(STAGES) and ordered_starts != sorted(ordered_starts):
        reasons.append("stage_order_invalid")

    window_indices = sorted(index for indices in stage_indices.values() for index in indices)
    window = [records[index] for index in window_indices]
    if not _contiguous(window_indices):
        reasons.append("measurement_window_noncontiguous")
    direct_yoke_window = [
        bool(_guidance(record).get("system_id_direct_yoke_pulse_window_requested"))
        for record in window
    ]
    uses_direct_yoke = bool(window) and all(direct_yoke_window)
    held_key = (
        "system_id_direct_yoke_base_held"
        if uses_direct_yoke
        else "system_id_pitch_pulse_base_demand_held"
    )
    base_key = (
        "system_id_direct_yoke_base_ratio"
        if uses_direct_yoke
        else "system_id_pitch_pulse_base_command_deg"
    )
    held = [bool(_guidance(record).get(held_key)) for record in window]
    if not window or not all(held):
        reasons.append("base_demand_not_held_for_full_window")
    base_commands = [
        _finite(_guidance(record).get(base_key))
        for record in window
    ]
    finite_base_commands = [value for value in base_commands if value is not None]
    if len(finite_base_commands) != len(window):
        reasons.append("base_command_missing")
    elif finite_base_commands and max(finite_base_commands) - min(finite_base_commands) > 1e-9:
        reasons.append("base_command_changed")

    pulse_rows = stage_rows["pulse"]
    if pulse_rows and not all(bool(_guidance(record).get("system_id_pitch_pulse_active")) for record in pulse_rows):
        reasons.append("pulse_stage_not_active")
    pulse_has_nonzero_delta = any(
        abs(_finite(_guidance(record).get("system_id_pitch_pulse_delta_deg")) or 0.0) > 1e-9
        for record in pulse_rows
    )
    # A matched direct-yoke zero arm deliberately has no excitation.  Admit it
    # only when the manual-test input was explicitly delivered for every pulse
    # tick, so an absent command cannot masquerade as a zero-input control.
    direct_yoke_zero_control = bool(pulse_rows) and uses_direct_yoke and all(
        bool(_guidance(record).get("system_id_direct_yoke_pulse_applied"))
        and (amplitude := _finite(_guidance(record).get("system_id_direct_yoke_pulse_amplitude_ratio"))) is not None
        and abs(amplitude) <= 1e-9
        for record in pulse_rows
    )
    if pulse_rows and not pulse_has_nonzero_delta and not direct_yoke_zero_control:
        reasons.append("pulse_delta_missing")
    if any(record.get("phase") == "ABORT" for record in window):
        reasons.append("abort_phase_observed")
    if any(_guidance(record).get("system_id_pitch_pulse_reason") == "interrupted" for record in window):
        reasons.append("safety_envelope_interrupted")

    pre_rows = stage_rows["prehold"]
    for record in pre_rows:
        guidance = _guidance(record)
        state = _state(record)
        target_vs_error = _finite(guidance.get("system_id_pitch_pulse_target_vs_error_mps"))
        target_vs_limit = _finite(guidance.get("system_id_pitch_pulse_max_abs_target_vs_error_mps"))
        vertical_accel = _finite(guidance.get("system_id_pitch_pulse_vertical_accel_mps2"))
        vertical_accel_limit = _finite(guidance.get("system_id_pitch_pulse_max_abs_vs_accel_mps2"))
        pitch_rate = _finite(state.get("q_deg_s"))
        pitch_rate_limit = _finite(guidance.get("system_id_pitch_pulse_max_abs_pitch_rate_deg_s"))
        if None in (target_vs_error, target_vs_limit, vertical_accel, vertical_accel_limit, pitch_rate, pitch_rate_limit):
            reasons.append("prehold_stationarity_missing")
            break
        if (
            abs(target_vs_error) > target_vs_limit
            or abs(vertical_accel) > vertical_accel_limit
            or abs(pitch_rate) > pitch_rate_limit
        ):
            reasons.append("prehold_stationarity_failed")
            break

        geometric_error_rate_limit = _finite(
            guidance.get("system_id_pitch_pulse_max_abs_geometric_error_rate_mps")
        )
        if geometric_error_rate_limit is not None:
            geometric_error_rate = _finite(
                guidance.get("system_id_pitch_pulse_geometric_error_rate_mps")
            )
            if geometric_error_rate is None:
                reasons.append("prehold_geometric_error_rate_missing")
                break
            if abs(geometric_error_rate) > geometric_error_rate_limit:
                reasons.append("prehold_geometric_error_rate_failed")
                break

    summaries = {stage: _window_summary(rows) for stage, rows in stage_rows.items()}
    return {
        "schema_version": 1,
        "kind": "stationary_reduced_order_pitch_trace_analysis",
        "record_count": len(records),
        "min_samples_per_stage": min_samples_per_stage,
        "stage_indices": stage_indices,
        "stage_summaries": summaries,
        "base_input_kind": "direct_yoke_ratio" if uses_direct_yoke else "pitch_command_deg",
        "base_command_deg": finite_base_commands[0] if finite_base_commands and not uses_direct_yoke else None,
        "base_yoke_ratio": finite_base_commands[0] if finite_base_commands and uses_direct_yoke else None,
        "stationary_reduced_order_trace_eligible": not reasons,
        "rejection_reasons": reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": (
            "One eligible trace is only an input to a later replicated offline reduced-order "
            "model. It cannot authorize a PID/K change, label, baseline update, or live switch."
        ),
        "next_gate": "Require at least three independent eligible replicas and a separate offline model-fit review.",
    }


def load_records(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            payload = json.loads(line)
            if isinstance(payload, dict):
                rows.append(payload)
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-samples-per-stage", type=int, default=5)
    args = parser.parse_args()
    report = analyze_records(load_records(args.ticks), min_samples_per_stage=max(args.min_samples_per_stage, 1))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
