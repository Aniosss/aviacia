"""Compare signed bounded pitch-pulse traces without promoting a PID change.

The normal controller stays active during these experiments.  Pairing otherwise
matched positive and negative held-demand pulses suppresses common trajectory
drift and verifies local input/attitude response symmetry.  It is still not a
stationary open-loop plant model and cannot authorize retuning or labels.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.analyze_system_id_pitch_ticks import analyze_records, load_records


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _active_record(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    for record in records:
        guidance = record.get("guidance")
        if isinstance(guidance, dict) and bool(guidance.get("system_id_pitch_pulse_active")):
            return record
    return None


def _context(records: list[dict[str, Any]]) -> dict[str, float | str | None]:
    record = _active_record(records)
    if record is None:
        return {"phase": None, "distance_to_threshold_m": None, "geometric_error_m": None}
    state = record.get("state") if isinstance(record.get("state"), dict) else {}
    guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
    return {
        "phase": str(record.get("phase")) if record.get("phase") is not None else None,
        "distance_to_threshold_m": _finite(state.get("distance_to_threshold_m")),
        "geometric_error_m": _finite(guidance.get("geometric_altitude_error_m")),
        "vertical_speed_mps": _finite(state.get("vertical_speed_mps")),
        "pitch_deg": _finite(state.get("pitch_deg")),
        "q_deg_s": _finite(state.get("q_deg_s")),
    }


def _difference(left: object, right: object) -> float | None:
    left_value = _finite(left)
    right_value = _finite(right)
    return None if left_value is None or right_value is None else left_value - right_value


def _within(value: float | None, limit: float) -> bool:
    return value is not None and abs(value) <= limit


def _single_eligible(report: dict[str, Any], *, expected_sign: int) -> tuple[bool, list[str]]:
    reasons: list[str] = []
    if report.get("pulse_observed") is not True:
        reasons.append("pulse_not_observed")
    if report.get("pulse_contiguous") is not True:
        reasons.append("pulse_not_contiguous")
    admission = report.get("quasi_stationary_admission")
    if not isinstance(admission, dict) or admission.get("within_limits_at_first_active_tick") is not True:
        reasons.append("quasi_stationary_admission_failed")
    amplitude = _finite(report.get("pulse_delta_requested_deg"))
    if amplitude is None or amplitude * expected_sign <= 0.0:
        reasons.append("pulse_sign_invalid")
    return not reasons, reasons


def analyze_pairs(
    positive_records: list[list[dict[str, Any]]],
    negative_records: list[list[dict[str, Any]]],
    *,
    max_context_distance_m: float = 120.0,
    max_context_geometric_error_m: float = 1.0,
    max_context_vs_mps: float = 0.15,
    max_context_pitch_deg: float = 0.15,
    min_q_contrast_deg_s: float = 0.01,
    min_pitch_contrast_deg: float = 0.01,
) -> dict[str, Any]:
    """Return a fail-closed local incremental contrast for matched signed pulses."""
    if len(positive_records) != len(negative_records):
        raise ValueError("positive and negative trace counts must match")
    if not positive_records:
        raise ValueError("at least one positive/negative trace pair is required")

    pairs: list[dict[str, Any]] = []
    for index, (positive, negative) in enumerate(zip(positive_records, negative_records), start=1):
        positive_report = analyze_records(positive, f"positive[{index}]")
        negative_report = analyze_records(negative, f"negative[{index}]")
        positive_ok, positive_reasons = _single_eligible(positive_report, expected_sign=1)
        negative_ok, negative_reasons = _single_eligible(negative_report, expected_sign=-1)
        positive_context = _context(positive)
        negative_context = _context(negative)
        context_delta = {
            key: _difference(positive_context.get(key), negative_context.get(key))
            for key in ("distance_to_threshold_m", "geometric_error_m", "vertical_speed_mps", "pitch_deg", "q_deg_s")
        }
        context_match = (
            positive_context.get("phase") == negative_context.get("phase")
            and _within(context_delta["distance_to_threshold_m"], max_context_distance_m)
            and _within(context_delta["geometric_error_m"], max_context_geometric_error_m)
            and _within(context_delta["vertical_speed_mps"], max_context_vs_mps)
            and _within(context_delta["pitch_deg"], max_context_pitch_deg)
        )
        positive_delta = positive_report.get("measured_delta", {})
        negative_delta = negative_report.get("measured_delta", {})
        response_contrast = {
            key: _difference(
                positive_delta.get(key) if isinstance(positive_delta, dict) else None,
                negative_delta.get(key) if isinstance(negative_delta, dict) else None,
            )
            for key in ("elevator_cmd_g", "yoke_pitch_ratio", "pitch_deg", "q_deg_s", "vertical_speed_mps")
        }
        input_contrast = _difference(
            (positive_report.get("pulse") or {}).get("elevator_cmd_g"),
            (negative_report.get("pulse") or {}).get("elevator_cmd_g"),
        )
        attitude_response_expected = (
            response_contrast["q_deg_s"] is not None
            and response_contrast["q_deg_s"] >= min_q_contrast_deg_s
            and response_contrast["pitch_deg"] is not None
            and response_contrast["pitch_deg"] >= min_pitch_contrast_deg
        )
        reasons = [*positive_reasons, *negative_reasons]
        if not context_match:
            reasons.append("operating_point_mismatch")
        if input_contrast is None or input_contrast <= 0.0:
            reasons.append("command_contrast_missing_or_wrong_sign")
        if not attitude_response_expected:
            reasons.append("attitude_response_missing_or_wrong_sign")
        pairs.append(
            {
                "pair_index": index,
                "positive": positive_report,
                "negative": negative_report,
                "positive_context": positive_context,
                "negative_context": negative_context,
                "context_delta": context_delta,
                "context_match": context_match,
                "input_contrast_elevator_cmd_g": input_contrast,
                "response_contrast": response_contrast,
                "attitude_response_expected_direction": attitude_response_expected,
                "eligible": not reasons,
                "rejection_reasons": reasons,
            }
        )

    eligible = all(pair["eligible"] for pair in pairs)
    return {
        "schema_version": 1,
        "kind": "paired_signed_controller_tick_pitch_pulse_analysis",
        "pair_count": len(pairs),
        "paired_incremental_contrast_valid": eligible,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": (
            "Matched signed pulses reduce common local trajectory drift and verify an incremental "
            "input-to-attitude contrast, but the aircraft remains in a closed-loop moving approach. "
            "This is not a stationary plant model, an optimizer input, or a PID-tuning label."
        ),
        "requirements": {
            "max_context_distance_m": max_context_distance_m,
            "max_context_geometric_error_m": max_context_geometric_error_m,
            "max_context_vs_mps": max_context_vs_mps,
            "max_context_pitch_deg": max_context_pitch_deg,
            "min_q_contrast_deg_s": min_q_contrast_deg_s,
            "min_pitch_contrast_deg": min_pitch_contrast_deg,
        },
        "pairs": pairs,
        "blockers": [
            "closed_loop_feedback_active",
            "nonstationary_geometric_intercept",
            "not_a_stationary_open_loop_plant_experiment",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--positive", type=Path, action="append", required=True)
    parser.add_argument("--negative", type=Path, action="append", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = analyze_pairs(
        [load_records(path) for path in args.positive],
        [load_records(path) for path in args.negative],
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["paired_incremental_contrast_valid"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
