"""Review signed VS-pulse evidence before any local linear model is considered.

This is deliberately a *review*, not a plant identifier.  It accepts only the
read-only observability report, verifies that enough eligible traces exist on
both pulse signs, and compares their delayed VS gains.  Non-overlapping signed
gain intervals are evidence of a closed-loop/nonlinear operating point; they
fail closed rather than being averaged into a misleading single gain.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _summary(gains: list[float]) -> dict[str, float | int] | None:
    if not gains:
        return None
    return {
        "count": len(gains),
        "min_mps_per_deg": min(gains),
        "median_mps_per_deg": float(statistics.median(gains)),
        "max_mps_per_deg": max(gains),
    }


def review_observability(report: dict[str, Any], *, min_per_sign: int = 2) -> dict[str, Any]:
    """Return an offline-only symmetry review for signed delayed VS response."""

    negative_gains: list[float] = []
    positive_gains: list[float] = []
    rejected_rows = 0
    for row in report.get("replicas", []):
        if not isinstance(row, dict) or not row.get("eligible_for_later_vs_model_review"):
            rejected_rows += 1
            continue
        pulse = _number(row.get("pulse_delta_deg"))
        response = _number(row.get("vertical_speed_response_minus_prehold_mps"))
        if pulse is None or response is None or abs(pulse) <= 1e-9:
            rejected_rows += 1
            continue
        gain = response / pulse
        if not math.isfinite(gain) or gain <= 0.0:
            rejected_rows += 1
            continue
        if pulse < 0.0:
            negative_gains.append(gain)
        else:
            positive_gains.append(gain)

    negative = _summary(negative_gains)
    positive = _summary(positive_gains)
    reasons: list[str] = []
    required = max(int(min_per_sign), 1)
    if len(negative_gains) < required:
        reasons.append("insufficient_negative_signed_replicas")
    if len(positive_gains) < required:
        reasons.append("insufficient_positive_signed_replicas")

    intervals_overlap = False
    if negative is not None and positive is not None:
        intervals_overlap = max(negative["min_mps_per_deg"], positive["min_mps_per_deg"]) <= min(
            negative["max_mps_per_deg"], positive["max_mps_per_deg"]
        )
        if not intervals_overlap:
            reasons.append("signed_gain_intervals_do_not_overlap")

    return {
        "schema_version": 1,
        "kind": "signed_vertical_speed_response_symmetry_review",
        "source_observability_passed": report.get("vertical_speed_observable_for_model_review") is True,
        "minimum_eligible_replicas_per_sign": required,
        "eligible_rows_rejected_by_review": rejected_rows,
        "negative_pulse_gain_summary": negative,
        "positive_pulse_gain_summary": positive,
        "signed_gain_intervals_overlap": intervals_overlap,
        "single_symmetric_linear_model_supported": not reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "rejection_reasons": reasons,
        "analysis_limit": (
            "This compares signed closed-loop response only. Even an overlapping result would require a separate "
            "offline model design review; it never authorizes a PID update, profile promotion, or live switch."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observability_report", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--min-per-sign", type=int, default=2)
    args = parser.parse_args()
    source = json.loads(args.observability_report.read_text(encoding="utf-8"))
    if not isinstance(source, dict):
        raise ValueError("observability report must be a JSON object")
    review = review_observability(source, min_per_sign=args.min_per_sign)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(review, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "out": str(args.out),
                "single_symmetric_linear_model_supported": review["single_symmetric_linear_model_supported"],
            }
        )
    )


if __name__ == "__main__":
    main()
