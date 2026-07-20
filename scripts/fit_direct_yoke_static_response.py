"""Fit a bounded, control-corrected static direct-sidestick response offline.

The fit consumes the descriptive direct-yoke pulse summary. It estimates the
local signed sensitivity around the measured INTERCEPT operating point after
subtracting zero-input controls. It is observer-seed evidence only and never
authorizes a PID change, label, baseline update, or live controller switch.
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


def _median(values: list[float]) -> float | None:
    return float(statistics.median(values)) if values else None


def fit_static_response(summary: dict[str, Any], *, min_per_arm: int = 2) -> dict[str, Any]:
    """Return a fail-closed static response estimate from signed pulse rows."""

    required = max(int(min_per_arm), 1)
    arms: dict[str, list[dict[str, float]]] = {"negative": [], "zero": [], "positive": []}
    rejected = 0
    for row in summary.get("runs", []):
        if not isinstance(row, dict) or row.get("input_unit") != "sidestick_ratio":
            rejected += 1
            continue
        response = row.get("response")
        delivery = row.get("direct_yoke_delivery")
        input_ratio = _number(row.get("input_delta"))
        if not isinstance(response, dict) or not isinstance(delivery, dict) or input_ratio is None:
            rejected += 1
            continue
        pitch = _number(response.get("pitch_delta_post_deg"))
        vs = _number(response.get("vertical_speed_delta_post_mps"))
        applied = _number(delivery.get("applied_sample_count"))
        trim = _number(delivery.get("max_abs_trim_ratio"))
        if pitch is None or vs is None or applied is None or applied <= 0 or trim is None or trim > 1e-6:
            rejected += 1
            continue
        arm = "zero" if abs(input_ratio) <= 1e-9 else ("negative" if input_ratio < 0.0 else "positive")
        arms[arm].append({"input_ratio": input_ratio, "pitch_delta_deg": pitch, "vs_delta_mps": vs})

    reasons: list[str] = []
    for arm in ("negative", "zero", "positive"):
        if len(arms[arm]) < required:
            reasons.append(f"insufficient_{arm}_arm_replicas")
    zero_pitch = _median([row["pitch_delta_deg"] for row in arms["zero"]])
    zero_vs = _median([row["vs_delta_mps"] for row in arms["zero"]])
    negative_input = _median([row["input_ratio"] for row in arms["negative"]])
    positive_input = _median([row["input_ratio"] for row in arms["positive"]])
    pitch_gain = None
    vs_gain = None
    corrected: dict[str, dict[str, float] | None] = {"negative": None, "positive": None}
    if None not in (zero_pitch, zero_vs, negative_input, positive_input):
        denominator = float(positive_input) - float(negative_input)
        if denominator <= 1e-9:
            reasons.append("non_separated_signed_inputs")
        else:
            negative_pitch = _median([row["pitch_delta_deg"] for row in arms["negative"]])
            positive_pitch = _median([row["pitch_delta_deg"] for row in arms["positive"]])
            negative_vs = _median([row["vs_delta_mps"] for row in arms["negative"]])
            positive_vs = _median([row["vs_delta_mps"] for row in arms["positive"]])
            if None in (negative_pitch, positive_pitch, negative_vs, positive_vs):
                reasons.append("response_missing")
            else:
                corrected["negative"] = {
                    "pitch_delta_deg": float(negative_pitch) - float(zero_pitch),
                    "vs_delta_mps": float(negative_vs) - float(zero_vs),
                }
                corrected["positive"] = {
                    "pitch_delta_deg": float(positive_pitch) - float(zero_pitch),
                    "vs_delta_mps": float(positive_vs) - float(zero_vs),
                }
                pitch_gain = (
                    corrected["positive"]["pitch_delta_deg"] - corrected["negative"]["pitch_delta_deg"]
                ) / denominator
                vs_gain = (
                    corrected["positive"]["vs_delta_mps"] - corrected["negative"]["vs_delta_mps"]
                ) / denominator
                if not (corrected["negative"]["pitch_delta_deg"] < 0.0 < corrected["positive"]["pitch_delta_deg"]):
                    reasons.append("pitch_response_not_signed")
                if not (corrected["negative"]["vs_delta_mps"] < 0.0 < corrected["positive"]["vs_delta_mps"]):
                    reasons.append("vertical_speed_response_not_signed")
    else:
        reasons.append("control_or_signed_input_missing")

    return {
        "schema_version": 1,
        "kind": "offline_direct_yoke_static_response_review",
        "model_role": "observer_seed_only_not_a_controller_config",
        "minimum_replicas_per_arm": required,
        "replica_counts": {arm: len(rows) for arm, rows in arms.items()},
        "input_rows_rejected": rejected,
        "zero_input_baseline": {"pitch_delta_deg": zero_pitch, "vs_delta_mps": zero_vs},
        "control_corrected_median_response": corrected,
        "local_signed_gain": {
            "pitch_deg_per_yoke_ratio": pitch_gain,
            "vertical_speed_mps_per_yoke_ratio": vs_gain,
        },
        "offline_static_response_review_passed": not reasons,
        "rejection_reasons": reasons,
        "causal_fit_allowed": False,
        "adaptive_vertical_gain_model_approved": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "analysis_limit": (
            "This local static estimate is a control-corrected observer seed, not a dynamic plant model. "
            "It cannot authorize PID changes, labels, baseline promotion, neural control, or live A/B."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-per-arm", type=int, default=2)
    args = parser.parse_args()
    summary = json.loads(args.summary.read_text(encoding="utf-8"))
    if not isinstance(summary, dict):
        raise ValueError("summary must be a JSON object")
    result = fit_static_response(summary, min_per_arm=args.min_per_arm)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "review_passed": result["offline_static_response_review_passed"]}))


if __name__ == "__main__":
    main()
