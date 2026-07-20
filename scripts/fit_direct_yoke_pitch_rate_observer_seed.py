"""Build a bounded offline observer seed from a direct-yoke timing review.

The seed estimates only local sign-dependent sidestick-to-pitch-rate response
around one measured level-INTERCEPT operating point. It is not a causal model
fit and is deliberately unusable as a controller configuration.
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


def fit_pitch_rate_observer_seed(review: dict[str, Any], *, minimum_per_arm: int = 2) -> dict[str, Any]:
    """Return a descriptive signed observer seed, never a controller fit."""

    traces = review.get("traces") if isinstance(review.get("traces"), list) else []
    grouped: dict[str, list[dict[str, float]]] = {"negative": [], "zero": [], "positive": []}
    rejected = 0
    for row in traces:
        if not isinstance(row, dict) or row.get("timing_trace_eligible") is not True:
            rejected += 1
            continue
        arm = str(row.get("arm") or "")
        response = row.get("response")
        input_ratio = _number(response.get("pulse_yoke_ratio")) if isinstance(response, dict) else None
        q_delta = _number(response.get("pitch_rate_delta_deg_s")) if isinstance(response, dict) else None
        delay = _number(response.get("pitch_response_delay_s")) if isinstance(response, dict) else None
        if arm not in grouped or input_ratio is None or q_delta is None or delay is None:
            rejected += 1
            continue
        grouped[arm].append({"input_ratio": input_ratio, "q_delta_deg_s": q_delta, "pitch_delay_s": delay})

    reasons: list[str] = []
    for arm in grouped:
        if len(grouped[arm]) < max(1, int(minimum_per_arm)):
            reasons.append(f"insufficient_{arm}_replicas")
    zero_q = _median([row["q_delta_deg_s"] for row in grouped["zero"]])
    branches: dict[str, dict[str, float | None]] = {}
    for arm in ("negative", "positive"):
        input_ratio = _median([row["input_ratio"] for row in grouped[arm]])
        q_delta = _median([row["q_delta_deg_s"] for row in grouped[arm]])
        delay = _median([row["pitch_delay_s"] for row in grouped[arm]])
        corrected_q = q_delta - zero_q if q_delta is not None and zero_q is not None else None
        gain = corrected_q / input_ratio if corrected_q is not None and input_ratio is not None and abs(input_ratio) > 1e-9 else None
        if gain is None or gain <= 0.0:
            reasons.append(f"nonphysical_{arm}_pitch_rate_gain")
        branches[arm] = {
            "input_ratio": input_ratio,
            "control_corrected_pitch_rate_delta_deg_s": corrected_q,
            "local_pitch_rate_gain_deg_s_per_yoke_ratio": gain,
            "observed_pitch_delay_s": delay,
        }

    return {
        "schema_version": 1,
        "kind": "offline_sign_dependent_pitch_rate_observer_seed",
        "model_role": "observer_seed_only_not_a_controller_config",
        "source_review_kind": review.get("kind"),
        "minimum_replicas_per_arm": max(1, int(minimum_per_arm)),
        "replica_counts": {arm: len(rows) for arm, rows in grouped.items()},
        "rejected_trace_count": rejected,
        "zero_input_pitch_rate_delta_deg_s": zero_q,
        "branches": branches,
        "observer_seed_design_ready": not reasons,
        "causal_fit_allowed": False,
        "adaptive_vertical_gain_model_approved": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "rejection_reasons": sorted(set(reasons)),
        "analysis_limit": (
            "This sign-dependent local response seed is for a future offline observer validation only. "
            "It cannot authorize a causal plant fit, PID update, profile promotion, label, or neural control."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("review", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--minimum-per-arm", type=int, default=2)
    args = parser.parse_args()
    review = json.loads(args.review.read_text(encoding="utf-8"))
    if not isinstance(review, dict):
        raise ValueError("review must be a JSON object")
    result = fit_pitch_rate_observer_seed(review, minimum_per_arm=args.minimum_per_arm)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "design_ready": result["observer_seed_design_ready"]}))


if __name__ == "__main__":
    main()
