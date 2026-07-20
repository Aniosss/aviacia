"""Fail-closed review of paired direct-sidestick identification traces.

This consumes the descriptive output of ``summarize_system_id_pitch_pulses``.
It verifies that the bridge delivered the requested ratio pulse without trim,
checks the signed physical pitch response, and refuses a vertical-speed model
when descent trend or insufficient replication makes the signed VS response
ambiguous.  It never authorizes PID changes.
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


def _summary(values: list[float]) -> dict[str, float | int] | None:
    if not values:
        return None
    return {
        "count": len(values),
        "min": min(values),
        "median": float(statistics.median(values)),
        "max": max(values),
    }


def review_direct_yoke_summary(
    summary: dict[str, Any], *, min_per_sign: int = 2, min_control: int = 1
) -> dict[str, Any]:
    """Review paired direct-yoke traces without fitting a vertical plant model."""

    required = max(int(min_per_sign), 1)
    by_sign: dict[str, list[dict[str, Any]]] = {
        "negative": [],
        "control": [],
        "positive": [],
    }
    rejected = 0
    delivery_failures = 0
    pitch_sign_failures = 0
    for row in summary.get("runs", []):
        if not isinstance(row, dict) or row.get("input_unit") != "sidestick_ratio":
            rejected += 1
            continue
        pulse = _number(row.get("input_delta"))
        response = row.get("response")
        delivery = row.get("direct_yoke_delivery")
        if pulse is None or not isinstance(response, dict) or not isinstance(delivery, dict):
            rejected += 1
            continue
        applied = _number(delivery.get("applied_sample_count"))
        mode5 = _number(delivery.get("mode5_sample_count"))
        trim = _number(delivery.get("max_abs_trim_ratio"))
        pitch_delta = _number(response.get("pitch_delta_post_deg"))
        vs_delta = _number(response.get("vertical_speed_delta_post_mps"))
        delivery_ok = bool(applied and applied > 0 and mode5 and mode5 > 0 and trim is not None and trim <= 1e-6)
        if not delivery_ok:
            delivery_failures += 1
        is_control = abs(pulse) <= 1e-9
        pitch_sign_ok = is_control or (pitch_delta is not None and pitch_delta * pulse > 0.0)
        if not pitch_sign_ok:
            pitch_sign_failures += 1
        sign = "control" if is_control else ("negative" if pulse < 0.0 else "positive")
        by_sign[sign].append(
            {
                "pulse_ratio": pulse,
                "pitch_delta_post_deg": pitch_delta,
                "vertical_speed_delta_post_mps": vs_delta,
                "delivery_ok": delivery_ok,
                "pitch_sign_ok": pitch_sign_ok,
            }
        )

    reasons: list[str] = []
    if len(by_sign["negative"]) < required:
        reasons.append("insufficient_negative_direct_yoke_replicas")
    if len(by_sign["positive"]) < required:
        reasons.append("insufficient_positive_direct_yoke_replicas")
    required_control = max(int(min_control), 0)
    if len(by_sign["control"]) < required_control:
        reasons.append("insufficient_zero_input_control_replicas")
    if delivery_failures:
        reasons.append("direct_yoke_delivery_contract_failed")
    if pitch_sign_failures:
        reasons.append("signed_pitch_response_not_consistent")

    negative_vs = [row["vertical_speed_delta_post_mps"] for row in by_sign["negative"]]
    positive_vs = [row["vertical_speed_delta_post_mps"] for row in by_sign["positive"]]
    control_vs = [row["vertical_speed_delta_post_mps"] for row in by_sign["control"]]
    negative_vs = [value for value in negative_vs if value is not None]
    positive_vs = [value for value in positive_vs if value is not None]
    control_vs = [value for value in control_vs if value is not None]
    negative_vs_summary = _summary(negative_vs)
    positive_vs_summary = _summary(positive_vs)
    control_vs_summary = _summary(control_vs)
    vs_signed = False
    corrected_negative_vs = None
    corrected_positive_vs = None
    if negative_vs_summary is not None and positive_vs_summary is not None and control_vs_summary is not None:
        # Subtract the matched zero-input trajectory before evaluating the
        # signed response. This prevents a common descent or energy trend from
        # masquerading as a direct sidestick response.
        control_median = float(control_vs_summary["median"])
        corrected_negative_vs = float(negative_vs_summary["median"]) - control_median
        corrected_positive_vs = float(positive_vs_summary["median"]) - control_median
        vs_signed = (
            corrected_negative_vs < 0.0
            and corrected_positive_vs > 0.0
        )
        if not vs_signed:
            reasons.append("signed_vertical_speed_response_not_opposed")
    else:
        reasons.append("vertical_speed_response_missing")

    return {
        "schema_version": 1,
        "kind": "direct_yoke_signed_response_review",
        "minimum_replicas_per_sign": required,
        "minimum_zero_input_control_replicas": required_control,
        "input_delivery_rows_rejected": rejected,
        "negative": {
            "count": len(by_sign["negative"]),
            "pitch_delta_post_deg": _summary(
                [row["pitch_delta_post_deg"] for row in by_sign["negative"] if row["pitch_delta_post_deg"] is not None]
            ),
            "vertical_speed_delta_post_mps": negative_vs_summary,
        },
        "positive": {
            "count": len(by_sign["positive"]),
            "pitch_delta_post_deg": _summary(
                [row["pitch_delta_post_deg"] for row in by_sign["positive"] if row["pitch_delta_post_deg"] is not None]
            ),
            "vertical_speed_delta_post_mps": positive_vs_summary,
        },
        "zero_input_control": {
            "count": len(by_sign["control"]),
            "vertical_speed_delta_post_mps": control_vs_summary,
        },
        "control_corrected_vertical_speed_delta_post_mps": {
            "negative_median": corrected_negative_vs,
            "positive_median": corrected_positive_vs,
        },
        "direct_yoke_delivery_verified": delivery_failures == 0 and bool(by_sign["negative"] or by_sign["positive"]),
        "signed_pitch_response_consistent": pitch_sign_failures == 0 and bool(by_sign["negative"] and by_sign["positive"]),
        "signed_vertical_speed_response_opposed": vs_signed,
        "stationary_inner_pitch_model_review_ready": not reasons,
        "causal_vertical_speed_fit_allowed": False,
        "pid_retune_allowed": False,
        "rejection_reasons": reasons,
        "analysis_limit": (
            "This is a direct-input delivery and sign-consistency review, not a plant fit. "
            "A passing result still requires a separate offline model design review before any PID update."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-per-sign", type=int, default=2)
    parser.add_argument("--min-control", type=int, default=1)
    args = parser.parse_args()
    source = json.loads(args.summary.read_text(encoding="utf-8"))
    if not isinstance(source, dict):
        raise ValueError("summary must be a JSON object")
    report = review_direct_yoke_summary(
        source,
        min_per_sign=args.min_per_sign,
        min_control=args.min_control,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "stationary_inner_pitch_model_review_ready": report["stationary_inner_pitch_model_review_ready"]}))


if __name__ == "__main__":
    main()
