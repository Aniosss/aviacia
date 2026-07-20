"""Approve only replicated inner-pitch evidence for a later vertical review.

This narrow receipt joins a signed three-arm sidestick experiment with the
unit-correct first-order fit.  It cannot approve a gain change, a training
label, a profile promotion, or live neural control.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def _read(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"Expected JSON object: {path}")
    return payload


def review_replicated_stationary_inner_pitch_fit(
    first_order: dict[str, Any], dynamic: dict[str, Any], signed: dict[str, Any]
) -> dict[str, Any]:
    """Create a fail-closed receipt for the inner-pitch evidence sub-gate."""
    checks = {
        "three_arm_replicated_first_order_fit": (
            first_order.get("offline_model_fit_review_passed") is True
            and first_order.get("replicas_provided", 0) >= 9
            and first_order.get("input_unit") == "sidestick_ratio"
        ),
        "direct_input_timing_delivered": dynamic.get("dynamic_model_design_ready") is True,
        "signed_pitch_and_vertical_response": signed.get("stationary_inner_pitch_model_review_ready") is True,
        "sidestick_units_preserved": (
            first_order.get("aggregate_model", {}).get("input_unit") == "sidestick_ratio"
            and "pulse_delta_coefficient_deg_s_per_sidestick_ratio"
            in first_order.get("aggregate_model", {})
        ),
    }
    blockers = [name for name, passed in checks.items() if not passed]
    approved = not blockers
    return {
        "schema_version": 1,
        "kind": "reviewed_replicated_stationary_inner_pitch_fit",
        "checks": checks,
        "replicated_stationary_model_fit_approved": approved,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "promotion_allowed": False,
        "rejection_reasons": blockers,
        "analysis_limit": (
            "This receipt approves only the replicated stationary inner-pitch evidence sub-gate. "
            "It does not identify the full vertical closed loop and cannot authorize a PID update, "
            "training label, profile promotion, live A/B, or neural control."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first-order", type=Path, required=True)
    parser.add_argument("--dynamic", type=Path, required=True)
    parser.add_argument("--signed", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = review_replicated_stationary_inner_pitch_fit(
        _read(args.first_order), _read(args.dynamic), _read(args.signed)
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "approved": report["replicated_stationary_model_fit_approved"]}))


if __name__ == "__main__":
    main()
