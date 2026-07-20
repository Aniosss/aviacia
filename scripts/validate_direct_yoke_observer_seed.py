"""Validate an offline direct-yoke observer seed on an independent triplet.

This is deliberately a measurement-consistency check.  It does not fit a new
plant, expose PID coefficients, or approve a controller/label update.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _branch(payload: dict[str, Any], arm: str) -> tuple[float | None, float | None]:
    branches = payload.get("branches")
    row = branches.get(arm) if isinstance(branches, dict) else None
    if not isinstance(row, dict):
        return None, None
    return (
        _number(row.get("local_pitch_rate_gain_deg_s_per_yoke_ratio")),
        _number(row.get("observed_pitch_delay_s")),
    )


def validate_observer_seed(
    seed: dict[str, Any], measurement: dict[str, Any], *, max_relative_gain_delta: float = 0.25,
    max_delay_delta_s: float = 0.25,
) -> dict[str, Any]:
    """Compare a fresh signed measurement with a frozen observer seed."""

    checks: dict[str, dict[str, float | bool | None]] = {}
    reasons: list[str] = []
    if seed.get("observer_seed_design_ready") is not True:
        reasons.append("seed_not_design_ready")
    if measurement.get("observer_seed_design_ready") is not True:
        reasons.append("measurement_not_design_ready")
    for arm in ("negative", "positive"):
        seed_gain, seed_delay = _branch(seed, arm)
        measured_gain, measured_delay = _branch(measurement, arm)
        gain_delta = (
            abs(measured_gain - seed_gain) / abs(seed_gain)
            if seed_gain is not None and measured_gain is not None and abs(seed_gain) > 1e-9
            else None
        )
        delay_delta = (
            abs(measured_delay - seed_delay)
            if seed_delay is not None and measured_delay is not None
            else None
        )
        gain_ok = gain_delta is not None and gain_delta <= max_relative_gain_delta
        delay_ok = delay_delta is not None and delay_delta <= max_delay_delta_s
        if not gain_ok:
            reasons.append(f"{arm}_gain_outside_tolerance")
        if not delay_ok:
            reasons.append(f"{arm}_delay_outside_tolerance")
        checks[arm] = {
            "seed_gain_deg_s_per_yoke_ratio": seed_gain,
            "measured_gain_deg_s_per_yoke_ratio": measured_gain,
            "relative_gain_delta": gain_delta,
            "gain_within_tolerance": gain_ok,
            "seed_delay_s": seed_delay,
            "measured_delay_s": measured_delay,
            "delay_delta_s": delay_delta,
            "delay_within_tolerance": delay_ok,
        }
    return {
        "schema_version": 1,
        "kind": "independent_direct_yoke_observer_seed_validation",
        "max_relative_gain_delta": max_relative_gain_delta,
        "max_delay_delta_s": max_delay_delta_s,
        "checks": checks,
        "observer_seed_validation_passed": not reasons,
        "causal_fit_allowed": False,
        "adaptive_vertical_gain_model_approved": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "rejection_reasons": sorted(set(reasons)),
        "analysis_limit": (
            "Independent consistency validation only. It cannot authorize a causal plant fit, "
            "PID update, profile promotion, training label, or neural control."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seed", type=Path)
    parser.add_argument("measurement", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--max-relative-gain-delta", type=float, default=0.25)
    parser.add_argument("--max-delay-delta-s", type=float, default=0.25)
    args = parser.parse_args()
    if args.max_relative_gain_delta < 0.0 or args.max_delay_delta_s < 0.0:
        raise ValueError("validation tolerances must be non-negative")
    seed = json.loads(args.seed.read_text(encoding="utf-8"))
    measurement = json.loads(args.measurement.read_text(encoding="utf-8"))
    result = validate_observer_seed(
        seed,
        measurement,
        max_relative_gain_delta=args.max_relative_gain_delta,
        max_delay_delta_s=args.max_delay_delta_s,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "passed": result["observer_seed_validation_passed"]}))


if __name__ == "__main__":
    main()
