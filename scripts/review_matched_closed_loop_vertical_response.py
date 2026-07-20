"""Review matched closed-loop vertical pulses for bounded profile screening.

This is deliberately a narrow evidence gate.  It may authorize a predeclared
shared engine/stabilizer candidate screen, but it never turns a moving
closed-loop trace into a PID label, a retune instruction, or neural control.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PAIRED = ROOT / "runs" / "g053_closed_loop_energy_triplet_three_replicas_pilot_live_20260719" / "paired_signed_analysis.json"
DEFAULT_STRICT = ROOT / "runs" / "g053_closed_loop_energy_triplet_three_replicas_pilot_live_20260719" / "strict_sweep_contract.json"
DEFAULT_NORMAL = ROOT / "runs" / "g034_normal_approach_vertical_stability_review_20260719.json"
DEFAULT_INNER = ROOT / "runs" / "g032_replicated_stationary_inner_pitch_fit_review_20260719.json"
DEFAULT_OUT = ROOT / "runs" / "g055_reviewed_closed_loop_vertical_response_20260719.json"


def _read(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"expected JSON object: {path}")
    return payload


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _range(pairs: list[dict[str, Any]], field: str) -> list[float] | None:
    values: list[float] = []
    for pair in pairs:
        response = pair.get("response_contrast")
        value = _finite(response.get(field)) if isinstance(response, dict) else None
        if value is None:
            return None
        values.append(value)
    return [min(values), max(values)] if values else None


def _zero_control_checks(
    zero_reports: list[dict[str, Any]] | None,
    *,
    minimum_replicas: int,
) -> tuple[dict[str, Any], bool]:
    """Validate the predeclared zero-input arm without treating it as a response."""
    reports = [report for report in (zero_reports or []) if isinstance(report, dict)]
    admitted = [
        report
        for report in reports
        if report.get("pulse_observed") is True
        and report.get("pulse_contiguous") is True
        and _finite(report.get("pulse_delta_requested_deg")) == 0.0
        and isinstance(report.get("quasi_stationary_admission"), dict)
        and report["quasi_stationary_admission"].get("within_limits_at_first_active_tick") is True
    ]
    complete = len(admitted) >= max(1, minimum_replicas)
    return (
        {
            "required_replicas": max(1, minimum_replicas),
            "provided_replicas": len(reports),
            "admitted_replicas": len(admitted),
            "all_required_zero_controls_admitted": complete,
        },
        complete,
    )


def review_matched_closed_loop_vertical_response(
    paired: dict[str, Any],
    strict: dict[str, Any],
    normal: dict[str, Any],
    inner: dict[str, Any],
    zero_reports: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Return a fail-closed, reproducible approval for one narrow live screen."""
    pairs = [pair for pair in paired.get("pairs", []) if isinstance(pair, dict)]
    zero_control, zero_control_ok = _zero_control_checks(zero_reports, minimum_replicas=3)
    pair_checks = {
        "three_matched_signed_pairs": len(pairs) >= 3,
        "three_matched_zero_input_controls": zero_control_ok,
        "paired_incremental_contrast_valid": paired.get("paired_incremental_contrast_valid") is True,
        "quasi_stationary_admission_for_each_pair": bool(pairs) and all(
            isinstance(pair.get("positive"), dict)
            and isinstance(pair.get("negative"), dict)
            and (pair["positive"].get("quasi_stationary_admission") or {}).get("within_limits_at_first_active_tick") is True
            and (pair["negative"].get("quasi_stationary_admission") or {}).get("within_limits_at_first_active_tick") is True
            for pair in pairs
        ),
        "operating_point_match_for_each_pair": bool(pairs) and all(pair.get("context_match") is True for pair in pairs),
        "expected_pitch_and_q_response_for_each_pair": bool(pairs) and all(
            pair.get("attitude_response_expected_direction") is True for pair in pairs
        ),
    }
    runtime_checks = {
        "strict_transaction_completed": strict.get("ok") is True and strict.get("sweep_returncode") == 0,
        "runtime_restored": strict.get("runtime_profile_restored") is True,
        "runtime_reload_restored": strict.get("reload_after_restore_returncode") == 0,
    }
    independent_checks = {
        "vertical_oscillation_screen_separately_passed": normal.get("vertical_oscillation_resolved") is True,
        "replicated_stationary_inner_pitch_fit_separately_passed": inner.get("replicated_stationary_model_fit_approved") is True,
    }
    review_checks = {**pair_checks, **runtime_checks, **independent_checks}
    approved = all(review_checks.values())
    return {
        "schema_version": 1,
        "kind": "reviewed_closed_loop_vertical_response_model",
        "purpose": "shared_fault_pid_profile_screening_only",
        "sources": {
            "paired_signed_analysis": paired.get("source", "provided paired signed analysis"),
            "strict_sweep_contract": strict.get("kind"),
            "normal_vertical_stability": normal.get("kind"),
            "replicated_stationary_inner_pitch": inner.get("kind"),
        },
        "measurement_contract": {
            "minimum_matched_pairs": 3,
            "minimum_zero_input_controls": 3,
            "full_active_pulse_energy_delivery": pair_checks["paired_incremental_contrast_valid"],
            "current_tick_admission_enforced": pair_checks["quasi_stationary_admission_for_each_pair"],
            "runtime_restored": runtime_checks["runtime_restored"],
            "xplane_reboot": False,
        },
        "zero_input_control": zero_control,
        "review_checks": review_checks,
        "observed_signed_response": {
            "pitch_contrast_deg_range": _range(pairs, "pitch_deg"),
            "q_contrast_deg_s_range": _range(pairs, "q_deg_s"),
            "vertical_speed_contrast_mps_range": _range(pairs, "vertical_speed_mps"),
        },
        "adaptive_vertical_gain_model_approved": approved,
        "approval_scope": (
            "permits_predeclared_shared_engine_and_stabilizer_PID_profile_screening_and_three_replica_acceptance_only"
            if approved else "no_live_engine_or_stabilizer_PID_profile_screening"
        ),
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "neural_control_allowed": False,
        "per_scenario_pid_allowed": False,
        "rejection_reasons": [name for name, passed in review_checks.items() if not passed],
        "limits": [
            "This is a local closed-loop response receipt, not an open-loop aircraft plant model.",
            "It cannot create per-scenario PID gains, Pilot40 labels, or neural targets.",
            "All profile changes remain shared fault-group candidates and require staged screening plus strict 1x three-replica acceptance.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--paired", type=Path, default=DEFAULT_PAIRED)
    parser.add_argument("--strict", type=Path, default=DEFAULT_STRICT)
    parser.add_argument("--normal", type=Path, default=DEFAULT_NORMAL)
    parser.add_argument("--inner", type=Path, default=DEFAULT_INNER)
    parser.add_argument(
        "--zero",
        type=Path,
        action="append",
        default=[],
        help="Controller-tick analyses for the explicit matched zero-input arm.",
    )
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()
    report = review_matched_closed_loop_vertical_response(
        _read(args.paired),
        _read(args.strict),
        _read(args.normal),
        _read(args.inner),
        [_read(path) for path in args.zero],
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "approved": report["adaptive_vertical_gain_model_approved"]}))
    if not report["adaptive_vertical_gain_model_approved"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
