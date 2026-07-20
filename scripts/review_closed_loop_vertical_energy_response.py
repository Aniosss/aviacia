"""Review measured direct-yoke vertical/energy evidence without retuning PID.

The reviewer joins replicated direct-sidestick traces with their independent
pitch-rate validation.  It makes the energy channels explicit, so later model
work cannot mistake an autothrottle or airbrake response for a pure elevator to
vertical-speed response.  The result is intentionally fail-closed: it never
approves a PID update and names the remaining experiment requirements.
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

from scripts.summarize_system_id_pitch_pulses import summarize_paths


DEFAULT_STATIC_JSON = ROOT / "runs" / "g025_level_intercept_direct_yoke_static_response_20260719.json"
DEFAULT_DYNAMIC_JSON = ROOT / "runs" / "g025_level_intercept_direct_yoke_dynamic_design_review_20260719.json"
DEFAULT_HELDOUT_JSON = ROOT / "runs" / "g028_direct_yoke_seed_validation_result_20260719.json"
DEFAULT_VERTICAL_STATUS_JSON = ROOT / "runs" / "g030_vertical_identifiability_status_20260719.json"
DEFAULT_OUT_JSON = ROOT / "runs" / "g032_closed_loop_vertical_energy_response_review_20260719.json"

G025_RUNS = (
    "g025_level_intercept_direct_yoke_negative_v2_live_20260719",
    "g025_level_intercept_direct_yoke_negative_v2_replica2_live_20260719",
    "g025_level_intercept_direct_yoke_zero_v2_fix_live_20260719",
    "g025_level_intercept_direct_yoke_zero_v2_replica2_live_20260719",
    "g025_level_intercept_direct_yoke_positive_v2_live_20260719",
    "g025_level_intercept_direct_yoke_positive_v2_replica2_live_20260719",
)
ARMS = ("negative", "zero", "positive")
ENERGY_FIELDS = (
    "indicated_airspeed_delta_post_mps",
    "true_airspeed_delta_post_mps",
    "throttle_delta_post_norm",
    "engine_thrust_delta_post_norm",
    "airbrake_position_delta_post_pct",
)


def _read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"Expected JSON object: {path}")
    return payload


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _arm(input_delta: object) -> str | None:
    value = _number(input_delta)
    if value is None:
        return None
    if value < -1e-9:
        return "negative"
    if value > 1e-9:
        return "positive"
    return "zero"


def _median(values: list[float]) -> float | None:
    return float(statistics.median(values)) if values else None


def _group_summary(summary: dict[str, Any]) -> tuple[dict[str, list[dict[str, Any]]], dict[str, dict[str, float | None]]]:
    groups = {arm: [] for arm in ARMS}
    for row in summary.get("runs", []):
        if not isinstance(row, dict):
            continue
        arm = _arm(row.get("input_delta"))
        if arm is not None and row.get("pulse_completed") is True:
            groups[arm].append(row)
    medians: dict[str, dict[str, float | None]] = {}
    for arm, rows in groups.items():
        metrics: dict[str, float | None] = {}
        for field in ENERGY_FIELDS:
            metrics[field] = _median(
                [
                    value
                    for row in rows
                    if isinstance(row.get("response"), dict)
                    if (value := _number(row["response"].get(field))) is not None
                ]
            )
        medians[arm] = metrics
    return groups, medians


def review_closed_loop_vertical_energy_response(
    summary: dict[str, Any],
    static: dict[str, Any],
    dynamic: dict[str, Any],
    heldout: dict[str, Any],
    vertical_status: dict[str, Any],
) -> dict[str, Any]:
    """Build an auditable evidence receipt; never turn evidence into a gain."""
    groups, medians = _group_summary(summary)
    counts = {arm: len(groups[arm]) for arm in ARMS}
    energy_complete = all(
        _number((row.get("response") or {}).get(field)) is not None
        for arm in ARMS
        for row in groups[arm]
        for field in ENERGY_FIELDS
    )
    static_signed = bool(
        static.get("offline_static_response_review_passed") is True
        and static.get("local_signed_gain", {}).get("vertical_speed_mps_per_yoke_ratio") is not None
    )
    direct_timing = bool(dynamic.get("dynamic_model_design_ready") is True)
    heldout_validated = bool(heldout.get("observer_seed_validation_passed") is True)
    vertical_oscillation_resolved = bool(vertical_status.get("ready_for_adaptive_vertical_gain") is True)
    checks = {
        "two_replicas_per_signed_and_control_arm": all(counts[arm] >= 2 for arm in ARMS),
        "direct_input_timing_delivered": direct_timing,
        "control_corrected_signed_vertical_speed_observed": static_signed,
        "independent_pitch_rate_seed_validated": heldout_validated,
        "energy_channels_recorded_for_each_arm": energy_complete,
        "throttle_or_energy_path_exogenously_separated": False,
        "vertical_oscillation_resolved": vertical_oscillation_resolved,
    }
    missing = [name for name, passed in checks.items() if not passed]
    return {
        "schema_version": 1,
        "kind": "closed_loop_vertical_energy_response_review",
        "purpose": "measurement_evidence_only_not_a_controller_config",
        "replica_counts": counts,
        "energy_delta_medians_by_arm": medians,
        "checks": checks,
        "closed_loop_response_measurement_ready": all(
            checks[name]
            for name in (
                "two_replicas_per_signed_and_control_arm",
                "direct_input_timing_delivered",
                "control_corrected_signed_vertical_speed_observed",
                "independent_pitch_rate_seed_validated",
                "energy_channels_recorded_for_each_arm",
            )
        ),
        "adaptive_vertical_gain_model_approved": False,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "promotion_allowed": False,
        "rejection_reasons": missing,
        "next_measurement_requirements": [
            "Run a predeclared three-replica direct-yoke experiment with a separately recorded, held throttle/energy condition or independently injected energy input.",
            "Demonstrate vertical-oscillation resolution on an independent normal-approach safety screen before any live PID A/B.",
            "Keep all resulting traces diagnostic-only until a reviewed model explicitly approves adaptive vertical gain.",
        ],
        "analysis_limit": (
            "The receipt preserves observed energy coupling but deliberately does not identify a plant, "
            "change PID gains, promote a profile, create a training label, or authorize neural control."
        ),
    }


def _default_summary() -> dict[str, Any]:
    roots = [ROOT / "runs" / run_name for run_name in G025_RUNS]
    missing = [str(path) for path in roots if not path.is_dir()]
    if missing:
        raise FileNotFoundError(f"Missing G025 response traces: {missing}")
    return summarize_paths(roots)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--static-json", type=Path, default=DEFAULT_STATIC_JSON)
    parser.add_argument("--dynamic-json", type=Path, default=DEFAULT_DYNAMIC_JSON)
    parser.add_argument("--heldout-json", type=Path, default=DEFAULT_HELDOUT_JSON)
    parser.add_argument("--vertical-status-json", type=Path, default=DEFAULT_VERTICAL_STATUS_JSON)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT_JSON)
    args = parser.parse_args()
    report = review_closed_loop_vertical_energy_response(
        _default_summary(),
        _read_json(args.static_json),
        _read_json(args.dynamic_json),
        _read_json(args.heldout_json),
        _read_json(args.vertical_status_json),
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "measurement_ready": report["closed_loop_response_measurement_ready"]}))


if __name__ == "__main__":
    main()
