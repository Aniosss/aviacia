from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.neural_pid_objective import evaluate_telemetry_file
from scripts.neural_pid_observer import estimate_telemetry_file
from scripts.analyze_reference_agreement import analyze_reference_agreement
from scripts.pid_tuning_diagnosis import diagnose_pid_tuning
from scripts.tune_pid_from_dataset import _asdict, score_records
from scripts.check_xppython_collection import (
    THRESHOLD_GLIDESLOPE_MAX_DOTS,
    THRESHOLD_GLIDESLOPE_SATURATION_DOTS,
    THRESHOLD_HEADING_ERROR_MAX_DEG,
    THRESHOLD_LATERAL_DEVIATION_MAX_M,
    THRESHOLD_LOCALIZER_MAX_DOTS,
)

DEFAULT_SWEEPS_DIR = ROOT / "runs" / "sweeps"
DEFAULT_OUT_DIR = ROOT / "datasets" / "step3_pid_corrections_v0"
DEFAULT_REFERENCE_BASELINE = ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json"


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")


def _is_dryrun_path(path: Path) -> bool:
    lowered = str(path).replace("\\", "/").lower()
    return "/dryrun" in lowered or "/dry_run" in lowered


def _enabled_faults(scenario: dict[str, Any]) -> list[str]:
    faults = scenario.get("faults")
    if not isinstance(faults, dict):
        return list(scenario.get("faults_enabled") or [])
    enabled = faults.get("enabled")
    return list(enabled) if isinstance(enabled, list) else []


def _fault_category(enabled_faults: list[str]) -> str:
    if not enabled_faults:
        return "none"
    if set(enabled_faults) == {"sensor_bias", "sensor_noise"}:
        return "sensor_bias_noise"
    if set(enabled_faults) == {"flap_misconfig", "gear_misconfig"}:
        return "flap_gear_config"
    return "+".join(enabled_faults)


def _best_candidate(row: dict[str, Any]) -> dict[str, Any]:
    best_profile = row.get("best_profile")
    for candidate in row.get("candidate_results", []):
        if candidate.get("profile") == best_profile:
            return candidate
    return {}


def _candidate_score(candidate: dict[str, Any]) -> float:
    score = _candidate_score_payload(candidate)
    value = score.get("score")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return math.inf


def _objective_has_current_components(objective: dict[str, Any]) -> bool:
    components = objective.get("components")
    return (
        isinstance(components, dict)
        and "threshold_upward_vs" in components
        and "threshold_glideslope_saturation" in components
    )


def _candidate_objective_payload(candidate: dict[str, Any]) -> dict[str, Any]:
    objective = candidate.get("neural_pid_objective")
    if isinstance(objective, dict) and _objective_has_current_components(objective):
        return objective

    telemetry_jsonl = candidate.get("telemetry_jsonl")
    if not telemetry_jsonl:
        return objective if isinstance(objective, dict) else {}
    telemetry_path = Path(str(telemetry_jsonl))
    if not telemetry_path.is_absolute():
        telemetry_path = ROOT / telemetry_path
    if not telemetry_path.exists():
        return objective if isinstance(objective, dict) else {}

    try:
        objective = evaluate_telemetry_file(telemetry_path)
    except Exception as exc:
        candidate["neural_pid_objective_error"] = f"{type(exc).__name__}: {exc}"
        return {}

    candidate["neural_pid_objective"] = objective
    candidate["neural_pid_objective_error"] = None
    candidate["_neural_pid_objective_source"] = "telemetry_backfill"
    return objective


def _candidate_objective_loss(candidate: dict[str, Any]) -> float:
    objective = _candidate_objective_payload(candidate)
    value = objective.get("total_loss")
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return math.inf


def _candidate_observer_payload(candidate: dict[str, Any]) -> dict[str, Any]:
    observer = candidate.get("neural_pid_observer")
    if isinstance(observer, dict):
        return observer

    telemetry_jsonl = candidate.get("telemetry_jsonl")
    if not telemetry_jsonl:
        return {}
    telemetry_path = Path(str(telemetry_jsonl))
    if not telemetry_path.is_absolute():
        telemetry_path = ROOT / telemetry_path
    if not telemetry_path.exists():
        return {}

    try:
        observer = estimate_telemetry_file(telemetry_path)
    except Exception as exc:
        candidate["neural_pid_observer_error"] = f"{type(exc).__name__}: {exc}"
        return {}

    candidate["neural_pid_observer"] = observer
    candidate["neural_pid_observer_error"] = None
    candidate["_neural_pid_observer_source"] = "telemetry_backfill"
    return observer


def _candidate_reference_agreement_payload(candidate: dict[str, Any]) -> dict[str, Any]:
    agreement = candidate.get("reference_agreement")
    if isinstance(agreement, dict):
        return agreement

    telemetry_jsonl = candidate.get("telemetry_jsonl")
    if not telemetry_jsonl:
        return {}
    telemetry_path = Path(str(telemetry_jsonl))
    if not telemetry_path.is_absolute():
        telemetry_path = ROOT / telemetry_path
    if not telemetry_path.exists():
        return {}

    try:
        agreement = analyze_reference_agreement(telemetry_path)
    except Exception as exc:
        candidate["reference_agreement_error"] = f"{type(exc).__name__}: {exc}"
        return {}

    candidate["reference_agreement"] = agreement
    candidate["reference_agreement_error"] = None
    candidate["_reference_agreement_source"] = "telemetry_backfill"
    return agreement


def _is_clean_reference_row(row: dict[str, Any]) -> bool:
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    name = str(scenario.get("name") or "").lower()
    dataset_layer = str(scenario.get("dataset_layer") or "").lower()
    reference_mode = str(scenario.get("reference_mode") or scenario.get("vertical_reference") or "").lower()
    return (
        dataset_layer in {"manual_clean_reference", "clean_ils_reference", "clean_no_bias"}
        or reference_mode in {"ils", "ils_reference", "clean_ils_reference", "clean_no_bias"}
        or "clean_no_bias" in name
        or "ils_reference" in name
    )


def _reference_agreement_features(candidate: dict[str, Any]) -> dict[str, Any]:
    agreement = _candidate_reference_agreement_payload(candidate)
    if not isinstance(agreement, dict) or not agreement:
        return {
            "available": False,
            "source": str(candidate.get("_reference_agreement_source") or "missing"),
            "error": candidate.get("reference_agreement_error"),
            "diagnosis": None,
            "gates": {},
            "agreement": {},
            "threshold": {},
        }
    return {
        "available": True,
        "source": str(candidate.get("_reference_agreement_source") or "profile_results"),
        "error": candidate.get("reference_agreement_error"),
        "diagnosis": agreement.get("diagnosis"),
        "recommended_action": agreement.get("recommended_action"),
        "gates": agreement.get("gates", {}),
        "agreement": agreement.get("agreement", {}),
        "threshold": agreement.get("threshold", {}),
        "schema_version": agreement.get("schema_version"),
    }


def _reference_disagreement_features(reference_agreement: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(reference_agreement, dict) or reference_agreement.get("available") is not True:
        return {
            "available": False,
            "diagnosis": None,
            "requires_reference_repair": False,
            "reference_repair_reason": None,
            "profile_bias_m": None,
            "raw_ils_threshold_abs_dots": None,
            "real_gerr_threshold_abs_m": None,
            "raw_ils_threshold_ok": None,
            "real_gerr_threshold_ok": None,
            "notes": "reference_agreement telemetry is unavailable",
        }

    gates = reference_agreement.get("gates") if isinstance(reference_agreement.get("gates"), dict) else {}
    agreement = (
        reference_agreement.get("agreement") if isinstance(reference_agreement.get("agreement"), dict) else {}
    )
    threshold = (
        reference_agreement.get("threshold") if isinstance(reference_agreement.get("threshold"), dict) else {}
    )
    raw_ils = threshold.get("raw_ils_glideslope_dots")
    real_gerr = threshold.get("real_geometric_error_m")
    raw_ok = gates.get("raw_ils_threshold_abs_le_0_5dot")
    real_ok = gates.get("real_gerr_threshold_abs_le_12m")
    offset_ok = gates.get("geometric_real_offset_abs_le_8m")
    residual_ok = gates.get("geometric_real_residual_max_abs_le_10m")
    diagnosis = reference_agreement.get("diagnosis")
    repair_diagnoses = {
        "profile_bias_or_reference_offset",
        "geometric_profile_ok_but_cockpit_ils_off",
        "ils_dataref_mapping_or_reference_mismatch",
        "stable_ils_geometry_reference_disagreement",
        "cockpit_ils_ok_but_geometric_profile_miss",
    }
    requires_repair = diagnosis in repair_diagnoses and (
        raw_ok is False
        or offset_ok is False
        or (diagnosis == "cockpit_ils_ok_but_geometric_profile_miss" and real_ok is False)
    )
    reason = None
    if requires_repair:
        if diagnosis == "profile_bias_or_reference_offset" and raw_ok is False and real_ok is True:
            reason = "biased_geometry_tracks_real_path_but_cockpit_ils_fails"
        elif raw_ok is False and real_ok is True:
            reason = "cockpit_ils_fails_while_real_geometry_is_close"
        elif diagnosis == "cockpit_ils_ok_but_geometric_profile_miss" and real_ok is False:
            reason = "cockpit_ils_close_but_real_geometry_misses_threshold"
        elif offset_ok is False and residual_ok is True:
            reason = "stable_geometric_profile_bias"
        else:
            reason = "reference_agreement_not_ok"

    return {
        "available": True,
        "diagnosis": diagnosis,
        "requires_reference_repair": requires_repair,
        "reference_repair_reason": reason,
        "profile_bias_m": agreement.get("geometric_minus_real_offset_median_m"),
        "raw_ils_threshold_abs_dots": abs(float(raw_ils)) if isinstance(raw_ils, (int, float)) else None,
        "real_gerr_threshold_abs_m": abs(float(real_gerr)) if isinstance(real_gerr, (int, float)) else None,
        "raw_ils_threshold_ok": raw_ok,
        "real_gerr_threshold_ok": real_ok,
        "offset_ok": offset_ok,
        "residual_ok": residual_ok,
        "notes": "Separates PID tracking quality from cockpit ILS/geometric-reference agreement.",
    }


def _apply_reference_dataset_guard(
    row: dict[str, Any],
    candidate: dict[str, Any],
    features: dict[str, Any],
) -> dict[str, Any]:
    if not _is_clean_reference_row(row):
        return features
    updated = json.loads(json.dumps(features, ensure_ascii=False))
    reference_agreement = updated.get("reference_agreement")
    if not isinstance(reference_agreement, dict):
        reference_agreement = _reference_agreement_features(candidate)
        updated["reference_agreement"] = reference_agreement
    if reference_agreement.get("diagnosis") == "reference_agreement_ok":
        return updated

    updated["accepted"] = False
    flags = updated.setdefault("flags", [])
    if isinstance(flags, list) and "reference_agreement_not_ok" not in flags:
        flags.insert(0, "reference_agreement_not_ok")
    warnings = updated.setdefault("warnings", [])
    if isinstance(warnings, list) and "clean_reference_agreement_required" not in warnings:
        warnings.insert(0, "clean_reference_agreement_required")
    updated["quality_weight"] = 0.0
    return updated


def _candidate_score_payload(candidate: dict[str, Any]) -> dict[str, Any]:
    score = candidate.get("score") if isinstance(candidate.get("score"), dict) else {}
    if "above_profile_climb_ratio" in score:
        return score

    telemetry_jsonl = candidate.get("telemetry_jsonl")
    if not telemetry_jsonl:
        return score
    try:
        quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
        refreshed = score_records(
            {
                "scenario": candidate.get("profile", ""),
                "layer": "step3_dataset_rebuild",
                "quality_accepted": quality.get("accepted") is True,
                "artifacts": {"telemetry_jsonl": telemetry_jsonl},
            },
            ROOT,
        )
    except Exception:
        return score

    payload = _asdict(refreshed)
    candidate["score"] = payload
    return payload


def _quality_with_dataset_guards(quality: dict[str, Any]) -> dict[str, Any]:
    guarded = json.loads(json.dumps(quality, ensure_ascii=False))
    threshold = guarded.get("threshold") if isinstance(guarded.get("threshold"), dict) else {}
    threshold_checks = [
        (
            "threshold_lateral_deviation_out_of_window",
            threshold.get("lateral_deviation_m"),
            THRESHOLD_LATERAL_DEVIATION_MAX_M,
        ),
        (
            "threshold_localizer_out_of_window",
            threshold.get("localizer_dots"),
            THRESHOLD_LOCALIZER_MAX_DOTS,
        ),
        (
            "threshold_glideslope_out_of_window",
            threshold.get("glideslope_dots"),
            THRESHOLD_GLIDESLOPE_MAX_DOTS,
        ),
        (
            "threshold_heading_out_of_window",
            threshold.get("heading_error_deg"),
            THRESHOLD_HEADING_ERROR_MAX_DEG,
        ),
    ]
    violations_to_add = [
        violation
        for violation, value, limit in threshold_checks
        if (
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and abs(float(value)) > limit
        )
    ]
    glideslope_value = threshold.get("glideslope_dots")
    if (
        isinstance(glideslope_value, (int, float))
        and not isinstance(glideslope_value, bool)
        and abs(float(glideslope_value)) >= THRESHOLD_GLIDESLOPE_SATURATION_DOTS
    ):
        violations_to_add = [
            violation
            for violation in violations_to_add
            if violation != "threshold_glideslope_out_of_window"
        ]
        violations_to_add.insert(0, "threshold_glideslope_saturated")
    if guarded.get("accepted") is True and violations_to_add:
        guarded["accepted"] = False
        flags = guarded.setdefault("flags", [])
        violations = guarded.setdefault("threshold_violations", [])
        for violation in reversed(violations_to_add):
            if isinstance(flags, list) and violation not in flags:
                flags.insert(0, violation)
            if isinstance(violations, list) and violation not in violations:
                violations.insert(0, violation)
        if isinstance(flags, list) and "threshold_not_in_acceptance_window" not in flags:
            flags.insert(0, "threshold_not_in_acceptance_window")
    return guarded


def _quality_weight(features: dict[str, Any], best_candidate: dict[str, Any]) -> float:
    if features.get("accepted") is False:
        return 0.0

    warnings = set(features.get("warnings") or [])
    early = features.get("early_segment") if isinstance(features.get("early_segment"), dict) else {}
    early_vs = early.get("max_abs_vertical_speed_mps")
    if not isinstance(early_vs, (int, float)):
        quality = best_candidate.get("quality") if isinstance(best_candidate.get("quality"), dict) else {}
        early = quality.get("early_segment") if isinstance(quality.get("early_segment"), dict) else {}
        early_vs = early.get("max_abs_vertical_speed_mps")
        warnings.update(quality.get("warnings") or [])

    if "early_vertical_speed_spike" in warnings or "early_low_speed_risk" in warnings:
        return 0.5
    if "threshold_upward_vertical_speed" in warnings or "threshold_high_above_profile" in warnings:
        return 0.5
    threshold = features.get("threshold") if isinstance(features.get("threshold"), dict) else {}
    threshold_vs = threshold.get("vertical_speed_mps")
    threshold_gerr = threshold.get("real_geometric_error_m")
    threshold_glideslope = threshold.get("glideslope_dots")
    if isinstance(threshold_glideslope, (int, float)) and abs(float(threshold_glideslope)) > THRESHOLD_GLIDESLOPE_MAX_DOTS:
        return 0.5
    if isinstance(threshold_vs, (int, float)) and threshold_vs > 1.0:
        return 0.5
    if isinstance(threshold_gerr, (int, float)) and threshold_gerr < -18.0:
        return 0.5
    if isinstance(early_vs, (int, float)) and early_vs >= 14.0:
        return 0.5
    early_drop = early.get("vertical_drop_mps")
    if "early_vertical_drop" in warnings:
        return 0.5
    if isinstance(early_drop, (int, float)) and early_drop >= 14.0:
        return 0.5
    early_min_ias = early.get("min_ias_kt")
    if isinstance(early_min_ias, (int, float)) and early_min_ias < 120.0:
        return 0.5
    energy_lag = features.get("vertical_energy_lag") if isinstance(features.get("vertical_energy_lag"), dict) else {}
    climb_ratio = energy_lag.get("above_profile_climb_ratio")
    idle_drag_count = energy_lag.get("idle_drag_above_profile_climb_count")
    if isinstance(climb_ratio, (int, float)) and climb_ratio >= 0.08:
        return 0.5
    if isinstance(idle_drag_count, (int, float)) and idle_drag_count > 0:
        return 0.5
    gerr_disagreement = (
        features.get("gerr_disagreement") if isinstance(features.get("gerr_disagreement"), dict) else {}
    )
    residual_max = gerr_disagreement.get("residual_max_abs_m")
    if isinstance(residual_max, (int, float)) and residual_max >= 10.0:
        return 0.5
    return 1.0


def _features_from_candidate(candidate: dict[str, Any], selection_policy: str) -> dict[str, Any]:
    raw_quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    quality = _quality_with_dataset_guards(raw_quality)
    threshold = quality.get("threshold") if isinstance(quality.get("threshold"), dict) else {}
    post_spawn = quality.get("post_spawn") if isinstance(quality.get("post_spawn"), dict) else {}
    early = quality.get("early_segment") if isinstance(quality.get("early_segment"), dict) else {}
    final = quality.get("final_segment") if isinstance(quality.get("final_segment"), dict) else {}
    lateral_guidance = (
        quality.get("lateral_guidance_arbitration")
        if isinstance(quality.get("lateral_guidance_arbitration"), dict)
        else {}
    )
    score = _candidate_score_payload(candidate)
    reference_agreement = _reference_agreement_features(candidate)

    features = {
        "accepted": quality.get("accepted") is True,
        "selection_policy": selection_policy,
        "score": _candidate_score(candidate),
        "vertical_energy_lag": {
            "above_profile_climb_ratio": score.get("above_profile_climb_ratio"),
            "above_profile_climb_max_vs_mps": score.get("above_profile_climb_max_vs_mps"),
            "above_profile_climb_excess_mean_mps": score.get("above_profile_climb_excess_mean_mps"),
            "idle_drag_above_profile_climb_count": score.get("idle_drag_above_profile_climb_count"),
        },
        "gerr_disagreement": {
            "mean_abs_m": score.get("gerr_disagreement_mean_abs_m"),
            "max_abs_m": score.get("gerr_disagreement_max_abs_m"),
            "reference_offset_median_m": score.get("gerr_reference_offset_median_m"),
            "residual_mean_abs_m": score.get("gerr_residual_disagreement_mean_abs_m"),
            "residual_max_abs_m": score.get("gerr_residual_disagreement_max_abs_m"),
            "controller_above_real_not_above_ratio": score.get("controller_above_real_not_above_ratio"),
            "controller_above_real_not_above_count": score.get("controller_above_real_not_above_count"),
            "notes": "Raw offset is controller-perceived geometric_error_m minus bias-corrected real_geometric_error_m; residual subtracts the run median offset.",
        },
        "reference_agreement": reference_agreement,
        "reference_disagreement": _reference_disagreement_features(reference_agreement),
        "flags": quality.get("flags", []),
        "warnings": quality.get("warnings", []),
        "threshold_violations": quality.get("threshold_violations", []),
        "threshold": {
            "radio_altitude_m": threshold.get("radio_altitude_m"),
            "ias_kt": threshold.get("ias_kt"),
            "vertical_speed_mps": threshold.get("vertical_speed_mps"),
            "localizer_dots": threshold.get("localizer_dots"),
            "glideslope_dots": threshold.get("glideslope_dots"),
            "lateral_deviation_m": threshold.get("lateral_deviation_m"),
            "real_geometric_error_m": threshold.get("real_geometric_error_m"),
            "heading_error_deg": threshold.get("heading_error_deg"),
        },
        "post_spawn": {
            "phase": post_spawn.get("phase"),
            "distance_to_threshold_m": post_spawn.get("distance_to_threshold_m"),
            "expected_distance_to_threshold_m": post_spawn.get("expected_distance_to_threshold_m"),
            "distance_error_abs_m": post_spawn.get("distance_error_abs_m"),
            "radio_altitude_m": post_spawn.get("radio_altitude_m"),
            "baro_altitude_m": post_spawn.get("baro_altitude_m"),
            "ias_kt": post_spawn.get("ias_kt"),
            "expected_ias_kt": post_spawn.get("expected_ias_kt"),
            "ias_error_abs_kt": post_spawn.get("ias_error_abs_kt"),
            "ground_speed_kt": post_spawn.get("ground_speed_kt"),
            "vertical_speed_mps": post_spawn.get("vertical_speed_mps"),
            "pitch_deg": post_spawn.get("pitch_deg"),
            "roll_deg": post_spawn.get("roll_deg"),
            "real_geometric_error_m": post_spawn.get("real_geometric_error_m"),
            "window_max_abs_vertical_speed_mps": post_spawn.get("window_max_abs_vertical_speed_mps"),
            "window_min_ias_kt": post_spawn.get("window_min_ias_kt"),
        },
        "early_segment": {
            "max_abs_vertical_speed_mps": early.get("max_abs_vertical_speed_mps"),
            "min_vertical_speed_mps": early.get("min_vertical_speed_mps"),
            "max_vertical_speed_mps": early.get("max_vertical_speed_mps"),
            "vertical_drop_mps": early.get("vertical_drop_mps"),
            "vertical_drop_excess_mps": early.get("vertical_drop_excess_mps"),
            "vertical_drop_warning": bool(early.get("vertical_drop_warning")),
            "min_ias_kt": early.get("min_ias_kt"),
            "max_ias_kt": early.get("max_ias_kt"),
            "vertical_speed_warning": bool(early.get("vertical_speed_warning")),
        },
        "final_segment": {
            "max_abs_vertical_speed_mps": final.get("max_abs_vertical_speed_mps"),
            "min_vertical_speed_mps": final.get("min_vertical_speed_mps"),
            "min_ias_kt": final.get("min_ias_kt"),
            "max_ias_kt": final.get("max_ias_kt"),
        },
        "lateral_guidance_arbitration": lateral_guidance,
    }
    features["quality_weight"] = _quality_weight(features, candidate)
    features["pid_tuning_diagnosis"] = diagnose_pid_tuning(quality, score)
    return _with_early_transient_derived_fields(features)


def _export_candidate(row: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any], str]:
    """Prefer clean accepted labels, then the PIDNN/PPO objective, then legacy score."""
    best = _best_candidate(row)
    accepted: list[tuple[dict[str, Any], dict[str, Any]]] = []
    for candidate in row.get("candidate_results", []):
        raw_quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
        quality = _quality_with_dataset_guards(raw_quality)
        if quality.get("accepted") is not True:
            continue
        if not math.isfinite(_candidate_score(candidate)):
            continue
        features = _features_from_candidate(candidate, "quality_weight_then_objective_then_score")
        features = _apply_reference_dataset_guard(row, candidate, features)
        if features.get("accepted") is not True:
            continue
        accepted.append((candidate, features))

    if not accepted:
        features = _features_from_candidate(best, str(row.get("selection_policy") or "none"))
        features = _apply_reference_dataset_guard(row, best, features)
        return best, features, str(row.get("selection_policy") or "none")

    selected, features = min(
        accepted,
        key=lambda item: (
            -float(item[1].get("quality_weight", 0.0)),
            _candidate_objective_loss(item[0]),
            _candidate_score(item[0]),
        ),
    )
    policy = "quality_weight_then_objective_then_score"
    if selected.get("profile") == row.get("best_profile"):
        policy = str(row.get("selection_policy") or policy)
        raw_features = row.get("best_quality_features") if isinstance(row.get("best_quality_features"), dict) else features
        features = _with_early_transient_derived_fields(raw_features)
        refreshed_features = _features_from_candidate(selected, policy)
        if not isinstance(features.get("vertical_energy_lag"), dict) or not features["vertical_energy_lag"]:
            features["vertical_energy_lag"] = refreshed_features.get("vertical_energy_lag", {})
        if not isinstance(features.get("gerr_disagreement"), dict) or not features["gerr_disagreement"]:
            features["gerr_disagreement"] = refreshed_features.get("gerr_disagreement", {})
        if not isinstance(features.get("reference_agreement"), dict) or not features["reference_agreement"]:
            features["reference_agreement"] = refreshed_features.get("reference_agreement", {})
        if not isinstance(features.get("reference_disagreement"), dict) or not features["reference_disagreement"]:
            features["reference_disagreement"] = refreshed_features.get("reference_disagreement", {})
        features["quality_weight"] = _quality_weight(features, selected)
        features["pid_tuning_diagnosis"] = refreshed_features.get(
            "pid_tuning_diagnosis",
            diagnose_pid_tuning(selected.get("quality"), selected.get("score")),
        )
    else:
        features["selection_policy"] = policy
    features = _apply_reference_dataset_guard(row, selected, features)
    return selected, features, policy


def _with_early_transient_derived_fields(features: dict[str, Any]) -> dict[str, Any]:
    updated = json.loads(json.dumps(features, ensure_ascii=False))
    early = updated.get("early_segment")
    if not isinstance(early, dict):
        return updated

    min_vs = early.get("min_vertical_speed_mps")
    if "vertical_drop_mps" not in early and isinstance(min_vs, (int, float)) and not isinstance(min_vs, bool):
        early["vertical_drop_mps"] = max(-float(min_vs), 0.0)
    drop = early.get("vertical_drop_mps")
    if isinstance(drop, (int, float)) and not isinstance(drop, bool):
        early.setdefault("vertical_drop_excess_mps", max(float(drop) - 14.0, 0.0))
        early.setdefault("vertical_drop_warning", float(drop) > 14.0)
        early.setdefault("vertical_drop_warning_threshold_mps", 14.0)

    min_ias = early.get("min_ias_kt")
    if isinstance(min_ias, (int, float)) and not isinstance(min_ias, bool):
        early.setdefault("low_ias_excess_kt", max(120.0 - float(min_ias), 0.0))
        early.setdefault("low_ias_warning_threshold_kt", 120.0)
    return updated


def _manifest_for_sweep(sweep_dir: Path) -> dict[str, Any]:
    manifest_path = sweep_dir / "manifest.json"
    if manifest_path.exists():
        return _read_json(manifest_path)
    return {}


def _flatten_numbers(payload: Any, prefix: str = "") -> dict[str, float]:
    values: dict[str, float] = {}
    if isinstance(payload, dict):
        for key, value in payload.items():
            child_prefix = f"{prefix}.{key}" if prefix else str(key)
            values.update(_flatten_numbers(value, child_prefix))
    elif isinstance(payload, (int, float)) and not isinstance(payload, bool):
        values[prefix] = float(payload)
    return values


def _profile_delta(base_config: Path, candidate_config: Path) -> dict[str, float]:
    if not base_config.exists() or not candidate_config.exists():
        return {}
    base = _flatten_numbers(_read_json(base_config))
    candidate = _flatten_numbers(_read_json(candidate_config))
    delta: dict[str, float] = {}
    for key, value in candidate.items():
        base_value = base.get(key)
        if base_value is not None and abs(value - base_value) > 1e-9:
            delta[key] = value - base_value
    return delta


def _candidate_config_path(best_candidate: dict[str, Any]) -> Path | None:
    config = best_candidate.get("config")
    if not config:
        return None
    path = Path(str(config))
    if not path.is_absolute():
        path = ROOT / path
    return path


def _sweep_base_config_path(row: dict[str, Any], manifest: dict[str, Any]) -> Path | None:
    base_profile = manifest.get("base_profile")
    if not base_profile:
        return None
    for candidate in row.get("candidate_results", []):
        if candidate.get("profile") != base_profile:
            continue
        return _candidate_config_path(candidate)
    return None


def _candidate_neural_pid_objective(best_candidate: dict[str, Any]) -> dict[str, Any]:
    objective = _candidate_objective_payload(best_candidate)
    if not isinstance(objective, dict) or not objective:
        return {
            "available": False,
            "source": str(best_candidate.get("_neural_pid_objective_source") or "missing"),
            "error": best_candidate.get("neural_pid_objective_error"),
            "total_loss": None,
            "reward": None,
            "components": {},
            "diagnostics": {},
            "threshold": {},
        }
    return {
        "available": True,
        "source": str(best_candidate.get("_neural_pid_objective_source") or "profile_results"),
        "error": best_candidate.get("neural_pid_objective_error"),
        "total_loss": objective.get("total_loss"),
        "reward": objective.get("reward"),
        "components": objective.get("components", {}),
        "diagnostics": objective.get("diagnostics", {}),
        "threshold": objective.get("threshold", {}),
        "schema_version": objective.get("schema_version"),
    }


def _candidate_neural_pid_observer(best_candidate: dict[str, Any]) -> dict[str, Any]:
    observer = _candidate_observer_payload(best_candidate)
    if not isinstance(observer, dict) or not observer:
        return {
            "available": False,
            "source": str(best_candidate.get("_neural_pid_observer_source") or "missing"),
            "error": best_candidate.get("neural_pid_observer_error"),
            "observer_kind": None,
            "hidden_state_estimates": {},
            "physics_residuals": {},
            "quality_flags": {},
        }
    return {
        "available": True,
        "source": str(best_candidate.get("_neural_pid_observer_source") or "profile_results"),
        "error": best_candidate.get("neural_pid_observer_error"),
        "observer_kind": observer.get("observer_kind"),
        "used_sample_count": observer.get("used_sample_count"),
        "hidden_state_estimates": observer.get("hidden_state_estimates", {}),
        "physics_residuals": observer.get("physics_residuals", {}),
        "quality_flags": observer.get("quality_flags", {}),
        "schema_version": observer.get("schema_version"),
        "notes": observer.get("notes", []),
    }


def _dataset_row(sweep_dir: Path, row: dict[str, Any], row_index: int, reference_baseline: Path) -> dict[str, Any]:
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    enabled_faults = _enabled_faults(scenario)
    manifest = _manifest_for_sweep(sweep_dir)
    best_candidate, features, dataset_selection_policy = _export_candidate(row)
    quality_weight = _quality_weight(features, best_candidate)
    effective_accepted = features.get("accepted") is True
    usable_for_supervised_training = effective_accepted and quality_weight > 0.0
    best_config_path = _candidate_config_path(best_candidate)
    corrections_from_v2 = (
        {}
        if best_config_path is None
        else _profile_delta(reference_baseline, best_config_path)
    )
    sweep_base_config = _sweep_base_config_path(row, manifest)
    corrections_from_sweep_base = (
        row.get("best_pid_corrections", {})
        if sweep_base_config is None or best_config_path is None
        else _profile_delta(sweep_base_config, best_config_path)
    )

    return {
        "schema_version": 1,
        "label_id": f"{sweep_dir.name}:{row_index:04d}:{scenario.get('name', 'scenario')}",
        "source": {
            "sweep_dir": _relative(sweep_dir),
            "profile_results_json": _relative(sweep_dir / "profile_results.json"),
            "manifest_json": _relative(sweep_dir / "manifest.json"),
            "best_telemetry_jsonl": best_candidate.get("telemetry_jsonl"),
        },
        "phase": {
            "scope": "full_approach_to_threshold",
            "notes": "Scenario-level PID correction label selected from a full approach sweep; per-phase labels can be split later from telemetry if needed.",
        },
        "conditions": {
            "scenario_name": scenario.get("name"),
            "validation_category": scenario.get("validation_category"),
            "dataset_layer": scenario.get("dataset_layer"),
            "reference_mode": scenario.get("reference_mode"),
            "vertical_reference": scenario.get("vertical_reference"),
            "random_seed": scenario.get("random_seed"),
            "spawn_distance_nm": scenario.get("spawn_distance_nm"),
            "lateral_offset_nm": scenario.get("lateral_offset_nm"),
            "intercept_angle_deg": scenario.get("intercept_angle_deg"),
            "spawn_altitude_bias_m": scenario.get("spawn_altitude_bias_m"),
            "initial_speed_kt": scenario.get("initial_speed_kt"),
            "weather": scenario.get("weather", {}),
            "faults_enabled": enabled_faults,
            "fault_category": _fault_category(enabled_faults),
            "faults": scenario.get("faults", {}),
        },
        "sweep": {
            "base_profile": manifest.get("base_profile"),
            "profiles_manifest": manifest.get("profiles"),
            "profiles_tested": [candidate.get("profile") for candidate in row.get("candidate_results", [])],
            "selection_policy": row.get("selection_policy"),
            "dataset_selection_policy": dataset_selection_policy,
            "sweep_best_profile": row.get("best_profile"),
            "sweep_best_score": row.get("best_score"),
        },
        "target": {
            "best_profile": best_candidate.get("profile"),
            "best_score": _candidate_score(best_candidate),
            "reference_baseline_config": _relative(reference_baseline),
            "best_config": None if best_config_path is None else _relative(best_config_path),
            "best_pid_corrections": corrections_from_v2,
            "best_pid_corrections_from_v2_baseline": corrections_from_v2,
            "best_pid_corrections_from_sweep_base": corrections_from_sweep_base,
        },
        "objective": {
            "neural_pid_objective": _candidate_neural_pid_objective(best_candidate),
            "notes": "Offline PIDNN/PPO-ready objective for the selected candidate; lower total_loss is better and reward is negative loss.",
        },
        "observer": {
            "neural_pid_observer": _candidate_neural_pid_observer(best_candidate),
            "notes": "Offline observer/PINN scaffold features for future PIDNN inputs and PPO critic diagnostics; not consumed by live control.",
        },
        "quality": {
            "usable_for_supervised_training": usable_for_supervised_training,
            "best_quality_accepted": effective_accepted,
            "label_quality": row.get("label_quality") if effective_accepted else "rejected_by_dataset_guard",
            "quality_weight": quality_weight,
            "features": features,
        },
    }


def _row_selection_key(row: dict[str, Any]) -> tuple[float, float]:
    quality_weight = row.get("quality", {}).get("quality_weight")
    score = row.get("target", {}).get("best_score")
    return (
        -float(quality_weight) if isinstance(quality_weight, (int, float)) and not isinstance(quality_weight, bool) else 0.0,
        float(score) if isinstance(score, (int, float)) and not isinstance(score, bool) else math.inf,
    )


def _deduplicate_best_rows(rows: list[dict[str, Any]]) -> tuple[list[dict[str, Any]], int]:
    by_scenario: dict[str, dict[str, Any]] = {}
    removed = 0
    for row in rows:
        scenario_name = row.get("conditions", {}).get("scenario_name")
        key = str(scenario_name or row.get("label_id"))
        existing = by_scenario.get(key)
        if existing is None or _row_selection_key(row) < _row_selection_key(existing):
            if existing is not None:
                removed += 1
            by_scenario[key] = row
        else:
            removed += 1
    return list(by_scenario.values()), removed


def build_dataset(sweeps_dir: Path, out_dir: Path, reference_baseline: Path) -> dict[str, Any]:
    candidate_rows: list[dict[str, Any]] = []
    rejected_or_diagnostic = 0
    total_profile_results = 0

    for profile_results in sorted(sweeps_dir.glob("*/profile_results.json")):
        if _is_dryrun_path(profile_results):
            continue
        sweep_dir = profile_results.parent
        payload = _read_json(profile_results)
        if not isinstance(payload, list):
            continue
        for index, row in enumerate(payload):
            total_profile_results += 1
            if row.get("usable_for_supervised_training") is True and row.get("best_quality_accepted") is True:
                dataset_row = _dataset_row(sweep_dir, row, index, reference_baseline)
                if dataset_row["quality"]["usable_for_supervised_training"] is True:
                    candidate_rows.append(dataset_row)
                else:
                    rejected_or_diagnostic += 1
            else:
                rejected_or_diagnostic += 1

    rows, duplicate_labels_removed = _deduplicate_best_rows(candidate_rows)
    by_fault = Counter(row["conditions"]["fault_category"] for row in rows)
    by_profile = Counter(row["target"]["best_profile"] for row in rows)
    by_weight = Counter(str(row["quality"]["quality_weight"]) for row in rows)
    by_pid_tuning_primary = Counter(
        (
            row["quality"]["features"]
            .get("pid_tuning_diagnosis", {})
            .get("primary", "missing")
        )
        for row in rows
    )
    objective_rows = [
        objective
        for row in rows
        for objective in [row.get("objective", {}).get("neural_pid_objective", {})]
        if isinstance(objective, dict) and objective.get("available") is True
    ]
    objective_total_losses = [
        objective["total_loss"]
        for objective in objective_rows
        if isinstance(objective.get("total_loss"), (int, float)) and not isinstance(objective.get("total_loss"), bool)
    ]
    objective_rewards = [
        objective["reward"]
        for objective in objective_rows
        if isinstance(objective.get("reward"), (int, float)) and not isinstance(objective.get("reward"), bool)
    ]
    threshold_upward_vs_components = [
        component
        for objective in objective_rows
        for components in [objective.get("components", {})]
        if isinstance(components, dict)
        for component in [components.get("threshold_upward_vs")]
        if isinstance(component, dict)
    ]
    threshold_upward_vs_weighted = [
        component["weighted"]
        for component in threshold_upward_vs_components
        if isinstance(component.get("weighted"), (int, float)) and not isinstance(component.get("weighted"), bool)
    ]
    threshold_gs_saturation_components = [
        component
        for objective in objective_rows
        for components in [objective.get("components", {})]
        if isinstance(components, dict)
        for component in [components.get("threshold_glideslope_saturation")]
        if isinstance(component, dict)
    ]
    threshold_gs_saturation_weighted = [
        component["weighted"]
        for component in threshold_gs_saturation_components
        if isinstance(component.get("weighted"), (int, float)) and not isinstance(component.get("weighted"), bool)
    ]
    observer_rows = [
        observer
        for row in rows
        for observer in [row.get("observer", {}).get("neural_pid_observer", {})]
        if isinstance(observer, dict) and observer.get("available") is True
    ]
    observer_final_xte_values = [
        estimates["final_cross_track_rms_m"]
        for observer in observer_rows
        for estimates in [observer.get("hidden_state_estimates", {})]
        if isinstance(estimates.get("final_cross_track_rms_m"), (int, float))
    ]
    observer_energy_residual_values = [
        estimates["energy_residual_rms"]
        for observer in observer_rows
        for estimates in [observer.get("hidden_state_estimates", {})]
        if isinstance(estimates.get("energy_residual_rms"), (int, float))
    ]
    energy_lag_rows = [
        energy
        for row in rows
        for energy in [row["quality"]["features"].get("vertical_energy_lag", {})]
        if isinstance(energy, dict)
    ]
    above_profile_climb_ratios = [
        energy["above_profile_climb_ratio"]
        for energy in energy_lag_rows
        if isinstance(energy.get("above_profile_climb_ratio"), (int, float))
    ]
    above_profile_climb_max_vs = [
        energy["above_profile_climb_max_vs_mps"]
        for energy in energy_lag_rows
        if isinstance(energy.get("above_profile_climb_max_vs_mps"), (int, float))
    ]
    idle_drag_climb_counts = [
        energy["idle_drag_above_profile_climb_count"]
        for energy in energy_lag_rows
        if isinstance(energy.get("idle_drag_above_profile_climb_count"), (int, float))
    ]
    gerr_disagreement_rows = [
        disagreement
        for row in rows
        for disagreement in [row["quality"]["features"].get("gerr_disagreement", {})]
        if isinstance(disagreement, dict)
    ]
    gerr_disagreement_max_values = [
        disagreement["max_abs_m"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("max_abs_m"), (int, float))
    ]
    gerr_disagreement_mean_values = [
        disagreement["mean_abs_m"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("mean_abs_m"), (int, float))
    ]
    gerr_reference_offsets = [
        disagreement["reference_offset_median_m"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("reference_offset_median_m"), (int, float))
    ]
    gerr_residual_max_values = [
        disagreement["residual_max_abs_m"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("residual_max_abs_m"), (int, float))
    ]
    gerr_residual_mean_values = [
        disagreement["residual_mean_abs_m"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("residual_mean_abs_m"), (int, float))
    ]
    controller_above_real_not_above_ratios = [
        disagreement["controller_above_real_not_above_ratio"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("controller_above_real_not_above_ratio"), (int, float))
    ]
    controller_above_real_not_above_counts = [
        disagreement["controller_above_real_not_above_count"]
        for disagreement in gerr_disagreement_rows
        if isinstance(disagreement.get("controller_above_real_not_above_count"), (int, float))
    ]
    early_drop_values = [
        early["vertical_drop_mps"]
        for row in rows
        for early in [row["quality"]["features"].get("early_segment", {})]
        if isinstance(early.get("vertical_drop_mps"), (int, float))
    ]
    early_low_ias_values = [
        early["min_ias_kt"]
        for row in rows
        for early in [row["quality"]["features"].get("early_segment", {})]
        if isinstance(early.get("min_ias_kt"), (int, float))
    ]
    reference_agreement_rows = [
        row
        for row in rows
        if isinstance(row.get("quality"), dict)
        and isinstance(row["quality"].get("features"), dict)
        and isinstance(row["quality"]["features"].get("reference_agreement"), dict)
    ]
    clean_reference_rows = [
        row
        for row in reference_agreement_rows
        if (
            str(row.get("conditions", {}).get("dataset_layer") or "").lower()
            in {"manual_clean_reference", "clean_ils_reference", "clean_no_bias"}
            or str(row.get("conditions", {}).get("reference_mode") or "").lower()
            in {"ils", "ils_reference", "clean_ils_reference", "clean_no_bias"}
            or str(row.get("conditions", {}).get("vertical_reference") or "").lower()
            in {"ils", "ils_reference", "clean_ils_reference", "clean_no_bias"}
            or "clean_no_bias" in str(row.get("conditions", {}).get("scenario_name") or "").lower()
            or "ils_reference" in str(row.get("conditions", {}).get("scenario_name") or "").lower()
        )
    ]
    clean_reference_ok_rows = [
        row
        for row in clean_reference_rows
        if row["quality"]["features"]["reference_agreement"].get("diagnosis") == "reference_agreement_ok"
    ]
    clean_reference_missing_rows = [
        row
        for row in clean_reference_rows
        if row["quality"]["features"]["reference_agreement"].get("available") is not True
    ]
    clean_reference_not_ok_rows = [
        row
        for row in clean_reference_rows
        if row["quality"]["features"]["reference_agreement"].get("available") is True
        and row["quality"]["features"]["reference_agreement"].get("diagnosis") != "reference_agreement_ok"
    ]

    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "source_sweeps_dir": _relative(sweeps_dir),
        "out_dir": _relative(out_dir),
        "reference_baseline_config": _relative(reference_baseline),
        "row_count": len(rows),
        "deduplicated_usable_label_rows_seen": len(candidate_rows),
        "duplicate_scenario_labels_removed": duplicate_labels_removed,
        "total_live_profile_result_rows_seen": total_profile_results,
        "diagnostic_or_rejected_rows_seen": rejected_or_diagnostic,
        "by_fault_category": dict(sorted(by_fault.items())),
        "by_best_profile": dict(sorted(by_profile.items())),
        "by_quality_weight": dict(sorted(by_weight.items())),
        "by_pid_tuning_primary": dict(sorted(by_pid_tuning_primary.items())),
        "neural_pid_objective_metrics": {
            "rows_with_objective": len(objective_rows),
            "rows_missing_objective": len(rows) - len(objective_rows),
            "total_loss_min": min(objective_total_losses, default=None),
            "total_loss_mean": None if not objective_total_losses else sum(objective_total_losses) / len(objective_total_losses),
            "total_loss_max": max(objective_total_losses, default=None),
            "reward_mean": None if not objective_rewards else sum(objective_rewards) / len(objective_rewards),
            "threshold_upward_vs_rows_with_component": len(threshold_upward_vs_components),
            "threshold_upward_vs_rows_missing_component": len(rows) - len(threshold_upward_vs_components),
            "threshold_upward_vs_positive_count": sum(1 for value in threshold_upward_vs_weighted if value > 0.0),
            "threshold_upward_vs_positive_ratio": (
                None
                if not threshold_upward_vs_weighted
                else sum(1 for value in threshold_upward_vs_weighted if value > 0.0)
                / len(threshold_upward_vs_weighted)
            ),
            "threshold_upward_vs_weighted_max": max(threshold_upward_vs_weighted, default=None),
            "threshold_upward_vs_weighted_mean": (
                None
                if not threshold_upward_vs_weighted
                else sum(threshold_upward_vs_weighted) / len(threshold_upward_vs_weighted)
            ),
            "threshold_glideslope_saturation_rows_with_component": len(threshold_gs_saturation_components),
            "threshold_glideslope_saturation_rows_missing_component": len(rows) - len(threshold_gs_saturation_components),
            "threshold_glideslope_saturation_positive_count": sum(1 for value in threshold_gs_saturation_weighted if value > 0.0),
            "threshold_glideslope_saturation_positive_ratio": (
                None
                if not threshold_gs_saturation_weighted
                else sum(1 for value in threshold_gs_saturation_weighted if value > 0.0)
                / len(threshold_gs_saturation_weighted)
            ),
            "threshold_glideslope_saturation_weighted_max": max(threshold_gs_saturation_weighted, default=None),
            "threshold_glideslope_saturation_weighted_mean": (
                None
                if not threshold_gs_saturation_weighted
                else sum(threshold_gs_saturation_weighted) / len(threshold_gs_saturation_weighted)
            ),
        },
        "neural_pid_observer_metrics": {
            "rows_with_observer": len(observer_rows),
            "rows_missing_observer": len(rows) - len(observer_rows),
            "final_cross_track_rms_m_mean": (
                None if not observer_final_xte_values else sum(observer_final_xte_values) / len(observer_final_xte_values)
            ),
            "energy_residual_rms_mean": (
                None
                if not observer_energy_residual_values
                else sum(observer_energy_residual_values) / len(observer_energy_residual_values)
            ),
        },
        "early_transient_metrics": {
            "vertical_drop_threshold_mps": 14.0,
            "max_vertical_drop_mps": max(early_drop_values, default=None),
            "rows_with_vertical_drop_ge_14": sum(1 for value in early_drop_values if value >= 14.0),
            "low_ias_threshold_kt": 120.0,
            "min_early_ias_kt": min(early_low_ias_values, default=None),
            "rows_with_early_ias_below_120": sum(1 for value in early_low_ias_values if value < 120.0),
        },
        "vertical_energy_lag_metrics": {
            "above_profile_climb_ratio_warning": 0.08,
            "max_above_profile_climb_ratio": max(above_profile_climb_ratios, default=None),
            "rows_with_above_profile_climb_ratio_ge_0p08": sum(
                1 for value in above_profile_climb_ratios if value >= 0.08
            ),
            "max_above_profile_climb_vs_mps": max(above_profile_climb_max_vs, default=None),
            "rows_with_idle_drag_above_profile_climb": sum(1 for value in idle_drag_climb_counts if value > 0),
        },
        "gerr_disagreement_metrics": {
            "residual_max_abs_warning_m": 10.0,
            "raw_max_abs_m": max(gerr_disagreement_max_values, default=None),
            "mean_abs_m_mean": (
                None
                if not gerr_disagreement_mean_values
                else sum(gerr_disagreement_mean_values) / len(gerr_disagreement_mean_values)
            ),
            "reference_offset_median_mean_m": (
                None if not gerr_reference_offsets else sum(gerr_reference_offsets) / len(gerr_reference_offsets)
            ),
            "reference_offset_median_min_m": min(gerr_reference_offsets, default=None),
            "reference_offset_median_max_m": max(gerr_reference_offsets, default=None),
            "residual_max_abs_m": max(gerr_residual_max_values, default=None),
            "residual_mean_abs_m_mean": (
                None
                if not gerr_residual_mean_values
                else sum(gerr_residual_mean_values) / len(gerr_residual_mean_values)
            ),
            "rows_with_residual_max_abs_ge_10m": sum(1 for value in gerr_residual_max_values if value >= 10.0),
            "max_controller_above_real_not_above_ratio": max(
                controller_above_real_not_above_ratios,
                default=None,
            ),
            "rows_with_controller_above_real_not_above_ratio_ge_0p08": sum(
                1 for value in controller_above_real_not_above_ratios if value >= 0.08
            ),
            "controller_above_real_not_above_count_total": sum(
                int(value) for value in controller_above_real_not_above_counts
            ),
        },
        "reference_agreement_metrics": {
            "rows_with_reference_agreement": len(reference_agreement_rows),
            "rows_missing_reference_agreement": len(rows) - len(reference_agreement_rows),
            "clean_reference_rows": len(clean_reference_rows),
            "clean_reference_ok_rows": len(clean_reference_ok_rows),
            "clean_reference_missing_rows": len(clean_reference_missing_rows),
            "clean_reference_not_ok_rows": len(clean_reference_not_ok_rows),
            "clean_reference_gate_passed": len(clean_reference_missing_rows) == 0
            and len(clean_reference_not_ok_rows) == 0,
            "clean_reference_required_diagnosis": "reference_agreement_ok",
        },
        "notes": [
            "Rows are scenario-level labels: conditions + fault + full approach phase -> best PID correction vector.",
            "best_pid_corrections is normalized against the frozen v2 baseline config, while best_pid_corrections_from_sweep_base preserves the original sweep-local delta.",
            "Telemetry remains under runs/ and is intentionally not copied into this tracked lightweight dataset.",
            "neural_pid_objective preserves the offline PIDNN/PPO-ready objective for future optimizer and reward-shaping stages when available in sweep results.",
            "neural_pid_observer preserves offline observer/PINN scaffold features from telemetry; these are model features and diagnostics, not live-control inputs.",
            "quality_weight below 1.0 means the row is accepted at threshold but has early transient, low-speed, high-glidepath, or upward-threshold-VS caveats.",
            "vertical_energy_lag tracks climb while above profile, especially when the controller already commands nose-down, near-idle thrust, and speedbrake.",
            "gerr_disagreement tracks controller-perceived geometric_error_m versus bias-corrected real_geometric_error_m. The raw offset includes the configured geometric profile bias; residual_* removes the run median offset and is the quality signal.",
            "reference_agreement_metrics is a clean/no-bias guard: any clean ILS-reference label must prove cockpit ILS, geometric profile, and real glidepath agree before live A/B readiness can pass.",
            "threshold_glideslope_saturation tracks cockpit GS dots at the threshold separately from geometric profile error.",
            "pid_tuning_diagnosis classifies accepted labels and rejected candidates as under-tuned, over-tuned, energy-limited, or stable using explicit rule-based evidence.",
        ],
    }

    _write_jsonl(out_dir / "best_pid_corrections_dataset.jsonl", rows)
    _write_json(out_dir / "summary.json", summary)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Aggregate live Step 3 PID sweep labels into a lightweight supervised dataset.")
    parser.add_argument("--sweeps-dir", default=str(DEFAULT_SWEEPS_DIR))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--reference-baseline", default=str(DEFAULT_REFERENCE_BASELINE))
    args = parser.parse_args()
    summary = build_dataset(Path(args.sweeps_dir), Path(args.out_dir), Path(args.reference_baseline))
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
