from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


DEFAULT_SWEEPS_DIR = ROOT / "runs" / "sweeps"
DEFAULT_OUT = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_repair_backlog.json"


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _number(value: Any, default: float = 0.0) -> float:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return default


def _reference_diagnosis_from_agreement(agreement: dict[str, Any]) -> dict[str, Any]:
    gates = agreement.get("gates") if isinstance(agreement.get("gates"), dict) else {}
    diagnosis = agreement.get("diagnosis")
    raw_ok = gates.get("raw_ils_threshold_abs_le_0_5dot")
    real_ok = gates.get("real_gerr_threshold_abs_le_12m")
    offset_ok = gates.get("geometric_real_offset_abs_le_8m")
    residual_ok = gates.get("geometric_real_residual_max_abs_le_10m")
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
    }


def _iter_profile_rows(sweeps_dir: Path) -> list[tuple[Path, dict[str, Any]]]:
    rows: list[tuple[Path, dict[str, Any]]] = []
    paths = sorted(sweeps_dir.glob("**/profile_results.json"), key=lambda item: (item.stat().st_mtime, str(item)))
    for path in paths:
        try:
            payload = _read_json(path)
        except (OSError, json.JSONDecodeError):
            continue
        items = payload if isinstance(payload, list) else [payload]
        for item in items:
            if isinstance(item, dict):
                rows.append((path, item))
    return rows


def _iter_quality_reports(sweeps_dir: Path) -> list[tuple[Path, dict[str, Any]]]:
    rows: list[tuple[Path, dict[str, Any]]] = []
    paths = sorted(sweeps_dir.glob("**/quality_report.json"), key=lambda item: (item.stat().st_mtime, str(item)))
    for path in paths:
        try:
            payload = _read_json(path)
        except (OSError, json.JSONDecodeError):
            continue
        items = payload if isinstance(payload, list) else [payload]
        for item in items:
            if isinstance(item, dict):
                rows.append((path, item))
    return rows


def _scenario_payload(row: dict[str, Any]) -> dict[str, Any]:
    scenario = row.get("scenario")
    return scenario if isinstance(scenario, dict) else {}


def _scenario_name(row: dict[str, Any]) -> str:
    scenario = _scenario_payload(row)
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    return str(
        row.get("scenario_name")
        or row.get("name")
        or scenario.get("name")
        or scenario.get("scenario_name")
        or conditions.get("scenario_name")
        or conditions.get("name")
        or ""
    )


def _faults_enabled(row: dict[str, Any]) -> list[str]:
    scenario = _scenario_payload(row)
    if isinstance(scenario.get("faults_enabled"), list):
        return [str(value) for value in scenario["faults_enabled"] if value]
    faults = scenario.get("faults") if isinstance(scenario.get("faults"), dict) else {}
    enabled = faults.get("enabled")
    if isinstance(enabled, list):
        return [str(value) for value in enabled if value]
    return []


def _stress_tokens(row: dict[str, Any]) -> list[str]:
    scenario = _scenario_payload(row)
    weather = scenario.get("weather") if isinstance(scenario.get("weather"), dict) else {}
    tokens: list[str] = []
    if abs(_number(scenario.get("lateral_offset_nm"))) >= 1.2:
        tokens.append("large_lateral_offset")
    speed = _number(scenario.get("initial_speed_kt"), 158.0)
    if speed <= 152.0 or speed >= 166.0:
        tokens.append("high_low_energy")
    if _number(weather.get("wind_speed_kt")) >= 12.0 or _number(weather.get("gust_kt")) >= 8.0:
        tokens.append("wind_stress")
    return tokens


def _quality_reasons(row: dict[str, Any]) -> list[str]:
    reasons: list[str] = []
    policy = str(row.get("selection_policy") or row.get("label_quality") or "")
    if policy:
        reasons.append(f"selection_policy:{policy}")
    flags = row.get("flags")
    if isinstance(flags, list):
        reasons.extend(f"flag:{value}" for value in flags[:8])
    threshold_violations = row.get("threshold_violations")
    if isinstance(threshold_violations, list):
        reasons.extend(f"threshold:{value}" for value in threshold_violations[:8])
    warnings = row.get("warnings")
    if isinstance(warnings, list):
        reasons.extend(f"warning:{value}" for value in warnings[:8])
    features = row.get("best_quality_features")
    if isinstance(features, dict):
        for key, value in sorted(features.items()):
            if isinstance(value, bool) and value:
                reasons.append(str(key))
            elif key in {"threshold_localizer_dot", "threshold_heading_error_deg", "threshold_radio_alt_m"}:
                reasons.append(f"{key}:{value}")
        diagnosis = features.get("pid_tuning_diagnosis")
        if isinstance(diagnosis, dict) and diagnosis.get("primary"):
            reasons.append(f"pid:{diagnosis['primary']}")
    candidates = row.get("candidate_results")
    if isinstance(candidates, list) and candidates:
        rejected = sum(1 for item in candidates if isinstance(item, dict) and not item.get("quality_accepted"))
        reasons.append(f"candidates_rejected:{rejected}/{len(candidates)}")
        reference_repairs = 0
        reference_diagnoses: set[str] = set()
        reference_reasons: set[str] = set()
        pid_diagnoses: set[str] = set()
        for item in candidates:
            if not isinstance(item, dict):
                continue
            pid = item.get("pid_tuning_diagnosis")
            if isinstance(pid, dict) and pid.get("primary"):
                pid_diagnoses.add(str(pid["primary"]))
            reference = item.get("reference_diagnosis")
            if not isinstance(reference, dict):
                agreement = item.get("reference_agreement")
                if isinstance(agreement, dict):
                    reference = _reference_diagnosis_from_agreement(agreement)
            if not isinstance(reference, dict) or reference.get("available") is not True:
                continue
            diagnosis = reference.get("diagnosis")
            if diagnosis:
                reference_diagnoses.add(str(diagnosis))
            if reference.get("requires_reference_repair") is True:
                reference_repairs += 1
                reason = reference.get("reference_repair_reason")
                if reason:
                    reference_reasons.add(str(reason))
        reasons.extend(f"pid:{value}" for value in sorted(pid_diagnoses)[:4])
        reasons.extend(f"reference:{value}" for value in sorted(reference_diagnoses)[:4])
        reasons.extend(f"reference_reason:{value}" for value in sorted(reference_reasons)[:4])
        if reference_repairs:
            reasons.append(f"reference_repair_required:{reference_repairs}/{len(candidates)}")
    return reasons[:16]


def _needs_repair(row: dict[str, Any]) -> bool:
    if row.get("accepted") is False:
        return True
    if row.get("usable_for_supervised_training") is True or row.get("best_quality_accepted") is True:
        return False
    policy = str(row.get("selection_policy") or row.get("label_quality") or "")
    if policy in {"score_no_accepted", "no_accepted_profile"}:
        return True
    candidates = row.get("candidate_results")
    return bool(candidates) and all(isinstance(item, dict) and not item.get("quality_accepted") for item in candidates)


def _existing_entries(path: Path) -> dict[str, dict[str, Any]]:
    if not path.exists():
        return {}
    try:
        payload = _read_json(path)
    except (OSError, json.JSONDecodeError):
        return {}
    entries = payload.get("scenarios") if isinstance(payload, dict) else payload
    if not isinstance(entries, list):
        return {}
    result: dict[str, dict[str, Any]] = {}
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        name = str(entry.get("scenario_name") or entry.get("name") or "")
        if name:
            result[name] = entry
    return result


def _profile_name_from_quality_report(path: Path) -> str | None:
    parts = list(path.parts)
    for index in range(len(parts) - 1, -1, -1):
        part = parts[index]
        if part == "runs" and index + 1 < len(parts):
            return parts[index + 1]
    return None


def _has_parent_profile_results(path: Path) -> bool:
    return any((parent / "profile_results.json").exists() for parent in path.parents)


def _append_history(
    *,
    entries: dict[str, dict[str, Any]],
    name: str,
    now: str,
    profile_path: Path,
    row: dict[str, Any],
    history_item: dict[str, Any],
) -> tuple[int, int]:
    existing = entries.get(name)
    added = 0
    updated = 0
    if existing is None:
        added = 1
        existing = {
            "scenario_name": name,
            "status": "needs_profile_repair",
            "first_seen_at": now,
            "faults_enabled": _faults_enabled(row),
            "stress_tokens": _stress_tokens(row),
            "reason": "no accepted PID profile; keep out of readiness queue until focused repair exists",
            "history": [],
        }
        entries[name] = existing
    else:
        updated = 1
    existing["updated_at"] = now
    existing["last_run"] = history_item["run"]
    existing["last_best_profile"] = history_item.get("best_profile")
    existing["last_best_score"] = history_item.get("best_score")
    history = existing.get("history")
    if not isinstance(history, list):
        history = []
    marker = history_item.get("profile_results") or history_item.get("quality_report") or _relative(profile_path)
    previous_marker = history[-1].get("profile_results") or history[-1].get("quality_report") if history else None
    if not history or previous_marker != marker:
        history.append(history_item)
    existing["history"] = history[-10:]
    return added, updated


def update_repair_backlog(
    sweeps_dir: Path = DEFAULT_SWEEPS_DIR,
    out_path: Path = DEFAULT_OUT,
    preserve_existing: bool = False,
) -> dict[str, Any]:
    now = datetime.now().isoformat()
    entries = _existing_entries(out_path) if preserve_existing else {}
    added = 0
    updated = 0
    rows_seen = 0
    for profile_path, row in _iter_profile_rows(sweeps_dir):
        rows_seen += 1
        if not _needs_repair(row):
            continue
        name = _scenario_name(row)
        if not name:
            continue
        history_item = {
            "run": _relative(profile_path.parent),
            "profile_results": _relative(profile_path),
            "best_profile": row.get("best_profile"),
            "best_score": row.get("best_score"),
            "selection_policy": row.get("selection_policy"),
            "label_quality": row.get("label_quality"),
            "usable_for_supervised_training": row.get("usable_for_supervised_training"),
            "best_quality_accepted": row.get("best_quality_accepted"),
            "reasons": _quality_reasons(row),
        }
        added_delta, updated_delta = _append_history(
            entries=entries,
            name=name,
            now=now,
            profile_path=profile_path,
            row=row,
            history_item=history_item,
        )
        added += added_delta
        updated += updated_delta

    quality_reports_seen = 0
    for report_path, row in _iter_quality_reports(sweeps_dir):
        quality_reports_seen += 1
        if _has_parent_profile_results(report_path):
            continue
        if not _needs_repair(row):
            continue
        name = _scenario_name(row)
        if not name:
            continue
        history_item = {
            "run": _relative(report_path.parent),
            "quality_report": _relative(report_path),
            "best_profile": _profile_name_from_quality_report(report_path),
            "best_score": None,
            "selection_policy": "quality_report_rejected",
            "label_quality": "quality_report_rejected",
            "usable_for_supervised_training": False,
            "best_quality_accepted": False,
            "reasons": _quality_reasons(row),
        }
        added_delta, updated_delta = _append_history(
            entries=entries,
            name=name,
            now=now,
            profile_path=report_path,
            row=row,
            history_item=history_item,
        )
        added += added_delta
        updated += updated_delta

    scenarios = sorted(entries.values(), key=lambda item: str(item.get("scenario_name")))
    payload = {
        "schema_version": 1,
        "updated_at": now,
        "sweeps_dir": _relative(sweeps_dir),
        "rows_seen": rows_seen,
        "quality_reports_seen": quality_reports_seen,
        "scenario_count": len(scenarios),
        "added_or_seen_new": added,
        "updated_existing": updated,
        "scenarios": scenarios,
        "notes": [
            "By default this file is rebuilt from current sweep artifacts; pass --preserve-existing to keep manual entries.",
            "This backlog is a repair queue, not a permanent exclusion list.",
            "Readiness collection skips these scenarios unless --include-repair-backlog is used.",
            "Add focused PID profile banks for these cases, then rerun them explicitly.",
        ],
    }
    _write_json(out_path, payload)
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description="Update readiness repair backlog from rejected live profile sweeps.")
    parser.add_argument("--sweeps-dir", default=str(DEFAULT_SWEEPS_DIR))
    parser.add_argument("--out", default=str(DEFAULT_OUT))
    parser.add_argument("--preserve-existing", action="store_true")
    args = parser.parse_args()
    payload = update_repair_backlog(
        sweeps_dir=Path(args.sweeps_dir),
        out_path=Path(args.out),
        preserve_existing=args.preserve_existing,
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
