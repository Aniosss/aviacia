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

from scripts.train_neural_pid_tuner import _relative, _write_json, _write_jsonl  # noqa: E402


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _scenario_name_from_sweep(row: dict[str, Any]) -> str:
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    return str(scenario.get("name") or scenario.get("scenario_name") or "")


def _candidate_vector(candidate: dict[str, Any], keys: list[str]) -> dict[str, float] | None:
    for field in (
        "best_pid_corrections_from_v2_baseline",
        "best_pid_corrections",
        "pid_corrections",
        "corrections",
    ):
        payload = candidate.get(field)
        if isinstance(payload, dict):
            return {key: float(payload.get(key, 0.0)) for key in keys if _is_number(payload.get(key, 0.0))}
    return None


def _best_vector(row: dict[str, Any], keys: list[str]) -> dict[str, float] | None:
    payload = row.get("best_pid_corrections")
    if isinstance(payload, dict):
        return {key: float(payload.get(key, 0.0)) for key in keys if _is_number(payload.get(key, 0.0))}
    best_profile = row.get("best_profile")
    for candidate in row.get("candidate_results", []):
        if isinstance(candidate, dict) and candidate.get("profile") == best_profile:
            return _candidate_vector(candidate, keys)
    return None


def _distance(left: dict[str, float], right: dict[str, float], keys: list[str]) -> float:
    values = [(left.get(key, 0.0) - right.get(key, 0.0)) ** 2 for key in keys]
    return math.sqrt(sum(values) / max(len(values), 1))


def _nearest_candidate(
    predicted: dict[str, float],
    sweep_row: dict[str, Any],
    keys: list[str],
) -> tuple[str | None, float | None]:
    best_name: str | None = None
    best_distance: float | None = None
    for candidate in sweep_row.get("candidate_results", []):
        if not isinstance(candidate, dict):
            continue
        vector = _candidate_vector(candidate, keys)
        if not vector:
            continue
        distance = _distance(predicted, vector, keys)
        if best_distance is None or distance < best_distance:
            best_distance = distance
            best_name = str(candidate.get("profile") or "")
    return best_name, best_distance


def compare_advisory_to_sweep(
    advisory_jsonl: Path,
    profile_results_json: Path,
    out_dir: Path,
) -> dict[str, Any]:
    advisories = _read_jsonl(advisory_jsonl)
    sweep_rows = _read_json(profile_results_json)
    if not isinstance(sweep_rows, list):
        raise ValueError(f"profile_results must be a list: {profile_results_json}")
    sweep_by_name = {_scenario_name_from_sweep(row): row for row in sweep_rows if isinstance(row, dict)}

    rows: list[dict[str, Any]] = []
    matched = 0
    vector_compared = 0
    nearest_available_count = 0
    nearest_match_count = 0
    shield_activation_count = 0
    shield_fallback_count = 0
    for advisory in advisories:
        scenario_name = str(advisory.get("scenario_name") or "")
        raw_predicted = advisory.get("predicted_pid_corrections")
        if not isinstance(raw_predicted, dict):
            raw_predicted = {}
        shielded = advisory.get("shielded_pid_corrections")
        shield = advisory.get("shield") if isinstance(advisory.get("shield"), dict) else {}
        fallback_required = bool(advisory.get("fallback_to_baseline_required"))
        shield_activation_count += int(shield.get("activation_count") or 0)
        shield_fallback_count += 1 if fallback_required else 0
        predicted = shielded if isinstance(shielded, dict) and not fallback_required else raw_predicted
        keys = [key for key in advisory.get("target_keys", []) if isinstance(key, str)]
        sweep_row = sweep_by_name.get(scenario_name)
        if sweep_row is None:
            rows.append(
                {
                    "scenario_name": scenario_name,
                    "matched_sweep": False,
                    "reason": "scenario_not_found_in_profile_results",
                }
            )
            continue

        matched += 1
        actual_vector = _best_vector(sweep_row, keys)
        nearest_profile, nearest_distance = _nearest_candidate(predicted, sweep_row, keys)
        actual_best_profile = sweep_row.get("best_profile")
        nearest_matches_best = nearest_profile is not None and nearest_profile == actual_best_profile
        if nearest_profile is not None:
            nearest_available_count += 1
            if nearest_matches_best:
                nearest_match_count += 1

        absolute_error: dict[str, float] = {}
        rmse = None
        if actual_vector:
            vector_compared += 1
            for key in keys:
                absolute_error[key] = abs(float(predicted.get(key, 0.0)) - float(actual_vector.get(key, 0.0)))
            rmse = _distance({key: float(predicted.get(key, 0.0)) for key in keys}, actual_vector, keys)

        rows.append(
            {
                "scenario_name": scenario_name,
                "matched_sweep": True,
                "fault_category": advisory.get("fault_category"),
                "actual_best_profile": actual_best_profile,
                "sweep_selection_policy": sweep_row.get("selection_policy"),
                "sweep_best_quality_accepted": sweep_row.get("best_quality_accepted"),
                "nearest_candidate_to_prediction": nearest_profile,
                "nearest_candidate_distance": nearest_distance,
                "nearest_candidate_matches_actual_best": nearest_matches_best,
                "prediction_vs_best_rmse": rmse,
                "absolute_error": absolute_error,
                "predicted_pid_corrections": predicted,
                "raw_predicted_pid_corrections": raw_predicted,
                "shielded_pid_corrections": shielded,
                "shield_activation_count": int(shield.get("activation_count") or 0),
                "shield_penalty": float(shield.get("penalty") or 0.0),
                "fallback_to_baseline_required": fallback_required,
                "actual_best_pid_corrections": actual_vector,
            }
        )

    rmse_values = [row["prediction_vs_best_rmse"] for row in rows if _is_number(row.get("prediction_vs_best_rmse"))]
    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "advisory_jsonl": _relative(advisory_jsonl),
        "profile_results_json": _relative(profile_results_json),
        "out_dir": _relative(out_dir),
        "advisory_count": len(advisories),
        "matched_sweep_count": matched,
        "vector_compared_count": vector_compared,
        "nearest_candidate_available_count": nearest_available_count,
        "nearest_profile_match_rate": None if nearest_available_count == 0 else nearest_match_count / nearest_available_count,
        "prediction_vs_best_rmse_mean": None if not rmse_values else sum(rmse_values) / len(rmse_values),
        "shield_activation_count": shield_activation_count,
        "shield_fallback_count": shield_fallback_count,
        "all_records_passed_shield_without_fallback": shield_fallback_count == 0,
        "fault_categories": dict(Counter(row.get("fault_category") for row in rows if row.get("fault_category"))),
        "comparison_jsonl": _relative(out_dir / "shadow_vs_sweep.jsonl"),
        "notes": [
            "This is an offline shadow comparison. It does not prove the neural suggestion is safe to apply live.",
            "When shielded_pid_corrections are present and no fallback is required, nearest-candidate comparison uses the shielded vector.",
            "If candidate correction vectors are missing in profile_results, nearest-candidate matching may be unavailable.",
        ],
    }

    _write_jsonl(out_dir / "shadow_vs_sweep.jsonl", rows)
    _write_json(out_dir / "summary.json", summary)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare neural-PID shadow advisories against later sweep-selected best profiles.")
    parser.add_argument("--advisory-jsonl", required=True)
    parser.add_argument("--profile-results", required=True)
    parser.add_argument("--out-dir", default=None)
    args = parser.parse_args()

    advisory_path = Path(args.advisory_jsonl)
    profile_results_path = Path(args.profile_results)
    out_dir = Path(args.out_dir) if args.out_dir else advisory_path.parent / "comparison"
    summary = compare_advisory_to_sweep(advisory_path, profile_results_path, out_dir)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
