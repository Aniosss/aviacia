from __future__ import annotations

import argparse
import json
import math
import re
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.run_pid_candidate_sweep import (  # noqa: E402
    _best_quality_features,
    _choose_best_candidate,
    _profile_delta,
    _scenario_conditions,
    _score_collection,
    _with_pid_tuning_diagnosis,
)


DEFAULT_BASE_CONFIG = ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json"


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


def _safe_score(value: Any) -> float:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return math.inf


def _scenario_index(batch_dir: Path) -> int:
    names = sorted((batch_dir / "scenario_inputs").glob("*.json"))
    if not names:
        return 0
    match = re.match(r"^(\d+)_", names[0].name)
    return int(match.group(1)) if match else 0


def _selected_scenario(batch_dir: Path) -> dict[str, Any]:
    scenario_files = sorted((batch_dir / "scenario_inputs").glob("*.json"))
    if not scenario_files:
        raise FileNotFoundError(f"No scenario_inputs/*.json found under {batch_dir}")
    payload = _read_json(scenario_files[0])
    if isinstance(payload, list):
        payload = next((item for item in payload if isinstance(item, dict)), None)
    if not isinstance(payload, dict):
        raise ValueError(f"Expected scenario dict in {scenario_files[0]}")
    return payload


def _candidate_from_profile_run(profile_dir: Path) -> dict[str, Any] | None:
    manifest_path = profile_dir / "manifest.json"
    results_path = profile_dir / "results.json"
    if not manifest_path.exists() or not results_path.exists():
        return None
    manifest = _read_json(manifest_path)
    results = _read_json(results_path)
    if not isinstance(manifest, dict) or not isinstance(results, list) or not results:
        return None
    result = next((item for item in results if isinstance(item, dict)), None)
    if result is None:
        return None

    config = Path(str(manifest.get("controller_config") or ""))
    scenario_name = str(result.get("scenario") or "")
    try:
        scored = _score_collection(profile_dir, config, scenario_name)
    except Exception as exc:
        scored = {
            "quality": None,
            "score": None,
            "telemetry_jsonl": None,
            "score_error": f"{type(exc).__name__}: {exc}",
        }
    return _with_pid_tuning_diagnosis(
        {
            "profile": profile_dir.parent.name,
            "config": _relative(config),
            "generated_from": None,
            "collect_ok": bool(result.get("ok")),
            "collect_returncode": result.get("controller_returncode"),
            "collect_stage": result.get("stage"),
            "unsafe_reason": result.get("unsafe_reason"),
            "duration_s": result.get("duration_s"),
            "health_check": result.get("health_check"),
            "first_controller_snapshot": result.get("first_controller_snapshot"),
            "last_controller_snapshot": result.get("last_controller_snapshot"),
            "early_reject_snapshot": result.get("early_reject_snapshot"),
            "midcourse_reject_snapshot": result.get("midcourse_reject_snapshot"),
            **scored,
        }
    )


def recover_batch(batch_dir: Path, base_config: Path = DEFAULT_BASE_CONFIG) -> dict[str, Any]:
    batch_dir = batch_dir.resolve()
    scenario = _selected_scenario(batch_dir)
    scenario_index = _scenario_index(batch_dir)
    candidate_results: list[dict[str, Any]] = []
    for profile_dir in sorted((batch_dir / "runs").glob("*/*")):
        if not profile_dir.is_dir():
            continue
        candidate = _candidate_from_profile_run(profile_dir)
        if candidate is not None:
            candidate_results.append(candidate)
    best, selection_policy = _choose_best_candidate(candidate_results, "accepted_then_objective")
    best_quality_accepted = bool(best and isinstance(best.get("quality"), dict) and best["quality"].get("accepted") is True)
    best_config = Path(best["config"]) if best and best.get("config") else None
    if best_config is not None and not best_config.is_absolute():
        best_config = ROOT / best_config
    best_pid_corrections: dict[str, float] = {}
    if best_config is not None and best_config.exists() and base_config.exists():
        best_pid_corrections = _profile_delta(base_config, best_config)

    row = {
        "scenario": _scenario_conditions(scenario),
        "candidate_results": candidate_results,
        "best_profile": None if best is None else best.get("profile"),
        "best_score": None if best is None else (best.get("score") or {}).get("score"),
        "selection_policy": selection_policy,
        "profile_routing": "recovered_partial_batch",
        "profile_manifest": None,
        "large_offset_profile_threshold_nm": None,
        "best_quality_accepted": best_quality_accepted,
        "usable_for_supervised_training": best_quality_accepted,
        "label_quality": "accepted" if best_quality_accepted else selection_policy,
        "best_quality_features": _best_quality_features(best, selection_policy),
        "best_pid_corrections": best_pid_corrections,
        "recovered_partial_batch": True,
    }
    profile_results_path = batch_dir / "profile_results.json"
    _write_json(profile_results_path, [row])

    existing_manifest = {}
    manifest_path = batch_dir / "collection_manifest.json"
    if manifest_path.exists():
        try:
            payload = _read_json(manifest_path)
            if isinstance(payload, dict):
                existing_manifest = payload
        except (OSError, json.JSONDecodeError):
            existing_manifest = {}
    manifest = {
        **existing_manifest,
        "schema_version": 1,
        "created_at": existing_manifest.get("created_at") or datetime.now().isoformat(),
        "recovered_at": datetime.now().isoformat(),
        "status": "completed",
        "returncode": existing_manifest.get("returncode"),
        "dry_run": bool(existing_manifest.get("dry_run", False)),
        "start": int(existing_manifest.get("start") or scenario_index),
        "limit": int(existing_manifest.get("limit") or 1),
        "scenario_count": existing_manifest.get("scenario_count"),
        "selected_count": int(existing_manifest.get("selected_count") or 1),
        "selected_range": existing_manifest.get("selected_range")
        or {"start": scenario_index, "end_exclusive": scenario_index + 1, "count": 1},
        "scenarios": existing_manifest.get("scenarios") or _relative(batch_dir / "scenario_inputs"),
        "out_dir": _relative(batch_dir),
        "profile_results": _relative(profile_results_path),
        "recovered_partial_batch": True,
        "recovery_notes": [
            "Recovered from per-profile run outputs after the collection wrapper did not write top-level profile_results.json.",
            "Rows marked usable_for_supervised_training=false remain diagnostics/repair backlog entries, not training labels.",
        ],
        "applied_neural_pid_to_controller": False,
    }
    _write_json(manifest_path, manifest)
    return {
        "batch_dir": _relative(batch_dir),
        "profile_results": _relative(profile_results_path),
        "collection_manifest": _relative(manifest_path),
        "candidate_count": len(candidate_results),
        "best_profile": row["best_profile"],
        "best_quality_accepted": best_quality_accepted,
        "usable_for_supervised_training": row["usable_for_supervised_training"],
        "selection_policy": selection_policy,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Recover a partial neural-PID collection batch into status-compatible artifacts.")
    parser.add_argument("batch_dir")
    parser.add_argument("--base-config", default=str(DEFAULT_BASE_CONFIG))
    args = parser.parse_args()
    result = recover_batch(Path(args.batch_dir), Path(args.base_config))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
