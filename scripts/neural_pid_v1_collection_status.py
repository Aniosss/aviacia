from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_QUEUE_SUMMARY = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_collection_plan.json"
DEFAULT_NEXT_BATCH = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_next_batch_scenarios.json"
DEFAULT_SHADOW_ROOT = ROOT / "runs" / "shadow_advisory"
DEFAULT_SWEEP_ROOT = ROOT / "runs" / "sweeps"
DEFAULT_OUT = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "status.json"
DEFAULT_REFRESH_MANIFEST = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "last_refresh.json"
DEFAULT_STALE_RUNNING_AFTER_S = 900.0
FOCUS_FAULT_TOKENS = (
    "sensor_bias",
    "sensor_noise",
    "stabilizer_bias",
    "engine_asymmetry",
    "wind_gust",
)
FAULT_CATEGORY_ALIASES = {
    "sensor_bias_noise": ("sensor_bias", "sensor_noise"),
    "flap_gear_config": ("flap_misconfig", "gear_misconfig"),
}


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _parse_datetime(value: Any) -> datetime | None:
    if not isinstance(value, str) or not value:
        return None
    try:
        return datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None


def _last_refresh_time(path: Path) -> datetime | None:
    if not path.exists():
        return None
    try:
        payload = _read_json(path)
    except (OSError, json.JSONDecodeError):
        return None
    return _parse_datetime(payload.get("created_at")) if isinstance(payload, dict) else None


def _is_after(left: datetime | None, right: datetime | None) -> bool:
    if left is None or right is None:
        return False
    if left.tzinfo is not None and right.tzinfo is None:
        left = left.replace(tzinfo=None)
    elif left.tzinfo is None and right.tzinfo is not None:
        right = right.replace(tzinfo=None)
    return left > right


def _seconds_since(value: Any, now: datetime | None = None) -> float | None:
    timestamp = _parse_datetime(value)
    if timestamp is None:
        return None
    current = now or datetime.now()
    if timestamp.tzinfo is not None and current.tzinfo is None:
        timestamp = timestamp.replace(tzinfo=None)
    elif timestamp.tzinfo is None and current.tzinfo is not None:
        current = current.replace(tzinfo=None)
    return max((current - timestamp).total_seconds(), 0.0)


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _fault_category_from_row(row: dict[str, Any]) -> str:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    return str(conditions.get("fault_category") or scenario.get("fault_category") or "none")


def _scenario_name_from_row(row: dict[str, Any]) -> str:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    return str(
        conditions.get("scenario_name")
        or conditions.get("name")
        or scenario.get("scenario_name")
        or scenario.get("name")
        or row.get("label_id")
        or ""
    )


def _fault_category_from_scenario(scenario: dict[str, Any]) -> str:
    if scenario.get("fault_category"):
        return str(scenario["fault_category"])
    faults = scenario.get("faults") if isinstance(scenario.get("faults"), dict) else {}
    enabled = faults.get("enabled") if isinstance(faults.get("enabled"), list) else []
    enabled = [str(item) for item in enabled if item]
    return "+".join(enabled) if enabled else "none"


def _fault_tokens(category: str) -> set[str]:
    tokens = {token for token in str(category or "").split("+") if token and token != "none"}
    expanded = set(tokens)
    for token in tokens:
        expanded.update(FAULT_CATEGORY_ALIASES.get(token, ()))
    return expanded


def _load_scenarios(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    payload = _read_json(path)
    if isinstance(payload, list):
        return [item for item in payload if isinstance(item, dict)]
    if isinstance(payload, dict) and isinstance(payload.get("scenarios"), list):
        return [item for item in payload["scenarios"] if isinstance(item, dict)]
    if isinstance(payload, dict):
        return [payload]
    return []


def _load_shadow_runs(root: Path) -> list[dict[str, Any]]:
    if not root.exists():
        return []
    runs: list[dict[str, Any]] = []
    for summary_path in sorted(root.glob("*/summary.json")):
        try:
            summary = _read_json(summary_path)
        except (OSError, json.JSONDecodeError):
            continue
        if not isinstance(summary, dict):
            continue
        advisory_path = ROOT / summary.get("advisory_jsonl", "")
        if not advisory_path.exists():
            advisory_path = summary_path.parent / "advisory.jsonl"
        runs.append(
            {
                "run_id": summary.get("run_id") or summary_path.parent.name,
                "created_at": summary.get("created_at"),
                "scenario_count": summary.get("scenario_count"),
                "target_count": summary.get("target_count"),
                "applied_to_controller": summary.get("applied_to_controller"),
                "fault_categories": summary.get("fault_categories", {}),
                "summary_json": _relative(summary_path),
                "advisory_jsonl": _relative(advisory_path),
                "has_comparison": (summary_path.parent / "comparison" / "summary.json").exists(),
            }
        )
    return sorted(runs, key=lambda item: str(item.get("created_at") or ""), reverse=True)


def _command_value(command: Any, option: str) -> str | None:
    if not isinstance(command, list):
        return None
    values = [str(item) for item in command]
    try:
        index = values.index(option)
    except ValueError:
        return None
    if index + 1 >= len(values):
        return None
    return values[index + 1]


def _command_has_flag(command: Any, flag: str) -> bool:
    return isinstance(command, list) and flag in {str(item) for item in command}


def _manifest_int(manifest: dict[str, Any], key: str, option: str, default: int) -> int:
    value = manifest.get(key)
    if isinstance(value, int) and not isinstance(value, bool):
        return value
    raw = _command_value(manifest.get("command"), option)
    try:
        return int(raw) if raw is not None else default
    except ValueError:
        return default


def _load_collection_manifests(root: Path, stale_running_after_s: float = DEFAULT_STALE_RUNNING_AFTER_S) -> list[dict[str, Any]]:
    if not root.exists():
        return []
    manifests: list[dict[str, Any]] = []
    now = datetime.now()
    for manifest_path in sorted(root.glob("*/collection_manifest.json")):
        try:
            manifest = _read_json(manifest_path)
        except (OSError, json.JSONDecodeError):
            continue
        if not isinstance(manifest, dict):
            continue
        start = _manifest_int(manifest, "start", "--start", 0)
        limit = _manifest_int(manifest, "limit", "--limit", int(manifest.get("selected_count") or 0))
        selected_count = _manifest_int(manifest, "selected_count", "--limit", 0)
        dry_run = bool(manifest.get("dry_run")) or _command_has_flag(manifest.get("command"), "--dry-run")
        telemetry_wait = manifest.get("telemetry_wait") if isinstance(manifest.get("telemetry_wait"), dict) else {}
        profile_results = manifest.get("profile_results")
        profile_results_path = None
        if profile_results:
            profile_results_path = Path(str(profile_results))
            if not profile_results_path.is_absolute():
                profile_results_path = ROOT / profile_results_path
        profile_results_exists = bool(profile_results_path and profile_results_path.exists())
        status = manifest.get("status")
        age_s = _seconds_since(manifest.get("created_at"), now)
        stale_running = (
            status == "running"
            and not dry_run
            and not profile_results_exists
            and age_s is not None
            and age_s >= max(stale_running_after_s, 0.0)
        )
        effective_status = "stale_running" if stale_running else status
        manifests.append(
            {
                "batch_id": manifest_path.parent.name,
                "created_at": manifest.get("created_at"),
                "status": status,
                "effective_status": effective_status,
                "stale_running": stale_running,
                "age_s": age_s,
                "dry_run": dry_run,
                "start": start,
                "limit": limit,
                "selected_count": selected_count,
                "selected_range": manifest.get("selected_range")
                if isinstance(manifest.get("selected_range"), dict)
                else {"start": start, "end_exclusive": start + selected_count, "count": selected_count},
                "returncode": manifest.get("returncode"),
                "out_dir": manifest.get("out_dir"),
                "manifest_json": _relative(manifest_path),
                "profile_results": profile_results,
                "profile_results_exists": profile_results_exists,
                "probe_stage": (manifest.get("probe") or {}).get("stage") if isinstance(manifest.get("probe"), dict) else None,
                "probe_packet_count": (manifest.get("probe") or {}).get("packet_count")
                if isinstance(manifest.get("probe"), dict)
                else None,
                "telemetry_wait_enabled": telemetry_wait.get("enabled"),
                "telemetry_wait_attempt_count": telemetry_wait.get("attempt_count"),
                "telemetry_wait_ok": telemetry_wait.get("ok"),
                "applied_neural_pid_to_controller": manifest.get("applied_neural_pid_to_controller"),
            }
        )
    return sorted(manifests, key=lambda item: str(item.get("created_at") or ""), reverse=True)


def _scenario_name_from_scenario(scenario: dict[str, Any]) -> str:
    return str(scenario.get("name") or scenario.get("scenario_name") or "")


def _profile_results_path(manifest: dict[str, Any]) -> Path | None:
    profile_results = manifest.get("profile_results")
    if not profile_results:
        return None
    path = Path(str(profile_results))
    if not path.is_absolute():
        path = ROOT / path
    return path


def _scenario_name_from_profile_result(result: dict[str, Any]) -> str:
    scenario = result.get("scenario") if isinstance(result.get("scenario"), dict) else {}
    return str(scenario.get("name") or scenario.get("scenario_name") or result.get("scenario_name") or "")


def _profile_result_accepted(result: dict[str, Any]) -> bool:
    if isinstance(result.get("best_quality_accepted"), bool):
        return bool(result["best_quality_accepted"])
    for candidate in result.get("candidate_results") or []:
        if not isinstance(candidate, dict):
            continue
        score = candidate.get("score") if isinstance(candidate.get("score"), dict) else {}
        if score.get("accepted") is True:
            return True
    return False


def _completed_live_scenarios(collection_manifests: list[dict[str, Any]]) -> tuple[set[str], set[str], dict[str, datetime | None]]:
    completed: set[str] = set()
    accepted: set[str] = set()
    accepted_times: dict[str, datetime | None] = {}
    for manifest in collection_manifests:
        if manifest.get("status") != "completed" or manifest.get("dry_run"):
            continue
        manifest_time = _parse_datetime(manifest.get("created_at"))
        profile_results_path = _profile_results_path(manifest)
        if profile_results_path is None:
            continue
        if not profile_results_path.exists():
            continue
        try:
            payload = _read_json(profile_results_path)
        except (OSError, json.JSONDecodeError):
            continue
        results = payload if isinstance(payload, list) else [payload]
        for result in results:
            if not isinstance(result, dict):
                continue
            name = _scenario_name_from_profile_result(result)
            if not name:
                continue
            completed.add(name)
            if _profile_result_accepted(result):
                accepted.add(name)
                previous_time = accepted_times.get(name)
                if previous_time is None or (manifest_time is not None and manifest_time > previous_time):
                    accepted_times[name] = manifest_time
    return completed, accepted, accepted_times


def _next_collection_recommendation(
    next_batch: list[dict[str, Any]],
    labeled_scenarios: set[str],
    collection_manifests: list[dict[str, Any]],
    last_refresh_time: datetime | None = None,
) -> dict[str, Any]:
    names = [_scenario_name_from_scenario(scenario) for scenario in next_batch]
    completed_scenarios, accepted_completed_scenarios, accepted_completed_times = _completed_live_scenarios(collection_manifests)
    completed_indices = {index for index, name in enumerate(names) if name and name in completed_scenarios}
    labeled_indices = {index for index, name in enumerate(names) if name and name in labeled_scenarios}
    pending_refresh_scenarios = sorted(
        name
        for name in accepted_completed_scenarios - labeled_scenarios
        if last_refresh_time is None
        or accepted_completed_times.get(name) is None
        or _is_after(accepted_completed_times[name], last_refresh_time)
    )
    pending_refresh_indices = sorted(
        index for index, name in enumerate(names) if name and name in pending_refresh_scenarios
    )
    if pending_refresh_indices:
        return {
            "kind": "refresh_after_completed_live_batch",
            "next_start": None,
            "next_scenario_name": None,
            "pending_refresh_indices": pending_refresh_indices,
            "pending_refresh_scenarios": pending_refresh_scenarios,
            "completed_live_indices": sorted(completed_indices),
            "completed_live_scenarios": sorted(completed_scenarios),
            "accepted_completed_live_scenarios": sorted(accepted_completed_scenarios),
            "labeled_indices": sorted(labeled_indices),
            "command": "python .\\scripts\\refresh_neural_pid_v1_artifacts.py",
        }

    closed = completed_indices | labeled_indices
    next_start = next((index for index in range(len(next_batch)) if index not in closed), None)
    if next_start is None:
        return {
            "kind": "next_batch_exhausted",
            "next_start": None,
            "next_scenario_name": None,
            "pending_refresh_indices": [],
            "pending_refresh_scenarios": [],
            "completed_live_indices": sorted(completed_indices),
            "completed_live_scenarios": sorted(completed_scenarios),
            "accepted_completed_live_scenarios": sorted(accepted_completed_scenarios),
            "labeled_indices": sorted(labeled_indices),
            "command": "python .\\scripts\\plan_neural_pid_dataset_v1_collection.py --target-min-labels 120 --target-max-labels 150",
        }
    return {
        "kind": "run_next_live_batch",
        "next_start": next_start,
        "next_scenario_name": names[next_start],
        "pending_refresh_indices": [],
        "pending_refresh_scenarios": [],
        "completed_live_indices": sorted(completed_indices),
        "completed_live_scenarios": sorted(completed_scenarios),
        "accepted_completed_live_scenarios": sorted(accepted_completed_scenarios),
        "labeled_indices": sorted(labeled_indices),
        "command": (
            "python .\\scripts\\run_neural_pid_v1_collection_batch.py "
            f"--start {next_start} --limit 1 --post-spawn-precheck --post-spawn-retries 2 "
            "--early-reject --wait-for-telemetry"
        ),
    }


def build_status(
    dataset_path: Path = DEFAULT_DATASET,
    queue_summary_path: Path = DEFAULT_QUEUE_SUMMARY,
    next_batch_path: Path = DEFAULT_NEXT_BATCH,
    shadow_root: Path = DEFAULT_SHADOW_ROOT,
    sweep_root: Path = DEFAULT_SWEEP_ROOT,
    refresh_manifest_path: Path = DEFAULT_REFRESH_MANIFEST,
    stale_running_after_s: float = DEFAULT_STALE_RUNNING_AFTER_S,
) -> dict[str, Any]:
    if refresh_manifest_path == DEFAULT_REFRESH_MANIFEST and next_batch_path != DEFAULT_NEXT_BATCH:
        refresh_manifest_path = next_batch_path.parent / "last_refresh.json"
    rows = _read_jsonl(dataset_path)
    next_batch = _load_scenarios(next_batch_path)
    queue_summary = _read_json(queue_summary_path) if queue_summary_path.exists() else {}
    by_fault = Counter(_fault_category_from_row(row) for row in rows)
    next_by_fault = Counter(_fault_category_from_scenario(scenario) for scenario in next_batch)

    labeled_scenarios = {_scenario_name_from_row(row) for row in rows if _scenario_name_from_row(row)}
    queued_scenarios = {str(scenario.get("name") or "") for scenario in next_batch if scenario.get("name")}
    already_labeled_in_next_batch = sorted(labeled_scenarios.intersection(queued_scenarios))

    target_min = int(queue_summary.get("target_min_labels") or queue_summary.get("target_min") or 120)
    target_max = int(queue_summary.get("target_max_labels") or queue_summary.get("target_max") or 150)
    current_count = len(rows)
    focus_counts = {
        token: sum(count for category, count in by_fault.items() if token in _fault_tokens(category))
        for token in FOCUS_FAULT_TOKENS
    }
    next_focus_counts = {
        token: sum(count for category, count in next_by_fault.items() if token in _fault_tokens(category))
        for token in FOCUS_FAULT_TOKENS
    }
    shadow_runs = _load_shadow_runs(shadow_root)
    collection_manifests = _load_collection_manifests(sweep_root, stale_running_after_s=stale_running_after_s)
    last_refresh = _last_refresh_time(refresh_manifest_path)
    recommendation = _next_collection_recommendation(next_batch, labeled_scenarios, collection_manifests, last_refresh)
    stale_running_manifests = [manifest for manifest in collection_manifests if manifest.get("stale_running") is True]

    return {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "queue_summary": _relative(queue_summary_path),
        "next_batch": _relative(next_batch_path),
        "current_label_count": current_count,
        "target_min_labels": target_min,
        "target_max_labels": target_max,
        "needed_for_min": max(target_min - current_count, 0),
        "needed_for_max": max(target_max - current_count, 0),
        "by_fault_category": dict(sorted(by_fault.items())),
        "focus_fault_counts": focus_counts,
        "next_batch_count": len(next_batch),
        "next_batch_by_fault_category": dict(sorted(next_by_fault.items())),
        "next_batch_focus_fault_counts": next_focus_counts,
        "already_labeled_in_next_batch": already_labeled_in_next_batch,
        "shadow_runs": shadow_runs,
        "latest_shadow_run": shadow_runs[0] if shadow_runs else None,
        "collection_manifests": collection_manifests,
        "last_refresh_manifest": _relative(refresh_manifest_path),
        "last_refresh_created_at": None if last_refresh is None else last_refresh.isoformat(),
        "latest_collection_manifest": collection_manifests[0] if collection_manifests else None,
        "stale_running_after_s": stale_running_after_s,
        "stale_running_count": len(stale_running_manifests),
        "stale_running_manifests": stale_running_manifests,
        "next_collection_recommendation": recommendation,
        "next_live_command": recommendation["command"],
        "status_notes": [
            "Neural PID remains advisory-only; use collection manifests to confirm applied_neural_pid_to_controller=false.",
            "A new dataset label requires a live sweep profile_results.json plus dataset rebuild.",
            "If latest collection status is telemetry_unavailable, start X-Plane/XPPython telemetry before retrying.",
            "If next recommendation is refresh_after_completed_live_batch, rebuild dataset/model before launching the next index.",
        ],
    }


def render_markdown(status: dict[str, Any]) -> str:
    latest_collection = status.get("latest_collection_manifest") or {}
    latest_shadow = status.get("latest_shadow_run") or {}
    lines = [
        "# Neural-PID v1 Collection Status",
        "",
        f"Created: {status['created_at']}",
        "",
        "## Dataset",
        "",
        f"- Labels: `{status['current_label_count']}`",
        f"- Target: `{status['target_min_labels']}-{status['target_max_labels']}`",
        f"- Needed for minimum: `{status['needed_for_min']}`",
        f"- Needed for max target: `{status['needed_for_max']}`",
        f"- Next batch scenarios: `{status['next_batch_count']}`",
        "",
        "## Focus Fault Coverage",
        "",
        "| Fault token | Current labels | Next batch |",
        "| --- | ---: | ---: |",
    ]
    for token in FOCUS_FAULT_TOKENS:
        lines.append(
            f"| `{token}` | {status['focus_fault_counts'].get(token, 0)} | {status['next_batch_focus_fault_counts'].get(token, 0)} |"
        )
    lines.extend(
        [
            "",
            "## Shadow / Live Status",
            "",
            f"- Latest shadow run: `{latest_shadow.get('run_id', 'none')}`",
            f"- Latest shadow scenarios: `{latest_shadow.get('scenario_count', 'n/a')}`",
            f"- Latest collection batch: `{latest_collection.get('batch_id', 'none')}`",
            f"- Latest collection status: `{latest_collection.get('status', 'none')}`",
            f"- Latest effective status: `{latest_collection.get('effective_status', latest_collection.get('status', 'none'))}`",
            f"- Stale running batches: `{status.get('stale_running_count', 0)}`",
            f"- Latest telemetry packets: `{latest_collection.get('probe_packet_count', 'n/a')}`",
            f"- Latest telemetry wait attempts: `{latest_collection.get('telemetry_wait_attempt_count', 'n/a')}`",
            f"- Neural applied to controller: `{latest_collection.get('applied_neural_pid_to_controller', False)}`",
            f"- Next recommendation: `{status['next_collection_recommendation']['kind']}`",
            f"- Next scenario: `{status['next_collection_recommendation'].get('next_scenario_name') or 'n/a'}`",
            "",
            "## Next Command",
            "",
            "```powershell",
            status["next_live_command"],
            "```",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Summarize Neural-PID v1 collection, shadow, and live batch status.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--queue-summary", default=str(DEFAULT_QUEUE_SUMMARY))
    parser.add_argument("--next-batch", default=str(DEFAULT_NEXT_BATCH))
    parser.add_argument("--shadow-root", default=str(DEFAULT_SHADOW_ROOT))
    parser.add_argument("--sweep-root", default=str(DEFAULT_SWEEP_ROOT))
    parser.add_argument("--refresh-manifest", default=str(DEFAULT_REFRESH_MANIFEST))
    parser.add_argument("--stale-running-after-s", type=float, default=DEFAULT_STALE_RUNNING_AFTER_S)
    parser.add_argument("--out", default=str(DEFAULT_OUT))
    parser.add_argument("--markdown", default=str(DEFAULT_OUT.with_suffix(".md")))
    args = parser.parse_args()

    status = build_status(
        dataset_path=Path(args.dataset),
        queue_summary_path=Path(args.queue_summary),
        next_batch_path=Path(args.next_batch),
        shadow_root=Path(args.shadow_root),
        sweep_root=Path(args.sweep_root),
        refresh_manifest_path=Path(args.refresh_manifest),
        stale_running_after_s=args.stale_running_after_s,
    )
    out_path = Path(args.out)
    _write_json(out_path, status)
    markdown_path = Path(args.markdown)
    markdown_path.parent.mkdir(parents=True, exist_ok=True)
    markdown_path.write_text(render_markdown(status), encoding="utf-8")
    print(json.dumps(status, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
