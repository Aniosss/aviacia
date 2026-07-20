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

from scripts.train_neural_pid_tuner import _read_jsonl  # noqa: E402


DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_SCENARIOS = ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "all.json"
DEFAULT_READINESS = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_gate.json"
DEFAULT_OUT_DIR = ROOT / "datasets" / "neural_pid_v1_collection_plan"
DEFAULT_REPAIR_BACKLOG = DEFAULT_OUT_DIR / "readiness_repair_backlog.json"
FOCUS_FAULTS = (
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


def _load_scenarios(path: Path) -> list[dict[str, Any]]:
    payload = _read_json(path)
    if isinstance(payload, list):
        return [item for item in payload if isinstance(item, dict)]
    if isinstance(payload, dict) and isinstance(payload.get("scenarios"), list):
        return [item for item in payload["scenarios"] if isinstance(item, dict)]
    raise ValueError(f"scenario file must contain a list or scenarios list: {path}")


def _load_repair_backlog(path: Path) -> dict[str, dict[str, Any]]:
    if not path.exists():
        return {}
    payload = _read_json(path)
    entries = payload.get("scenarios") if isinstance(payload, dict) else payload
    if not isinstance(entries, list):
        return {}
    backlog: dict[str, dict[str, Any]] = {}
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        name = str(entry.get("scenario_name") or entry.get("name") or "")
        if not name:
            continue
        status = str(entry.get("status") or "needs_profile_repair")
        if status in {"needs_profile_repair", "blocked_until_repair", "quarantined"}:
            backlog[name] = entry
    return backlog


def _scenario_name(row_or_scenario: dict[str, Any]) -> str:
    conditions = row_or_scenario.get("conditions") if isinstance(row_or_scenario.get("conditions"), dict) else {}
    return str(
        conditions.get("scenario_name")
        or conditions.get("name")
        or row_or_scenario.get("name")
        or row_or_scenario.get("scenario_name")
        or row_or_scenario.get("label_id")
        or ""
    )


def _faults_enabled(item: dict[str, Any]) -> list[str]:
    conditions = item.get("conditions") if isinstance(item.get("conditions"), dict) else {}
    if isinstance(conditions.get("faults_enabled"), list):
        return [str(value) for value in conditions["faults_enabled"] if value]
    faults = item.get("faults") if isinstance(item.get("faults"), dict) else {}
    enabled = faults.get("enabled")
    if isinstance(enabled, list):
        return [str(value) for value in enabled if value]
    return []


def _fault_tokens(enabled: list[str] | set[str], fault_category: str = "") -> set[str]:
    tokens = {str(token) for token in enabled if token}
    tokens.update(token for token in str(fault_category or "").split("+") if token and token != "none")
    expanded = set(tokens)
    for token in tokens:
        expanded.update(FAULT_CATEGORY_ALIASES.get(token, ()))
    return expanded


def _weather(item: dict[str, Any]) -> dict[str, Any]:
    conditions = item.get("conditions") if isinstance(item.get("conditions"), dict) else {}
    if isinstance(conditions.get("weather"), dict):
        return conditions["weather"]
    weather = item.get("weather")
    return weather if isinstance(weather, dict) else {}


def _value(item: dict[str, Any], key: str, default: float = 0.0) -> float:
    conditions = item.get("conditions") if isinstance(item.get("conditions"), dict) else {}
    return _number(conditions.get(key, item.get(key)), default)


def _stress_tokens(item: dict[str, Any]) -> set[str]:
    weather = _weather(item)
    tokens: set[str] = set()
    if abs(_value(item, "lateral_offset_nm")) >= 1.2:
        tokens.add("large_lateral_offset")
    speed = _value(item, "initial_speed_kt", 158.0)
    if speed <= 152.0 or speed >= 166.0:
        tokens.add("high_low_energy")
    if _number(weather.get("wind_speed_kt")) >= 12.0 or _number(weather.get("gust_kt")) >= 8.0:
        tokens.add("wind_stress")
    return tokens


def _current_stress_counts(rows: list[dict[str, Any]]) -> dict[str, int]:
    counts = Counter()
    for row in rows:
        counts.update(_stress_tokens(row))
    return {key: int(counts.get(key, 0)) for key in ("large_lateral_offset", "high_low_energy", "wind_stress")}


def _focus_counts(rows: list[dict[str, Any]]) -> dict[str, int]:
    counts = Counter()
    for row in rows:
        enabled = set(_faults_enabled(row))
        fault_category = str((row.get("conditions") or {}).get("fault_category") or "")
        tokens = _fault_tokens(enabled, fault_category)
        for token in FOCUS_FAULTS:
            if token in tokens:
                counts[token] += 1
    return {token: int(counts.get(token, 0)) for token in FOCUS_FAULTS}


def _score_scenario(
    scenario: dict[str, Any],
    focus_deficits: dict[str, int],
    stress_deficits: dict[str, int],
) -> tuple[int, list[str]]:
    score = 0
    reasons: list[str] = []
    enabled = set(_faults_enabled(scenario))
    fault_category = "+".join(enabled)
    scenario_tokens = _fault_tokens(enabled, fault_category)
    focus_hits = [token for token in FOCUS_FAULTS if token in scenario_tokens]
    for token in focus_hits:
        deficit = focus_deficits.get(token, 0)
        if deficit > 0:
            score += 80 + 8 * deficit
            reasons.append(f"readiness_focus_deficit:{token}:{deficit}")
        else:
            score += 12
            reasons.append(f"focus_maintenance:{token}")
    if len([token for token in focus_hits if focus_deficits.get(token, 0) > 0]) >= 2:
        score += 25
        reasons.append("multi_deficit_combo")

    stress_hits = _stress_tokens(scenario)
    for token in sorted(stress_hits):
        deficit = stress_deficits.get(token, 0)
        if deficit > 0:
            score += 35 + 4 * deficit
            reasons.append(f"readiness_stress_deficit:{token}:{deficit}")
        else:
            score += 5
            reasons.append(f"stress_maintenance:{token}")

    if scenario.get("dataset_layer") == "holdout_unseen":
        score += 12
        reasons.append("holdout_unseen")
    altitude_error = abs(_value(scenario, "altitude_error_m"))
    if altitude_error >= 35.0:
        score += 8
        reasons.append("altitude_error")
    if not reasons:
        reasons.append("low_priority_pool_fill")
    return score, reasons


def build_readiness_collection_plan(
    dataset_path: Path = DEFAULT_DATASET,
    scenarios_path: Path = DEFAULT_SCENARIOS,
    readiness_path: Path = DEFAULT_READINESS,
    out_dir: Path = DEFAULT_OUT_DIR,
    batch_size: int = 24,
    min_focus_labels: int = 8,
    min_large_lateral_labels: int = 10,
    min_high_low_energy_labels: int = 10,
    min_wind_stress_labels: int = 8,
    repair_backlog_path: Path = DEFAULT_REPAIR_BACKLOG,
    include_repair_backlog: bool = False,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    scenarios = _load_scenarios(scenarios_path)
    readiness = _read_json(readiness_path) if readiness_path.exists() else {}
    readiness_observed = readiness.get("observed") if isinstance(readiness.get("observed"), dict) else {}
    labeled = {_scenario_name(row) for row in rows if _scenario_name(row)}
    repair_backlog = _load_repair_backlog(repair_backlog_path)
    repair_backlog_names = set(repair_backlog)
    excluded_for_repair = [
        scenario
        for scenario in scenarios
        if _scenario_name(scenario) not in labeled and _scenario_name(scenario) in repair_backlog_names
    ]
    available = [
        scenario
        for scenario in scenarios
        if _scenario_name(scenario) not in labeled
        and (include_repair_backlog or _scenario_name(scenario) not in repair_backlog_names)
    ]
    fallback_focus_counts = _focus_counts(rows)
    readiness_focus_counts = (
        readiness_observed.get("focus_fault_counts") if isinstance(readiness_observed.get("focus_fault_counts"), dict) else {}
    )
    focus_counts = {
        token: int(readiness_focus_counts.get(token, fallback_focus_counts.get(token, 0)) or 0)
        for token in FOCUS_FAULTS
    }
    stress_counts = _current_stress_counts(rows)
    focus_deficits = {token: max(0, min_focus_labels - focus_counts.get(token, 0)) for token in FOCUS_FAULTS}
    stress_targets = {
        "large_lateral_offset": min_large_lateral_labels,
        "high_low_energy": min_high_low_energy_labels,
        "wind_stress": min_wind_stress_labels,
    }
    stress_deficits = {token: max(0, target - stress_counts.get(token, 0)) for token, target in stress_targets.items()}

    queue: list[dict[str, Any]] = []
    for scenario in available:
        score, reasons = _score_scenario(scenario, focus_deficits, stress_deficits)
        enabled = _faults_enabled(scenario)
        queue.append(
            {
                "scenario_name": _scenario_name(scenario),
                "priority": score,
                "priority_reasons": reasons,
                "dataset_layer": scenario.get("dataset_layer"),
                "fault_category": "none" if not enabled else "+".join(enabled),
                "faults_enabled": enabled,
                "stress_tokens": sorted(_stress_tokens(scenario)),
                "spawn_distance_nm": scenario.get("spawn_distance_nm"),
                "lateral_offset_nm": scenario.get("lateral_offset_nm"),
                "intercept_angle_deg": scenario.get("intercept_angle_deg"),
                "initial_speed_kt": scenario.get("initial_speed_kt"),
                "altitude_error_m": scenario.get("altitude_error_m"),
            }
        )
    queue.sort(key=lambda item: (-int(item["priority"]), str(item["scenario_name"])))

    selected_queue = queue[: max(batch_size, 0)]
    scenarios_by_name = {_scenario_name(scenario): scenario for scenario in scenarios}
    selected_scenarios = [
        scenarios_by_name[item["scenario_name"]]
        for item in selected_queue
        if item["scenario_name"] in scenarios_by_name
    ]
    out_dir.mkdir(parents=True, exist_ok=True)
    plan = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "scenario_pool": _relative(scenarios_path),
        "readiness_gate": _relative(readiness_path),
        "repair_backlog": _relative(repair_backlog_path),
        "include_repair_backlog": include_repair_backlog,
        "current_label_count": len(rows),
        "ready_for_live_ab": readiness.get("ready_for_live_ab"),
        "readiness_blockers": [blocker.get("name") for blocker in readiness.get("blockers", []) if isinstance(blocker, dict)],
        "thresholds": {
            "min_focus_labels": min_focus_labels,
            "min_large_lateral_labels": min_large_lateral_labels,
            "min_high_low_energy_labels": min_high_low_energy_labels,
            "min_wind_stress_labels": min_wind_stress_labels,
        },
        "current_focus_counts": focus_counts,
        "focus_deficits": focus_deficits,
        "current_stress_counts": stress_counts,
        "stress_deficits": stress_deficits,
        "scenario_pool_count": len(scenarios),
        "unlabeled_pool_count": len(available),
        "repair_backlog_count": len(repair_backlog),
        "excluded_for_repair_count": len(excluded_for_repair) if not include_repair_backlog else 0,
        "excluded_for_repair_scenarios": [
            {
                "scenario_name": _scenario_name(scenario),
                "faults_enabled": _faults_enabled(scenario),
                "stress_tokens": sorted(_stress_tokens(scenario)),
                "repair_reason": repair_backlog.get(_scenario_name(scenario), {}).get("reason"),
                "last_run": repair_backlog.get(_scenario_name(scenario), {}).get("last_run"),
            }
            for scenario in excluded_for_repair
        ]
        if not include_repair_backlog
        else [],
        "recommended_batch_size": len(selected_queue),
        "recommended_batch": selected_queue,
        "queue_json": _relative(out_dir / "readiness_queue.json"),
        "next_batch_scenarios_json": _relative(out_dir / "readiness_next_batch_scenarios.json"),
        "next_live_loop_command": (
            "python .\\scripts\\run_neural_pid_v1_collection_loop.py "
            "--scenarios .\\datasets\\neural_pid_v1_collection_plan\\readiness_next_batch_scenarios.json "
            "--max-batches 3 --batch-limit 1 --post-spawn-precheck --post-spawn-retries 2 "
            "--early-reject --wait-for-telemetry"
        ),
        "notes": [
            "This is a readiness-deficit collection plan, not training data.",
            "Neural PID remains shadow/advisory only during these collection runs.",
            "Scenarios in the repair backlog are skipped until a focused profile bank is added or --include-repair-backlog is used.",
            "Refresh artifacts after live sweeps so the readiness gate can re-evaluate blockers.",
        ],
    }
    _write_json(out_dir / "readiness_collection_plan.json", plan)
    _write_json(out_dir / "readiness_queue.json", queue)
    _write_json(out_dir / "readiness_next_batch_scenarios.json", selected_scenarios)
    (out_dir / "readiness_collection_plan.md").write_text(render_markdown(plan), encoding="utf-8")
    return plan


def render_markdown(plan: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID v1 Readiness Collection Plan",
        "",
        f"Created: {plan['created_at']}",
        "",
        f"- Labels: `{plan['current_label_count']}`",
        f"- Ready for live A/B: `{plan['ready_for_live_ab']}`",
        f"- Readiness blockers: `{plan['readiness_blockers']}`",
        f"- Recommended batch size: `{plan['recommended_batch_size']}`",
        f"- Repair backlog skipped: `{plan.get('excluded_for_repair_count', 0)}`",
        "",
        "## Deficits",
        "",
        f"- Focus deficits: `{plan['focus_deficits']}`",
        f"- Stress deficits: `{plan['stress_deficits']}`",
        "",
        "## Next Command",
        "",
        "```powershell",
        plan["next_live_loop_command"],
        "```",
        "",
        "## Recommended Batch",
        "",
        "| Scenario | Priority | Reasons | Faults | Stress |",
        "| --- | ---: | --- | --- | --- |",
    ]
    for item in plan["recommended_batch"]:
        lines.append(
            "| `{name}` | {priority} | `{reasons}` | `{faults}` | `{stress}` |".format(
                name=item["scenario_name"],
                priority=item["priority"],
                reasons=", ".join(item["priority_reasons"]),
                faults="+".join(item["faults_enabled"]) or "none",
                stress="+".join(item["stress_tokens"]) or "none",
            )
        )
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Plan the next Neural-PID v1 collection batch from readiness deficits.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--readiness", default=str(DEFAULT_READINESS))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--batch-size", type=int, default=24)
    parser.add_argument("--min-focus-labels", type=int, default=8)
    parser.add_argument("--min-large-lateral-labels", type=int, default=10)
    parser.add_argument("--min-high-low-energy-labels", type=int, default=10)
    parser.add_argument("--min-wind-stress-labels", type=int, default=8)
    parser.add_argument("--repair-backlog", default=str(DEFAULT_REPAIR_BACKLOG))
    parser.add_argument("--include-repair-backlog", action="store_true")
    args = parser.parse_args()
    plan = build_readiness_collection_plan(
        dataset_path=Path(args.dataset),
        scenarios_path=Path(args.scenarios),
        readiness_path=Path(args.readiness),
        out_dir=Path(args.out_dir),
        batch_size=args.batch_size,
        min_focus_labels=args.min_focus_labels,
        min_large_lateral_labels=args.min_large_lateral_labels,
        min_high_low_energy_labels=args.min_high_low_energy_labels,
        min_wind_stress_labels=args.min_wind_stress_labels,
        repair_backlog_path=Path(args.repair_backlog),
        include_repair_backlog=args.include_repair_backlog,
    )
    print(json.dumps(plan, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
