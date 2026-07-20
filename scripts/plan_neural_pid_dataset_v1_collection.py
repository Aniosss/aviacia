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

from scripts.train_neural_pid_tuner import _read_jsonl, _relative, _write_json  # noqa: E402


DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_SCENARIOS = ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "all.json"
DEFAULT_OUT_DIR = ROOT / "datasets" / "neural_pid_v1_collection_plan"


FOCUS_FAULTS = {
    "sensor_bias",
    "sensor_noise",
    "stabilizer_bias",
    "engine_asymmetry",
    "wind_gust",
}


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _faults_enabled(scenario: dict[str, Any]) -> list[str]:
    faults = scenario.get("faults") if isinstance(scenario.get("faults"), dict) else {}
    enabled = faults.get("enabled")
    return [str(item) for item in enabled] if isinstance(enabled, list) else []


def _fault_category(scenario: dict[str, Any]) -> str:
    enabled = _faults_enabled(scenario)
    return "none" if not enabled else "+".join(enabled)


def _scenario_name(row_or_scenario: dict[str, Any]) -> str:
    conditions = row_or_scenario.get("conditions") if isinstance(row_or_scenario.get("conditions"), dict) else {}
    return str(
        conditions.get("scenario_name")
        or conditions.get("name")
        or row_or_scenario.get("name")
        or row_or_scenario.get("label_id")
        or ""
    )


def _number(value: Any, default: float = 0.0) -> float:
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)) else default


def _priority(scenario: dict[str, Any]) -> tuple[int, list[str]]:
    reasons: list[str] = []
    score = 0
    enabled = set(_faults_enabled(scenario))
    focus_hits = enabled & FOCUS_FAULTS
    if focus_hits:
        score += 40 + 8 * len(focus_hits)
        reasons.append("focus_fault:" + "+".join(sorted(focus_hits)))
    lateral = abs(_number(scenario.get("lateral_offset_nm")))
    if lateral >= 1.2:
        score += 20
        reasons.append("large_lateral_offset")
    speed = _number(scenario.get("initial_speed_kt"), 158.0)
    if speed <= 152.0 or speed >= 166.0:
        score += 15
        reasons.append("high_low_energy_speed")
    altitude_error = abs(_number(scenario.get("altitude_error_m")))
    if altitude_error >= 35.0:
        score += 10
        reasons.append("altitude_error")
    weather = scenario.get("weather") if isinstance(scenario.get("weather"), dict) else {}
    if _number(weather.get("wind_speed_kt")) >= 12.0 or _number(weather.get("gust_kt")) >= 8.0:
        score += 10
        reasons.append("wind_or_gust")
    if scenario.get("dataset_layer") == "holdout_unseen":
        score += 8
        reasons.append("holdout_unseen")
    if not reasons:
        reasons.append("coverage_fill")
    return score, reasons


def build_plan(
    dataset_path: Path = DEFAULT_DATASET,
    scenarios_path: Path = DEFAULT_SCENARIOS,
    out_dir: Path = DEFAULT_OUT_DIR,
    target_min_labels: int = 120,
    target_max_labels: int = 150,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    scenarios = _read_json(scenarios_path)
    if not isinstance(scenarios, list):
        raise ValueError(f"scenario file must contain a list: {scenarios_path}")
    labeled = {_scenario_name(row) for row in rows}
    available = [scenario for scenario in scenarios if _scenario_name(scenario) not in labeled]
    needed_for_min = max(0, target_min_labels - len(rows))
    needed_for_max = max(0, target_max_labels - len(rows))

    queue = []
    for scenario in available:
        priority, reasons = _priority(scenario)
        queue.append(
            {
                "scenario_name": _scenario_name(scenario),
                "priority": priority,
                "priority_reasons": reasons,
                "dataset_layer": scenario.get("dataset_layer"),
                "fault_category": _fault_category(scenario),
                "faults_enabled": _faults_enabled(scenario),
                "spawn_distance_nm": scenario.get("spawn_distance_nm"),
                "lateral_offset_nm": scenario.get("lateral_offset_nm"),
                "intercept_angle_deg": scenario.get("intercept_angle_deg"),
                "initial_speed_kt": scenario.get("initial_speed_kt"),
                "altitude_error_m": scenario.get("altitude_error_m"),
            }
        )
    queue.sort(key=lambda item: (-int(item["priority"]), str(item["scenario_name"])))

    next_batch_size = min(24, needed_for_min, len(queue))
    next_batch_names = {item["scenario_name"] for item in queue[:next_batch_size]}
    next_batch_scenarios = [scenario for scenario in scenarios if _scenario_name(scenario) in next_batch_names]

    plan = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "scenario_pool": _relative(scenarios_path),
        "current_label_count": len(rows),
        "target_min_labels": target_min_labels,
        "target_max_labels": target_max_labels,
        "needed_for_min": needed_for_min,
        "needed_for_max": needed_for_max,
        "scenario_pool_count": len(scenarios),
        "unlabeled_pool_count": len(available),
        "current_by_fault_category": dict(Counter((row.get("conditions") or {}).get("fault_category") or "none" for row in rows)),
        "queued_by_fault_category": dict(Counter(item["fault_category"] for item in queue)),
        "recommended_next_batch_size": next_batch_size,
        "recommended_next_batch": queue[:next_batch_size],
        "queue_json": _relative(out_dir / "queue.json"),
        "next_batch_scenarios_json": _relative(out_dir / "next_batch_scenarios.json"),
        "notes": [
            "This is a collection queue, not synthetic training data.",
            "Each queued scenario still needs live X-Plane sweep, quality acceptance, and dataset rebuild.",
            "Prioritize focus faults, large lateral offsets, wind/gust, and high/low energy cases.",
        ],
    }

    out_dir.mkdir(parents=True, exist_ok=True)
    _write_json(out_dir / "summary.json", plan)
    _write_json(out_dir / "queue.json", queue)
    _write_json(out_dir / "next_batch_scenarios.json", next_batch_scenarios)
    return plan


def main() -> None:
    parser = argparse.ArgumentParser(description="Plan the next live collection queue for neural-PID dataset v1.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--target-min-labels", type=int, default=120)
    parser.add_argument("--target-max-labels", type=int, default=150)
    args = parser.parse_args()

    plan = build_plan(
        dataset_path=Path(args.dataset),
        scenarios_path=Path(args.scenarios),
        out_dir=Path(args.out_dir),
        target_min_labels=args.target_min_labels,
        target_max_labels=args.target_max_labels,
    )
    print(json.dumps(plan, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
