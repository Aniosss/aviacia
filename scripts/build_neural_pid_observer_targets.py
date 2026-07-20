from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_OUT_JSONL = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "observer_targets.jsonl"
DEFAULT_SUMMARY_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "observer_targets_summary.json"
DEFAULT_SUMMARY_MD = DEFAULT_SUMMARY_JSON.with_suffix(".md")
RUNWAY_HEADING_DEG = 75.079


def _relative(path: Path | None) -> str | None:
    if path is None:
        return None
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.exists():
        return rows
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if isinstance(payload, dict):
            rows.append(payload)
    return rows


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")


def _finite(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _bool_float(value: Any) -> float | None:
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    return _finite(value)


def _flatten_numeric(prefix: str, payload: Any, out: dict[str, float]) -> None:
    if isinstance(payload, dict):
        for key in sorted(payload):
            _flatten_numeric(f"{prefix}.{key}" if prefix else str(key), payload[key], out)
    else:
        value = _bool_float(payload)
        if value is not None and prefix:
            out[prefix] = value


def _conditions(row: dict[str, Any]) -> dict[str, Any]:
    payload = row.get("conditions")
    return payload if isinstance(payload, dict) else {}


def _observer(row: dict[str, Any]) -> dict[str, Any]:
    payload = row.get("observer")
    if not isinstance(payload, dict):
        return {}
    nested = payload.get("neural_pid_observer")
    return nested if isinstance(nested, dict) else {}


def _objective(row: dict[str, Any]) -> dict[str, Any]:
    payload = row.get("objective")
    if not isinstance(payload, dict):
        return {}
    nested = payload.get("neural_pid_objective")
    return nested if isinstance(nested, dict) else {}


def _wind_components(weather: dict[str, Any], runway_heading_deg: float = RUNWAY_HEADING_DEG) -> dict[str, float | None]:
    speed = _finite(weather.get("wind_speed_kt"))
    direction = _finite(weather.get("wind_dir_deg"))
    if speed is None or direction is None:
        return {
            "wind_speed_kt": speed,
            "wind_dir_sin": None,
            "wind_dir_cos": None,
            "runway_headwind_kt": None,
            "runway_crosswind_kt": None,
        }
    radians = math.radians(direction)
    relative = math.radians(direction - runway_heading_deg)
    return {
        "wind_speed_kt": speed,
        "wind_dir_sin": math.sin(radians),
        "wind_dir_cos": math.cos(radians),
        "runway_headwind_kt": speed * math.cos(relative),
        "runway_crosswind_kt": speed * math.sin(relative),
    }


def _fault_targets(faults: dict[str, Any]) -> dict[str, float | str | None]:
    enabled = set(str(item) for item in faults.get("enabled", []) if item)
    sensor_biases = faults.get("sensor_biases") if isinstance(faults.get("sensor_biases"), dict) else {}
    side = str(faults.get("engine_asymmetry_side") or "")
    gear_mode = str(faults.get("gear_fault_mode") or "")
    control_eff = _finite(faults.get("control_effectiveness"))
    pitch_eff = _finite(faults.get("pitch_effectiveness"))
    roll_eff = _finite(faults.get("roll_effectiveness"))
    return {
        "has_wind_gust_fault": float("wind_gust" in enabled),
        "has_engine_asymmetry": float("engine_asymmetry" in enabled),
        "engine_asymmetry_ratio": _finite(faults.get("engine_asymmetry_ratio")) or 0.0,
        "engine_asymmetry_side_is_left": float(side == "left"),
        "engine_asymmetry_side_is_right": float(side == "right"),
        "has_control_degradation": float("control_degradation" in enabled),
        "control_effectiveness": 1.0 if control_eff is None else control_eff,
        "pitch_effectiveness": 1.0 if pitch_eff is None else pitch_eff,
        "roll_effectiveness": 1.0 if roll_eff is None else roll_eff,
        "control_degradation_fraction": 0.0 if control_eff is None else 1.0 - control_eff,
        "pitch_degradation_fraction": 0.0 if pitch_eff is None else 1.0 - pitch_eff,
        "roll_degradation_fraction": 0.0 if roll_eff is None else 1.0 - roll_eff,
        "has_stabilizer_bias": float("stabilizer_bias" in enabled),
        "stabilizer_bias_deg": _finite(faults.get("stabilizer_bias_deg")) or 0.0,
        "has_sensor_bias": float("sensor_bias" in enabled),
        "has_sensor_noise": float("sensor_noise" in enabled),
        "sensor_noise_std": _finite(faults.get("sensor_noise_std")) or 0.0,
        "sensor_bias_hdef_dots": _finite(sensor_biases.get("hdef_dots")) or 0.0,
        "sensor_bias_vdef_dots": _finite(sensor_biases.get("vdef_dots")) or 0.0,
        "sensor_bias_ias_mps": _finite(sensor_biases.get("ias_mps")) or 0.0,
        "sensor_bias_altitude_m": _finite(sensor_biases.get("altitude_m")) or 0.0,
        "has_loc_bias": float("loc_bias" in enabled or _finite(faults.get("loc_bias_dots")) is not None),
        "loc_bias_dots": _finite(faults.get("loc_bias_dots")) or 0.0,
        "has_gs_bias": float("gs_bias" in enabled or _finite(faults.get("gs_bias_dots")) is not None),
        "gs_bias_dots": _finite(faults.get("gs_bias_dots")) or 0.0,
        "has_loc_invalid": float("loc_invalid" in enabled),
        "loc_invalid_after_s": _finite(faults.get("loc_invalid_after_s")) or 0.0,
        "has_flap_misconfig": float("flap_misconfig" in enabled),
        "flap_limit_ratio": _finite(faults.get("flap_limit_ratio")) or 1.0,
        "has_gear_misconfig": float("gear_misconfig" in enabled),
        "gear_fault_block_down": float(gear_mode == "block_down"),
    }


def _build_row(row: dict[str, Any], index: int) -> dict[str, Any] | None:
    observer = _observer(row)
    objective = _objective(row)
    if not observer:
        return None

    conditions = _conditions(row)
    weather = conditions.get("weather") if isinstance(conditions.get("weather"), dict) else {}
    faults = conditions.get("faults") if isinstance(conditions.get("faults"), dict) else {}
    input_features: dict[str, float] = {}
    _flatten_numeric("observer.hidden_state", observer.get("hidden_state_estimates", {}), input_features)
    _flatten_numeric("observer.physics_residuals", observer.get("physics_residuals", {}), input_features)
    _flatten_numeric("observer.quality_flags", observer.get("quality_flags", {}), input_features)
    _flatten_numeric("objective.diagnostics", objective.get("diagnostics", {}), input_features)
    _flatten_numeric("objective.threshold", objective.get("threshold", {}), input_features)

    target: dict[str, float | str | None] = {}
    target.update(_wind_components(weather))
    target.update(
        {
            "gust_kt": _finite(weather.get("gust_kt")) or 0.0,
            "turbulence": _finite(weather.get("turbulence")) or 0.0,
            "spawn_distance_nm": _finite(conditions.get("spawn_distance_nm")),
            "lateral_offset_nm": _finite(conditions.get("lateral_offset_nm")),
            "intercept_angle_deg": _finite(conditions.get("intercept_angle_deg")),
            "spawn_altitude_bias_m": _finite(conditions.get("spawn_altitude_bias_m")) or 0.0,
            "initial_speed_kt": _finite(conditions.get("initial_speed_kt")),
            "gross_weight_kg": _finite(conditions.get("gross_weight_kg")),
            "cg_offset_m": _finite(conditions.get("cg_offset_m")),
        }
    )
    target.update(_fault_targets(faults))

    source = row.get("source") if isinstance(row.get("source"), dict) else {}
    return {
        "schema_version": 1,
        "row_id": str(row.get("label_id") or f"observer_target_{index:05d}"),
        "created_at": datetime.now().isoformat(),
        "source": {
            "dataset_row_index": index,
            "telemetry_jsonl": source.get("best_telemetry_jsonl"),
            "sweep_dir": source.get("sweep_dir"),
        },
        "scenario": {
            "scenario_name": conditions.get("scenario_name"),
            "fault_category": conditions.get("fault_category") or "none",
            "faults_enabled": conditions.get("faults_enabled", []),
        },
        "observer_input_features": input_features,
        "hidden_state_targets": target,
        "physics_residual_targets": {
            "glideslope_bias_removed_residual_mean_m": (observer.get("physics_residuals") or {}).get(
                "glideslope_bias_removed_residual_mean_m"
            ),
            "glideslope_bias_removed_residual_max_m": (observer.get("physics_residuals") or {}).get(
                "glideslope_bias_removed_residual_max_m"
            ),
            "energy_residual_rms": (observer.get("physics_residuals") or {}).get("energy_residual_rms"),
        },
        "training_contract": {
            "stage": "offline_observer_target_dataset",
            "observer_kind": "future_pinn_pd_pinn",
            "live_control_consumes_observer": False,
            "ppo_training_allowed": False,
            "notes": [
                "Targets are simulator/scenario labels for offline observer training.",
                "Live control must not read hidden_state_targets; future observer must infer them from telemetry history.",
            ],
        },
    }


def render_markdown(summary: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID Observer Target Dataset",
        "",
        f"Created: {summary['created_at']}",
        "",
        f"- Dataset: `{summary['dataset']}`",
        f"- Output JSONL: `{summary['out_jsonl']}`",
        f"- Row count: `{summary['row_count']}`",
        f"- Rows skipped: `{summary['rows_skipped']}`",
        f"- Live control consumes observer: `{summary['live_control_consumes_observer']}`",
        f"- PPO training allowed: `{summary['ppo_training_allowed']}`",
        "",
        "## Target Coverage",
        "",
    ]
    for name, count in summary["target_coverage"].items():
        lines.append(f"- `{name}`: `{count}` rows")
    lines.extend(["", "## Fault Categories", ""])
    for name, count in summary["by_fault_category"].items():
        lines.append(f"- `{name}`: `{count}` rows")
    lines.extend(["", "## Notes", ""])
    lines.extend(f"- {note}" for note in summary["notes"])
    lines.append("")
    return "\n".join(lines)


def build_observer_targets(
    *,
    dataset_path: Path = DEFAULT_DATASET,
    out_jsonl: Path = DEFAULT_OUT_JSONL,
    out_summary_json: Path = DEFAULT_SUMMARY_JSON,
    out_summary_md: Path = DEFAULT_SUMMARY_MD,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    output_rows: list[dict[str, Any]] = []
    skipped = 0
    for index, row in enumerate(rows):
        payload = _build_row(row, index)
        if payload is None:
            skipped += 1
            continue
        output_rows.append(payload)

    _write_jsonl(out_jsonl, output_rows)
    by_fault = Counter(str((row.get("scenario") or {}).get("fault_category") or "none") for row in output_rows)
    coverage: Counter[str] = Counter()
    for row in output_rows:
        targets = row.get("hidden_state_targets") if isinstance(row.get("hidden_state_targets"), dict) else {}
        for key, value in targets.items():
            if value is not None:
                coverage[key] += 1
    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "out_jsonl": _relative(out_jsonl),
        "row_count": len(output_rows),
        "input_row_count": len(rows),
        "rows_skipped": skipped,
        "live_control_consumes_observer": False,
        "ppo_training_allowed": False,
        "by_fault_category": dict(sorted(by_fault.items())),
        "target_coverage": dict(sorted(coverage.items())),
        "notes": [
            "This dataset prepares future observer/PINN training targets; it does not train observer weights.",
            "Inputs are telemetry-derived observer/objective diagnostics; hidden targets come from simulator scenario/fault labels.",
            "Live control remains classical PID and does not consume observer estimates yet.",
        ],
    }
    _write_json(out_summary_json, summary)
    out_summary_md.parent.mkdir(parents=True, exist_ok=True)
    out_summary_md.write_text(render_markdown(summary), encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Build offline hidden-state targets for future Neural-PID observer/PINN training.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--out-jsonl", default=str(DEFAULT_OUT_JSONL))
    parser.add_argument("--out-summary-json", default=str(DEFAULT_SUMMARY_JSON))
    parser.add_argument("--out-summary-md", default=str(DEFAULT_SUMMARY_MD))
    args = parser.parse_args()
    summary = build_observer_targets(
        dataset_path=Path(args.dataset),
        out_jsonl=Path(args.out_jsonl),
        out_summary_json=Path(args.out_summary_json),
        out_summary_md=Path(args.out_summary_md),
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
