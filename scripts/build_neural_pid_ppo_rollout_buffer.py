from __future__ import annotations

import argparse
import json
import math
import statistics
import time
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_OUT_JSONL = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "ppo_rollout_buffer.jsonl"
DEFAULT_SUMMARY_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "ppo_rollout_buffer_summary.json"
DEFAULT_SUMMARY_MD = DEFAULT_SUMMARY_JSON.with_suffix(".md")

KT_PER_MPS = 1.9438444924406048


def _relative(path: Path | None) -> str | None:
    if path is None:
        return None
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _resolve(path: str | Path | None) -> Path | None:
    if not path:
        return None
    value = Path(path)
    return value if value.is_absolute() else ROOT / value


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


def _replace_with_tmp(path: Path, suffix: str = ".tmp") -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    return path.with_name(path.name + suffix)


def _replace_with_retry(source: Path, target: Path, *, attempts: int = 8, delay_s: float = 0.25) -> None:
    last_error: PermissionError | None = None
    for attempt in range(attempts):
        try:
            source.replace(target)
            return
        except PermissionError as exc:
            last_error = exc
            if attempt == attempts - 1:
                break
            time.sleep(delay_s)
    raise PermissionError(
        f"Could not replace {target} after {attempts} attempts; close readers of this generated artifact and retry"
    ) from last_error


def _finite(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _section(record: dict[str, Any], name: str) -> dict[str, Any]:
    payload = record.get(name)
    return payload if isinstance(payload, dict) else {}


def _nested(record: dict[str, Any], section: str, key: str) -> float | None:
    return _finite(_section(record, section).get(key))


def _target(row: dict[str, Any]) -> dict[str, Any]:
    payload = row.get("target")
    if not isinstance(payload, dict):
        return {}
    corrections = payload.get("best_pid_corrections_from_v2_baseline")
    if not isinstance(corrections, dict):
        corrections = payload.get("best_pid_corrections")
    return corrections if isinstance(corrections, dict) else {}


def _source(row: dict[str, Any]) -> dict[str, Any]:
    payload = row.get("source")
    return payload if isinstance(payload, dict) else {}


def _conditions(row: dict[str, Any]) -> dict[str, Any]:
    payload = row.get("conditions")
    return payload if isinstance(payload, dict) else {}


def _gerr_reference_offset(records: list[dict[str, Any]]) -> float:
    diffs: list[float] = []
    for record in records:
        real = _nested(record, "errors", "real_geometric_error_m")
        indicated = _nested(record, "errors", "geometric_error_m")
        if real is not None and indicated is not None:
            diffs.append(indicated - real)
    return statistics.median(diffs) if diffs else 0.0


def _delta_per_seq(current_seq: float | None, current: float | None, previous: tuple[float, float] | None) -> float | None:
    if current_seq is None or current is None or previous is None:
        return None
    previous_seq, previous_value = previous
    return (current - previous_value) / max(current_seq - previous_seq, 1.0)


def _positive_saturation(value: float | None, limit: float) -> float:
    if value is None:
        return 0.0
    return 1.0 if abs(value) >= limit else 0.0


def _step_reward_components(
    record: dict[str, Any],
    *,
    previous: dict[str, tuple[float, float] | None],
    gerr_reference_offset_m: float,
) -> tuple[dict[str, float], dict[str, float | None]]:
    seq = _finite(record.get("seq"))
    latdev = _nested(record, "state", "lateral_deviation_m")
    real_gerr = _nested(record, "errors", "real_geometric_error_m")
    indicated_gerr = _nested(record, "errors", "geometric_error_m")
    glideslope_dots = _nested(record, "errors", "glideslope_dots")
    heading_error = _nested(record, "errors", "heading_deg")
    distance_m = _nested(record, "state", "distance_to_threshold_m")
    ias_mps = _nested(record, "state", "ias_mps")
    vs_mps = _nested(record, "state", "vertical_speed_mps")
    pitch_cmd = _nested(record, "command", "pitch_cmd_deg")
    roll_cmd = _nested(record, "command", "roll_cmd_deg")
    throttle = _nested(record, "command", "throttle_norm")
    speedbrake = _nested(record, "command", "speedbrake_cmd_ratio")

    pitch_rate = _delta_per_seq(seq, pitch_cmd, previous.get("pitch_cmd_deg"))
    roll_rate = _delta_per_seq(seq, roll_cmd, previous.get("roll_cmd_deg"))
    throttle_rate = _delta_per_seq(seq, throttle, previous.get("throttle_norm"))
    speedbrake_rate = _delta_per_seq(seq, speedbrake, previous.get("speedbrake_cmd_ratio"))
    ias_rate = _delta_per_seq(seq, ias_mps, previous.get("ias_mps"))
    ground_speed_rate = _delta_per_seq(seq, _nested(record, "state", "ground_speed_mps"), previous.get("ground_speed_mps"))
    vertical_speed_rate = _delta_per_seq(seq, vs_mps, previous.get("vertical_speed_mps"))

    ias_kt = None if ias_mps is None else ias_mps * KT_PER_MPS
    gerr_diff = None if real_gerr is None or indicated_gerr is None else indicated_gerr - real_gerr
    physics_residual_m = None if gerr_diff is None else abs(gerr_diff - gerr_reference_offset_m)
    saturation = (
        2.0 * _positive_saturation(pitch_cmd, 10.5)
        + 2.0 * _positive_saturation(roll_cmd, 16.0)
        + (1.0 if throttle is not None and (throttle <= 0.01 or throttle >= 0.99) else 0.0)
    )
    smooth = (
        abs(pitch_rate or 0.0) / 0.35
        + abs(roll_rate or 0.0) / 0.55
        + abs(throttle_rate or 0.0) / 0.04
        + abs(speedbrake_rate or 0.0) / 0.08
    )
    near_threshold = distance_m is not None and abs(distance_m) <= 1500.0
    threshold_upward_vs = max((vs_mps or 0.0) - 0.3, 0.0) / 0.3 if near_threshold else 0.0
    threshold_glideslope_saturation = (
        0.0
        if not near_threshold or glideslope_dots is None
        else max(abs(glideslope_dots) - 0.5, 0.0) / 0.5
        + 4.0 * max(abs(glideslope_dots) - 2.45, 0.0) / 0.05
    )
    components = {
        "lateral_deviation": abs(latdev or 0.0) / 35.0,
        "glideslope_error": abs(real_gerr or 0.0) / 18.0,
        "speed_error": abs((ias_kt or 140.0) - 140.0) / 10.0,
        "vertical_speed": max(abs(vs_mps or 0.0) - 8.0, 0.0) / 8.0,
        "threshold_upward_vs": 0.75 * threshold_upward_vs,
        "threshold_glideslope_saturation": 1.10 * threshold_glideslope_saturation,
        "control_smoothness": 0.25 * smooth,
        "physics_residual": 0.60 * (physics_residual_m or 0.0) / 10.0,
        "shield_activation": 0.0,
        "course_instability": (
            0.70 * abs(heading_error or 0.0) / 3.0
            + 1.10 * saturation
            + 0.75 * threshold_upward_vs
            + 1.10 * threshold_glideslope_saturation
        ),
    }
    proxies = {
        "ias_delta_mps_per_seq": ias_rate,
        "ground_speed_delta_mps_per_seq": ground_speed_rate,
        "vertical_speed_delta_mps_per_seq": vertical_speed_rate,
        "pitch_cmd_delta_deg_per_seq": pitch_rate,
        "roll_cmd_delta_deg_per_seq": roll_rate,
        "throttle_delta_per_seq": throttle_rate,
        "speedbrake_delta_per_seq": speedbrake_rate,
        "physics_glideslope_residual_m": physics_residual_m,
    }
    return components, proxies


def _observation(record: dict[str, Any], proxies: dict[str, float | None]) -> dict[str, Any]:
    state = _section(record, "state")
    errors = _section(record, "errors")
    guidance = _section(record, "guidance")
    return {
        "phase": record.get("phase"),
        "distance_to_threshold_m": _finite(state.get("distance_to_threshold_m")),
        "lateral_deviation_m": _finite(state.get("lateral_deviation_m")),
        "heading_error_deg": _finite(errors.get("heading_deg")),
        "real_glideslope_error_m": _finite(errors.get("real_geometric_error_m")),
        "indicated_glideslope_error_m": _finite(errors.get("geometric_error_m")),
        "glideslope_dots": _finite(errors.get("glideslope_dots")),
        "localizer_dots": _finite(errors.get("localizer_dots")),
        "ias_mps": _finite(state.get("ias_mps")),
        "ground_speed_mps": _finite(state.get("ground_speed_mps")),
        "vertical_speed_mps": _finite(state.get("vertical_speed_mps")),
        "radio_altitude_m": _finite(state.get("radio_altitude_m")),
        "baro_altitude_m": _finite(state.get("baro_altitude_m")),
        "pitch_deg": _finite(state.get("pitch_deg")),
        "roll_deg": _finite(state.get("roll_deg")),
        "heading_deg": _finite(state.get("heading_deg")),
        "weight_on_wheels": state.get("weight_on_wheels"),
        "vertical_mode": guidance.get("vertical_mode"),
        "lateral_guidance_source": guidance.get("lateral_guidance_source"),
        "reference_altitude_m": _finite(guidance.get("reference_altitude_m")),
        "acceleration_proxy": {
            "ias_delta_mps_per_seq": proxies.get("ias_delta_mps_per_seq"),
            "ground_speed_delta_mps_per_seq": proxies.get("ground_speed_delta_mps_per_seq"),
            "vertical_speed_delta_mps_per_seq": proxies.get("vertical_speed_delta_mps_per_seq"),
        },
    }


def _controller_command(record: dict[str, Any]) -> dict[str, float | None]:
    command = _section(record, "command")
    return {
        "pitch_cmd_deg": _finite(command.get("pitch_cmd_deg")),
        "roll_cmd_deg": _finite(command.get("roll_cmd_deg")),
        "throttle_norm": _finite(command.get("throttle_norm")),
        "speedbrake_cmd_ratio": _finite(command.get("speedbrake_cmd_ratio")),
        "airbrake_cmd_mm": _finite(command.get("airbrake_cmd_mm")),
    }


def _build_episode_steps(
    row: dict[str, Any],
    *,
    dataset_row_index: int,
    max_steps_per_episode: int | None,
) -> tuple[list[dict[str, Any]], dict[str, Any] | None]:
    source = _source(row)
    telemetry_path = _resolve(source.get("best_telemetry_jsonl"))
    if telemetry_path is None or not telemetry_path.exists():
        return [], {"reason": "telemetry_missing", "telemetry_jsonl": source.get("best_telemetry_jsonl")}

    records = _read_jsonl(telemetry_path)
    if max_steps_per_episode is not None:
        records = records[:max_steps_per_episode]
    if not records:
        return [], {"reason": "telemetry_empty", "telemetry_jsonl": _relative(telemetry_path)}

    episode_id = str(row.get("label_id") or f"episode_{dataset_row_index:05d}")
    conditions = _conditions(row)
    correction_label = _target(row)
    gerr_offset = _gerr_reference_offset(records)
    previous: dict[str, tuple[float, float] | None] = {
        "ias_mps": None,
        "ground_speed_mps": None,
        "vertical_speed_mps": None,
        "pitch_cmd_deg": None,
        "roll_cmd_deg": None,
        "throttle_norm": None,
        "speedbrake_cmd_ratio": None,
    }
    steps: list[dict[str, Any]] = []
    for step_index, record in enumerate(records):
        components, proxies = _step_reward_components(record, previous=previous, gerr_reference_offset_m=gerr_offset)
        step_loss = sum(components.values())
        done = step_index == len(records) - 1
        state = _section(record, "state")
        if state.get("weight_on_wheels") is True or (_nested(record, "state", "distance_to_threshold_m") or math.inf) <= 0.0:
            done = True
        steps.append(
            {
                "schema_version": 1,
                "created_at": datetime.now().isoformat(),
                "episode_id": episode_id,
                "step_index": step_index,
                "seq": record.get("seq"),
                "done": done,
                "source": {
                    "dataset_row_index": dataset_row_index,
                    "telemetry_jsonl": _relative(telemetry_path),
                },
                "conditions": {
                    "scenario_name": conditions.get("scenario_name"),
                    "fault_category": conditions.get("fault_category") or "none",
                    "faults_enabled": conditions.get("faults_enabled", []),
                    "weather": conditions.get("weather", {}),
                },
                "observation": _observation(record, proxies),
                "controller_command": _controller_command(record),
                "pid_correction_label": correction_label,
                "reward_components": components,
                "reward": -step_loss,
                "step_loss": step_loss,
                "loss_terms": {
                    "L_ppo": {
                        "enabled_for_training": False,
                        "step_reward": -step_loss,
                    },
                    "L_smooth": components["control_smoothness"],
                    "L_phys": components["physics_residual"],
                    "L_shield": components["shield_activation"],
                },
                "training_contract": {
                    "stage": "offline_ppo_rollout_buffer",
                    "ppo_training_allowed": False,
                    "direct_neural_control_allowed": False,
                    "actor_output_kind": "pid_correction_deltas",
                },
            }
        )
        seq = _finite(record.get("seq"))
        if seq is not None:
            for key in previous:
                section = "command" if key in {"pitch_cmd_deg", "roll_cmd_deg", "throttle_norm", "speedbrake_cmd_ratio"} else "state"
                value = _nested(record, section, key)
                if value is not None:
                    previous[key] = (seq, value)
    return steps, None


def render_markdown(summary: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID PPO Rollout Buffer",
        "",
        f"Created: {summary['created_at']}",
        "",
        f"- Dataset: `{summary['dataset']}`",
        f"- Output JSONL: `{summary['out_jsonl']}`",
        f"- Episodes: `{summary['episode_count']}`",
        f"- Steps: `{summary['step_count']}`",
        f"- Missing telemetry rows: `{summary['missing_telemetry_count']}`",
        f"- PPO training allowed: `{summary['ppo_training_allowed']}`",
        f"- Direct neural control allowed: `{summary['direct_neural_control_allowed']}`",
        f"- Mean step reward: `{summary['metrics']['step_reward_mean']}`",
        "",
        "## Fault Categories",
        "",
    ]
    if summary["by_fault_category"]:
        lines.extend(f"- `{name}`: `{count}` steps" for name, count in summary["by_fault_category"].items())
    else:
        lines.append("- None")
    lines.extend(["", "## Notes", ""])
    lines.extend(f"- {note}" for note in summary["notes"])
    lines.append("")
    return "\n".join(lines)


def build_ppo_rollout_buffer(
    *,
    dataset_path: Path = DEFAULT_DATASET,
    out_jsonl: Path = DEFAULT_OUT_JSONL,
    out_summary_json: Path = DEFAULT_SUMMARY_JSON,
    out_summary_md: Path = DEFAULT_SUMMARY_MD,
    limit_episodes: int | None = None,
    max_steps_per_episode: int | None = None,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    selected = rows[:limit_episodes] if limit_episodes is not None else rows
    out_jsonl.parent.mkdir(parents=True, exist_ok=True)
    by_fault: Counter[str] = Counter()
    missing: list[dict[str, Any]] = []
    episode_count = 0
    step_count = 0
    rewards: list[float] = []
    tmp_jsonl = _replace_with_tmp(out_jsonl)
    with tmp_jsonl.open("w", encoding="utf-8") as handle:
        for index, row in enumerate(selected):
            steps, error = _build_episode_steps(row, dataset_row_index=index, max_steps_per_episode=max_steps_per_episode)
            if error is not None:
                missing.append({"dataset_row_index": index, "label_id": row.get("label_id"), **error})
                continue
            episode_count += 1
            for step in steps:
                handle.write(json.dumps(step, ensure_ascii=False) + "\n")
                step_count += 1
                rewards.append(float(step["reward"]))
                by_fault[str((step.get("conditions") or {}).get("fault_category") or "none")] += 1
    _replace_with_retry(tmp_jsonl, out_jsonl)

    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "out_jsonl": _relative(out_jsonl),
        "input_row_count": len(rows),
        "selected_row_count": len(selected),
        "episode_count": episode_count,
        "step_count": step_count,
        "missing_telemetry_count": len(missing),
        "missing_telemetry": missing[:20],
        "limit_episodes": limit_episodes,
        "max_steps_per_episode": max_steps_per_episode,
        "ppo_training_allowed": False,
        "direct_neural_control_allowed": False,
        "by_fault_category": dict(sorted(by_fault.items())),
        "metrics": {
            "step_reward_min": min(rewards) if rewards else None,
            "step_reward_mean": sum(rewards) / len(rewards) if rewards else None,
            "step_reward_max": max(rewards) if rewards else None,
        },
        "notes": [
            "This is an offline rollout-buffer-shaped dataset for critic/reward development, not an enabled PPO trainer.",
            "Each row is one telemetry tick with observation, classical PID command, constant PID-correction label, reward components, and safety contract.",
            "The future PPO actor is still limited to PID correction deltas/multipliers; direct aircraft controls remain forbidden.",
        ],
    }
    _write_json(out_summary_json, summary)
    out_summary_md.parent.mkdir(parents=True, exist_ok=True)
    out_summary_md.write_text(render_markdown(summary), encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Build offline PPO rollout-buffer-shaped tick records from Neural-PID telemetry labels.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--out-jsonl", default=str(DEFAULT_OUT_JSONL))
    parser.add_argument("--out-summary-json", default=str(DEFAULT_SUMMARY_JSON))
    parser.add_argument("--out-summary-md", default=str(DEFAULT_SUMMARY_MD))
    parser.add_argument("--limit-episodes", type=int, default=0, help="Maximum labels to include; 0 means all labels.")
    parser.add_argument("--max-steps-per-episode", type=int, default=0, help="Maximum ticks per episode; 0 means all ticks.")
    args = parser.parse_args()
    summary = build_ppo_rollout_buffer(
        dataset_path=Path(args.dataset),
        out_jsonl=Path(args.out_jsonl),
        out_summary_json=Path(args.out_summary_json),
        out_summary_md=Path(args.out_summary_md),
        limit_episodes=args.limit_episodes or None,
        max_steps_per_episode=args.max_steps_per_episode or None,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
