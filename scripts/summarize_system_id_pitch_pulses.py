"""Summarize bounded controller-integrated pitch-identification pulses offline.

The output is deliberately descriptive rather than a plant fit: console
telemetry is sparse and the aircraft remains in a closed loop.  It records the
measured pre/pulse/post response and states when more data are needed before
any inner-loop or PID conclusion can be made.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Iterable


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.export_xppython_collection import parse_controller_stdout


POST_RESPONSE_DELAY_S = 2.0


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _state_value(record: dict[str, Any], key: str) -> float | None:
    state = record.get("state")
    return _finite(state.get(key)) if isinstance(state, dict) else None


def _command_value(record: dict[str, Any], key: str) -> float | None:
    command = record.get("command")
    return _finite(command.get(key)) if isinstance(command, dict) else None


def _mean(*values: float | None) -> float | None:
    finite = [value for value in values if value is not None]
    return statistics.fmean(finite) if finite else None


def _flight_snapshot(record: dict[str, Any], input_command_key: str) -> dict[str, float | None]:
    """Keep measured energy channels beside the direct-input response."""
    return {
        "vertical_speed_mps": _state_value(record, "vertical_speed_mps"),
        "pitch_deg": _state_value(record, "pitch_deg"),
        "indicated_airspeed_mps": _state_value(record, "indicated_airspeed_mps"),
        "true_airspeed_mps": _state_value(record, "true_airspeed_mps"),
        "throttle_norm": _mean(
            _command_value(record, "throttle_left_norm"),
            _command_value(record, "throttle_right_norm"),
        ),
        "engine_thrust_norm": _mean(
            _state_value(record, "engine_left_thrust_norm"),
            _state_value(record, "engine_right_thrust_norm"),
        ),
        "airbrake_position_pct": _state_value(record, "airbrake_position_pct"),
        "input_command": _command_value(record, input_command_key),
    }


def _boolean_guidance_value(record: dict[str, Any], key: str) -> bool:
    return bool(_guidance_value(record, key))


def _guidance_value(record: dict[str, Any], key: str) -> Any:
    guidance = record.get("guidance")
    return guidance.get(key) if isinstance(guidance, dict) else None


def _record_time_s(record: dict[str, Any]) -> float | None:
    return _finite(record.get("sim_time_s"))


def _delta(after: float | None, before: float | None) -> float | None:
    if after is None or before is None:
        return None
    return after - before


def _post_response_index(records: list[dict[str, Any]], last_active: int) -> tuple[int, float | None]:
    """Choose a physical post-pulse time for tick logs, with console fallback."""
    last_time_s = _record_time_s(records[last_active])
    if last_time_s is not None:
        target_s = last_time_s + POST_RESPONSE_DELAY_S
        for index in range(last_active + 1, len(records)):
            current_s = _record_time_s(records[index])
            if current_s is not None and current_s >= target_s:
                return index, current_s - last_time_s
    fallback = min(len(records) - 1, last_active + 2)
    return fallback, None


def summarize_records(records: list[dict[str, Any]], source: str) -> dict[str, Any]:
    """Summarize the one-shot pulse in a parsed controller stdout trace."""
    active_indices = [
        index
        for index, record in enumerate(records)
        if bool(_guidance_value(record, "system_id_pitch_pulse_active"))
    ]
    completed_indices = [
        index
        for index, record in enumerate(records)
        if bool(_guidance_value(record, "system_id_pitch_pulse_completed"))
    ]
    direct_yoke = any(
        _boolean_guidance_value(record, "system_id_direct_yoke_pulse_enabled")
        for record in records
    )
    input_unit = "sidestick_ratio" if direct_yoke else "pitch_command_deg"
    result: dict[str, Any] = {
        "source": source,
        "record_count": len(records),
        "pulse_observed": bool(active_indices),
        "pulse_completed": bool(completed_indices),
        "input_unit": input_unit,
        "analysis_limit": (
            "closed-loop tick-rate response only; not sufficient for a continuous-time plant model "
            "or a PID change"
        ),
    }
    if not active_indices:
        result["reason"] = "no_active_pulse_record"
        return result

    first_active = active_indices[0]
    last_active = active_indices[-1]
    pre = records[max(0, first_active - 1)]
    pulse_start = records[first_active]
    pulse_end = records[last_active]
    post_index, post_delay_s = _post_response_index(records, last_active)
    post = records[post_index]
    direct_delta = _finite(_guidance_value(pulse_start, "system_id_direct_yoke_pulse_delta_ratio"))
    input_delta = direct_delta if direct_yoke else _finite(
        _guidance_value(pulse_start, "system_id_pitch_pulse_delta_deg")
    )
    input_command_key = "elevator_cmd_g" if direct_yoke else "pitch_cmd_deg"
    result.update(
        {
            "first_active_index": first_active,
            "last_active_index": last_active,
            "active_sample_count": len(active_indices),
            "input_delta": input_delta,
            "pulse_elapsed_s": _finite(
                _guidance_value(pulse_end, "system_id_pitch_pulse_elapsed_s")
            ),
            "post_response_delay_s": post_delay_s,
            "dwell_elapsed_s": _finite(
                _guidance_value(pulse_start, "system_id_pitch_pulse_stable_elapsed_s")
            ),
            "pre": _flight_snapshot(pre, input_command_key),
            "pulse_end": _flight_snapshot(pulse_end, input_command_key),
            "post": _flight_snapshot(post, input_command_key),
        }
    )
    if direct_yoke:
        direct_records = records[first_active : last_active + 1]
        control_modes = [
            _finite(record.get("command", {}).get("control_mode"))
            for record in direct_records
            if isinstance(record.get("command"), dict)
        ]
        yoke_ratios = [_state_value(record, "yoke_pitch_ratio") for record in direct_records]
        trim_ratios = [_state_value(record, "elevator_trim_ratio") for record in direct_records]
        applied_samples = sum(
            _boolean_guidance_value(record, "system_id_direct_yoke_pulse_applied")
            for record in direct_records
        )
        result["direct_yoke_delivery"] = {
            "mode5_sample_count": sum(mode == 5.0 for mode in control_modes),
            "applied_sample_count": applied_samples,
            "actual_yoke_ratio_min": min(value for value in yoke_ratios if value is not None)
            if any(value is not None for value in yoke_ratios)
            else None,
            "actual_yoke_ratio_max": max(value for value in yoke_ratios if value is not None)
            if any(value is not None for value in yoke_ratios)
            else None,
            "max_abs_trim_ratio": max(abs(value) for value in trim_ratios if value is not None)
            if any(value is not None for value in trim_ratios)
            else None,
        }
    else:
        # Retain the legacy field for existing angular-pulse artifacts.
        result["pulse_delta_deg"] = input_delta
    result["response"] = {
        "vertical_speed_delta_at_pulse_end_mps": _delta(
            result["pulse_end"]["vertical_speed_mps"], result["pre"]["vertical_speed_mps"]
        ),
        "vertical_speed_delta_post_mps": _delta(
            result["post"]["vertical_speed_mps"], result["pre"]["vertical_speed_mps"]
        ),
        "pitch_delta_at_pulse_end_deg": _delta(
            result["pulse_end"]["pitch_deg"], result["pre"]["pitch_deg"]
        ),
        "pitch_delta_post_deg": _delta(
            result["post"]["pitch_deg"], result["pre"]["pitch_deg"]
        ),
        "indicated_airspeed_delta_post_mps": _delta(
            result["post"]["indicated_airspeed_mps"], result["pre"]["indicated_airspeed_mps"]
        ),
        "true_airspeed_delta_post_mps": _delta(
            result["post"]["true_airspeed_mps"], result["pre"]["true_airspeed_mps"]
        ),
        "throttle_delta_post_norm": _delta(
            result["post"]["throttle_norm"], result["pre"]["throttle_norm"]
        ),
        "engine_thrust_delta_post_norm": _delta(
            result["post"]["engine_thrust_norm"], result["pre"]["engine_thrust_norm"]
        ),
        "airbrake_position_delta_post_pct": _delta(
            result["post"]["airbrake_position_pct"], result["pre"]["airbrake_position_pct"]
        ),
    }
    return result


def _find_trace_paths(inputs: Iterable[Path]) -> list[Path]:
    paths: list[Path] = []
    for item in inputs:
        if item.is_file():
            paths.append(item)
        elif item.is_dir():
            tick_paths = list(item.rglob("controller_ticks.jsonl"))
            stdout_paths = list(item.rglob("controller_stdout.txt"))
            tick_parents = {path.parent for path in tick_paths}
            paths.extend(tick_paths)
            paths.extend(path for path in stdout_paths if path.parent not in tick_parents)
        else:
            raise FileNotFoundError(item)
    return sorted(set(path.resolve() for path in paths))


def _parse_tick_log(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if isinstance(payload, dict):
            records.append(payload)
    return records


def summarize_paths(paths: Iterable[Path]) -> dict[str, Any]:
    runs = [
        summarize_records(
            _parse_tick_log(path)
            if path.name == "controller_ticks.jsonl"
            else parse_controller_stdout(path, geometric_bias_m=0.0),
            str(path),
        )
        for path in _find_trace_paths(paths)
    ]
    observed = [run for run in runs if run["pulse_observed"]]
    completed = [run for run in observed if run["pulse_completed"]]
    vs_post = [
        value
        for run in observed
        if isinstance(run.get("response"), dict)
        if (value := _finite(run["response"].get("vertical_speed_delta_post_mps"))) is not None
    ]
    pitch_post = [
        value
        for run in observed
        if isinstance(run.get("response"), dict)
        if (value := _finite(run["response"].get("pitch_delta_post_deg"))) is not None
    ]
    return {
        "schema_version": 1,
        "kind": "bounded_system_id_pitch_pulse_summary",
        "run_count": len(runs),
        "pulse_observed_count": len(observed),
        "pulse_completed_count": len(completed),
        "mean_vertical_speed_delta_post_mps": statistics.fmean(vs_post) if vs_post else None,
        "mean_pitch_delta_post_deg": statistics.fmean(pitch_post) if pitch_post else None,
        "conclusion": (
            "All observed pulses are descriptive closed-loop evidence only. Do not infer a plant model, "
            "retune PID gains, or create K labels from this summary alone."
        ),
        "runs": runs,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="+", type=Path, help="stdout files or run directories")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    report = summarize_paths(args.inputs)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
