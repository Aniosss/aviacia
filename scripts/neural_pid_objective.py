from __future__ import annotations

import argparse
import json
import math
import statistics
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any


KT_PER_MPS = 1.9438444924406048


@dataclass(frozen=True, slots=True)
class ObjectiveConfig:
    max_distance_m: float = 24000.0
    final_distance_m: float = 6500.0
    target_xte_rms_m: float = 35.0
    target_final_xte_rms_m: float = 15.0
    target_gerr_rms_m: float = 18.0
    target_final_gerr_rms_m: float = 10.0
    target_speed_kt: float = 140.0
    target_speed_error_kt: float = 10.0
    max_vs_mps: float = 8.0
    max_threshold_sink_mps: float = 4.5
    max_threshold_climb_mps: float = 0.3
    max_heading_error_deg: float = 3.0
    max_threshold_glideslope_dots: float = 0.5
    glideslope_saturation_dots: float = 2.45
    pitch_saturation_deg: float = 10.5
    roll_saturation_deg: float = 16.0
    pitch_rate_target_proxy: float = 0.35
    roll_rate_target_proxy: float = 0.55
    throttle_rate_target_proxy: float = 0.04
    speedbrake_rate_target_proxy: float = 0.08
    parallel_offset_lateral_m: float = 55.0
    parallel_offset_heading_error_deg: float = 4.0
    shield_penalty_scale: float = 1.0
    physics_residual_target_m: float = 10.0


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _float(value: Any) -> float | None:
    return float(value) if _is_number(value) else None


def _mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _rms(values: list[float]) -> float | None:
    return math.sqrt(statistics.fmean([value * value for value in values])) if values else None


def _p95(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, round((len(ordered) - 1) * 0.95)))
    return ordered[index]


def _positive_excess(value: float | None, limit: float) -> float:
    return 0.0 if value is None else max(abs(value) - limit, 0.0)


def _signed_high_excess(value: float | None, limit: float) -> float:
    return 0.0 if value is None else max(value - limit, 0.0)


def _nested(record: dict[str, Any], section: str, key: str) -> float | None:
    payload = record.get(section)
    if not isinstance(payload, dict):
        return None
    return _float(payload.get(key))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        value = json.loads(line)
        if isinstance(value, dict):
            records.append(value)
    return records


def _read_json(path: Path | None) -> dict[str, Any] | None:
    if path is None:
        return None
    payload = json.loads(path.read_text(encoding="utf-8"))
    return payload if isinstance(payload, dict) else None


def _series_rate_proxy(series: list[tuple[float, float]]) -> list[float]:
    rates: list[float] = []
    previous: tuple[float, float] | None = None
    for seq, value in series:
        if previous is None:
            previous = (seq, value)
            continue
        prev_seq, prev_value = previous
        dt_proxy = max(seq - prev_seq, 1.0)
        rates.append(abs(value - prev_value) / dt_proxy)
        previous = (seq, value)
    return rates


def _component(value: float, weight: float = 1.0) -> dict[str, float]:
    return {"raw": float(value), "weight": float(weight), "weighted": float(value * weight)}


def evaluate_neural_pid_objective(
    records: list[dict[str, Any]],
    *,
    shield_report: dict[str, Any] | None = None,
    config: ObjectiveConfig = ObjectiveConfig(),
) -> dict[str, Any]:
    """Return deterministic loss/reward components for PIDNN/PPO diagnostics.

    This is intentionally an offline objective. It does not authorize live neural
    control; it gives the supervised optimizer, shadow-mode analysis, and future
    PPO fine-tuning a single shared definition of "good approach behavior".
    """

    xte: list[float] = []
    final_xte: list[float] = []
    gerr: list[float] = []
    final_gerr: list[float] = []
    speed_errors_kt: list[float] = []
    final_speed_errors_kt: list[float] = []
    vertical_speeds: list[float] = []
    heading_errors: list[float] = []
    final_heading_errors: list[float] = []
    pitch_cmds: list[float] = []
    roll_cmds: list[float] = []
    throttle_cmds: list[float] = []
    speedbrake_cmds: list[float] = []
    parallel_offset_excesses: list[float] = []
    pitch_series: list[tuple[float, float]] = []
    roll_series: list[tuple[float, float]] = []
    throttle_series: list[tuple[float, float]] = []
    speedbrake_series: list[tuple[float, float]] = []
    gerr_disagreement_signed: list[float] = []
    threshold_record: dict[str, Any] | None = None
    closest_threshold_distance = math.inf
    pre_threshold_wow_count = 0
    total_used = 0

    for record in records:
        distance_m = _nested(record, "state", "distance_to_threshold_m")
        if distance_m is None or distance_m > config.max_distance_m:
            continue
        total_used += 1
        if abs(distance_m) < closest_threshold_distance:
            closest_threshold_distance = abs(distance_m)
            threshold_record = record

        is_final = distance_m <= config.final_distance_m
        phase = str(record.get("phase") or "").upper()
        if record.get("state", {}).get("weight_on_wheels") is True and distance_m > 150.0 and phase != "ROLLOUT":
            pre_threshold_wow_count += 1

        heading_error_deg = _nested(record, "errors", "heading_deg")
        lateral_deviation_m = _nested(record, "state", "lateral_deviation_m")
        if lateral_deviation_m is not None:
            xte.append(lateral_deviation_m)
            if is_final:
                final_xte.append(lateral_deviation_m)
                lateral_excess_m = max(abs(lateral_deviation_m) - config.parallel_offset_lateral_m, 0.0)
                if (
                    lateral_excess_m > 0.0
                    and heading_error_deg is not None
                    and abs(heading_error_deg) <= config.parallel_offset_heading_error_deg
                ):
                    parallel_offset_excesses.append(lateral_excess_m / max(config.parallel_offset_lateral_m, 1e-6))

        real_gerr_m = _nested(record, "errors", "real_geometric_error_m")
        indicated_gerr_m = _nested(record, "errors", "geometric_error_m")
        if real_gerr_m is not None:
            gerr.append(real_gerr_m)
            if is_final:
                final_gerr.append(real_gerr_m)
        if real_gerr_m is not None and indicated_gerr_m is not None:
            gerr_disagreement_signed.append(indicated_gerr_m - real_gerr_m)

        ias_mps = _nested(record, "state", "ias_mps")
        if ias_mps is not None:
            speed_error = ias_mps * KT_PER_MPS - config.target_speed_kt
            speed_errors_kt.append(speed_error)
            if is_final:
                final_speed_errors_kt.append(speed_error)

        vs_mps = _nested(record, "state", "vertical_speed_mps")
        if vs_mps is not None:
            vertical_speeds.append(vs_mps)

        if heading_error_deg is not None:
            heading_errors.append(heading_error_deg)
            if is_final:
                final_heading_errors.append(heading_error_deg)

        seq = _float(record.get("seq"))
        pitch = _nested(record, "command", "pitch_cmd_deg")
        roll = _nested(record, "command", "roll_cmd_deg")
        throttle = _nested(record, "command", "throttle_norm")
        speedbrake = _nested(record, "command", "speedbrake_cmd_ratio")
        if pitch is not None:
            pitch_cmds.append(pitch)
            if seq is not None:
                pitch_series.append((seq, pitch))
        if roll is not None:
            roll_cmds.append(roll)
            if seq is not None:
                roll_series.append((seq, roll))
        if throttle is not None:
            throttle_cmds.append(throttle)
            if seq is not None:
                throttle_series.append((seq, throttle))
        if speedbrake is not None:
            speedbrake_cmds.append(speedbrake)
            if seq is not None:
                speedbrake_series.append((seq, speedbrake))

    threshold_errors = (threshold_record or {}).get("errors", {})
    threshold_state = (threshold_record or {}).get("state", {})
    threshold_gerr_m = _float(threshold_errors.get("real_geometric_error_m")) if isinstance(threshold_errors, dict) else None
    threshold_xte_m = _float(threshold_state.get("lateral_deviation_m")) if isinstance(threshold_state, dict) else None
    threshold_vs_mps = _float(threshold_state.get("vertical_speed_mps")) if isinstance(threshold_state, dict) else None
    threshold_heading_error_deg = _float(threshold_errors.get("heading_deg")) if isinstance(threshold_errors, dict) else None
    threshold_glideslope_dots = _float(threshold_errors.get("glideslope_dots")) if isinstance(threshold_errors, dict) else None
    threshold_upward_vs_excess = _signed_high_excess(threshold_vs_mps, config.max_threshold_climb_mps)
    threshold_glideslope_window_excess = _positive_excess(
        threshold_glideslope_dots,
        config.max_threshold_glideslope_dots,
    )
    threshold_glideslope_saturation_excess = _signed_high_excess(
        abs(threshold_glideslope_dots) if threshold_glideslope_dots is not None else None,
        config.glideslope_saturation_dots,
    )

    xte_rms = _rms(xte) or config.target_xte_rms_m * 4.0
    final_xte_rms = _rms(final_xte) or xte_rms
    gerr_rms = _rms(gerr) or config.target_gerr_rms_m * 4.0
    final_gerr_rms = _rms(final_gerr) or gerr_rms
    speed_rms = _rms(speed_errors_kt) or config.target_speed_error_kt * 4.0
    final_speed_rms = _rms(final_speed_errors_kt) or speed_rms
    max_abs_vs = max([abs(value) for value in vertical_speeds], default=0.0)
    final_heading_rms = _rms(final_heading_errors) or (_rms(heading_errors) or config.max_heading_error_deg * 4.0)

    gerr_reference_offset = statistics.median(gerr_disagreement_signed) if gerr_disagreement_signed else 0.0
    gerr_residuals = [abs(value - gerr_reference_offset) for value in gerr_disagreement_signed]
    physics_residual_max = max(gerr_residuals, default=0.0)
    physics_residual_mean = _mean(gerr_residuals) or 0.0

    pitch_rate_p95 = _p95(_series_rate_proxy(pitch_series)) or 0.0
    roll_rate_p95 = _p95(_series_rate_proxy(roll_series)) or 0.0
    throttle_rate_p95 = _p95(_series_rate_proxy(throttle_series)) or 0.0
    speedbrake_rate_p95 = _p95(_series_rate_proxy(speedbrake_series)) or 0.0
    parallel_offset_ratio = 0.0 if not final_xte else len(parallel_offset_excesses) / len(final_xte)
    parallel_offset_mean_excess = _mean(parallel_offset_excesses) or 0.0
    parallel_offset_max_excess = max(parallel_offset_excesses, default=0.0)

    pitch_saturation_ratio = (
        0.0 if not pitch_cmds else sum(1 for value in pitch_cmds if abs(value) >= config.pitch_saturation_deg) / len(pitch_cmds)
    )
    roll_saturation_ratio = (
        0.0 if not roll_cmds else sum(1 for value in roll_cmds if abs(value) >= config.roll_saturation_deg) / len(roll_cmds)
    )
    throttle_saturation_ratio = (
        0.0 if not throttle_cmds else sum(1 for value in throttle_cmds if value <= 0.01 or value >= 0.99) / len(throttle_cmds)
    )

    shield_penalty = 0.0
    shield_activation_count = 0
    shield_fallback = False
    if shield_report:
        shield_penalty = float(shield_report.get("penalty") or 0.0)
        shield_activation_count = int(shield_report.get("activation_count") or 0)
        shield_fallback = bool(shield_report.get("fallback_to_baseline_required"))

    components = {
        "path_lateral": _component(
            0.45 * xte_rms / config.target_xte_rms_m
            + 0.55 * final_xte_rms / config.target_final_xte_rms_m
            + _positive_excess(threshold_xte_m, 10.0) / 10.0,
            1.0,
        ),
        "path_glideslope": _component(
            0.45 * gerr_rms / config.target_gerr_rms_m
            + 0.55 * final_gerr_rms / config.target_final_gerr_rms_m
            + _positive_excess(threshold_gerr_m, 12.0) / 12.0,
            1.0,
        ),
        "speed": _component(
            0.40 * speed_rms / config.target_speed_error_kt
            + 0.60 * final_speed_rms / config.target_speed_error_kt,
            0.85,
        ),
        "vertical_speed": _component(
            max(max_abs_vs - config.max_vs_mps, 0.0) / config.max_vs_mps
            + _signed_high_excess(abs(threshold_vs_mps) if threshold_vs_mps is not None else None, config.max_threshold_sink_mps)
            / config.max_threshold_sink_mps,
            0.90,
        ),
        "threshold_upward_vs": _component(
            threshold_upward_vs_excess / max(config.max_threshold_climb_mps, 1e-6),
            0.75,
        ),
        "threshold_glideslope_saturation": _component(
            threshold_glideslope_window_excess / max(config.max_threshold_glideslope_dots, 1e-6)
            + 4.0
            * threshold_glideslope_saturation_excess
            / max(2.5 - config.glideslope_saturation_dots, 1e-6),
            1.10,
        ),
        "smooth": _component(
            pitch_rate_p95 / config.pitch_rate_target_proxy
            + roll_rate_p95 / config.roll_rate_target_proxy
            + throttle_rate_p95 / config.throttle_rate_target_proxy
            + speedbrake_rate_p95 / config.speedbrake_rate_target_proxy,
            0.25,
        ),
        "saturation": _component(
            2.0 * pitch_saturation_ratio + 2.0 * roll_saturation_ratio + throttle_saturation_ratio,
            1.10,
        ),
        "stability": _component(
            final_heading_rms / config.max_heading_error_deg
            + _positive_excess(threshold_heading_error_deg, config.max_heading_error_deg) / config.max_heading_error_deg
            + float(pre_threshold_wow_count > 0) * 4.0,
            0.70,
        ),
        "parallel_offset": _component(
            parallel_offset_mean_excess + 0.5 * parallel_offset_max_excess + parallel_offset_ratio,
            0.85,
        ),
        "physics_residual": _component(
            0.5 * physics_residual_mean / config.physics_residual_target_m
            + 0.5 * physics_residual_max / config.physics_residual_target_m,
            0.60,
        ),
        "shield": _component(
            config.shield_penalty_scale * shield_penalty + (10.0 if shield_fallback else 0.0),
            1.0,
        ),
    }
    total_loss = sum(component["weighted"] for component in components.values())

    return {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "sample_count": len(records),
        "used_sample_count": total_used,
        "threshold": {
            "distance_abs_m": None if threshold_record is None else closest_threshold_distance,
            "lateral_deviation_m": threshold_xte_m,
            "real_geometric_error_m": threshold_gerr_m,
            "glideslope_dots": threshold_glideslope_dots,
            "vertical_speed_mps": threshold_vs_mps,
            "heading_error_deg": threshold_heading_error_deg,
        },
        "diagnostics": {
            "xte_rms_m": xte_rms,
            "final_xte_rms_m": final_xte_rms,
            "gerr_rms_m": gerr_rms,
            "final_gerr_rms_m": final_gerr_rms,
            "speed_rms_kt": speed_rms,
            "final_speed_rms_kt": final_speed_rms,
            "max_abs_vs_mps": max_abs_vs,
            "threshold_upward_vs_excess_mps": threshold_upward_vs_excess,
            "threshold_glideslope_window_excess_dots": threshold_glideslope_window_excess,
            "threshold_glideslope_saturation_excess_dots": threshold_glideslope_saturation_excess,
            "final_heading_rms_deg": final_heading_rms,
            "pitch_rate_proxy_p95": pitch_rate_p95,
            "roll_rate_proxy_p95": roll_rate_p95,
            "throttle_rate_proxy_p95": throttle_rate_p95,
            "speedbrake_rate_proxy_p95": speedbrake_rate_p95,
            "pitch_saturation_ratio": pitch_saturation_ratio,
            "roll_saturation_ratio": roll_saturation_ratio,
            "throttle_saturation_ratio": throttle_saturation_ratio,
            "parallel_offset_count": len(parallel_offset_excesses),
            "parallel_offset_ratio": parallel_offset_ratio,
            "parallel_offset_mean_excess_norm": parallel_offset_mean_excess,
            "parallel_offset_max_excess_norm": parallel_offset_max_excess,
            "gerr_reference_offset_median_m": gerr_reference_offset,
            "physics_residual_mean_abs_m": physics_residual_mean,
            "physics_residual_max_abs_m": physics_residual_max,
            "pre_threshold_wow_count": pre_threshold_wow_count,
            "shield_activation_count": shield_activation_count,
            "shield_fallback_to_baseline_required": shield_fallback,
        },
        "components": components,
        "total_loss": total_loss,
        "reward": -total_loss,
        "notes": [
            "Objective is for offline selection, shadow analysis, and future PPO reward shaping.",
            "Lower total_loss is better; reward is the negative loss.",
            "Physics residual is the median-offset residual disagreement between controller and real geometric error.",
            "Threshold upward vertical speed is penalized separately from sink rate so ballooning near the runway is not treated as a good flare.",
            "Threshold glideslope saturation is penalized separately so a pegged cockpit GS is not hidden by the geometric profile score.",
            "Parallel-offset penalty catches final tracks that are nearly runway-aligned while still displaced from the centerline.",
            "Shield fallback adds a large penalty because future live integration must ignore that neural suggestion.",
        ],
    }


def evaluate_telemetry_file(
    telemetry_jsonl: Path,
    *,
    shield_report_json: Path | None = None,
    config: ObjectiveConfig = ObjectiveConfig(),
) -> dict[str, Any]:
    return evaluate_neural_pid_objective(
        _read_jsonl(telemetry_jsonl),
        shield_report=_read_json(shield_report_json),
        config=config,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate neural-PID/PPO objective components from telemetry JSONL.")
    parser.add_argument("--telemetry-jsonl", required=True)
    parser.add_argument("--shield-report", default=None)
    parser.add_argument("--out-json", default=None)
    args = parser.parse_args()

    result = evaluate_telemetry_file(
        Path(args.telemetry_jsonl),
        shield_report_json=Path(args.shield_report) if args.shield_report else None,
    )
    if args.out_json:
        out = Path(args.out_json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
