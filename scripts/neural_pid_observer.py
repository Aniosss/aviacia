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
class ObserverConfig:
    max_distance_m: float = 24000.0
    final_distance_m: float = 6500.0
    localizer_track_window_m: float = 9000.0
    turn_response_command_deg: float = 2.0
    energy_target_speed_kt: float = 140.0
    energy_low_throttle: float = 0.12
    energy_drag_speedbrake: float = 0.05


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


def _series_delta(series: list[tuple[float, float]]) -> list[tuple[float, float]]:
    deltas: list[tuple[float, float]] = []
    previous: tuple[float, float] | None = None
    for seq, value in series:
        if previous is None:
            previous = (seq, value)
            continue
        prev_seq, prev_value = previous
        dt_proxy = max(seq - prev_seq, 1.0)
        deltas.append((seq, (value - prev_value) / dt_proxy))
        previous = (seq, value)
    return deltas


def _safe_ratio(numerator: float | None, denominator: float | None) -> float | None:
    if numerator is None or denominator is None or abs(denominator) < 1e-9:
        return None
    return numerator / denominator


def estimate_observer_features(
    records: list[dict[str, Any]],
    *,
    config: ObserverConfig = ObserverConfig(),
) -> dict[str, Any]:
    """Estimate physics-informed hidden-state features from telemetry.

    This is the deterministic observer scaffold for the Neural-PID roadmap. It is
    not a trained PINN and it does not feed live control. The fields are designed
    as stable supervised/PPO features and diagnostics for a future observer head.
    """

    xte: list[float] = []
    final_xte: list[float] = []
    heading_errors: list[float] = []
    final_heading_errors: list[float] = []
    real_gerr: list[float] = []
    final_real_gerr: list[float] = []
    indicated_minus_real_gerr: list[float] = []
    ias_kt: list[float] = []
    speed_error_kt: list[float] = []
    throttle_values: list[float] = []
    speedbrake_values: list[float] = []
    vertical_speeds: list[float] = []
    roll_cmd_abs: list[float] = []
    roll_response_abs: list[float] = []
    roll_response_ratios: list[float] = []
    heading_response_abs: list[float] = []
    heading_response_ratios: list[float] = []
    energy_residuals: list[float] = []
    drag_while_fast_count = 0
    low_throttle_fast_count = 0
    sample_count = 0

    lat_series: list[tuple[float, float]] = []
    hdg_err_series: list[tuple[float, float]] = []
    roll_series: list[tuple[float, float]] = []

    for record in records:
        distance_m = _nested(record, "state", "distance_to_threshold_m")
        if distance_m is None or distance_m > config.max_distance_m:
            continue
        sample_count += 1
        is_final = distance_m <= config.final_distance_m

        seq = _float(record.get("seq"))
        lateral_deviation_m = _nested(record, "state", "lateral_deviation_m")
        if lateral_deviation_m is not None:
            xte.append(lateral_deviation_m)
            if is_final:
                final_xte.append(lateral_deviation_m)
            if seq is not None:
                lat_series.append((seq, lateral_deviation_m))

        heading_error_deg = _nested(record, "errors", "heading_deg")
        if heading_error_deg is not None:
            heading_errors.append(heading_error_deg)
            if is_final:
                final_heading_errors.append(heading_error_deg)
            if seq is not None:
                hdg_err_series.append((seq, heading_error_deg))

        real_gerr_m = _nested(record, "errors", "real_geometric_error_m")
        indicated_gerr_m = _nested(record, "errors", "geometric_error_m")
        if real_gerr_m is not None:
            real_gerr.append(real_gerr_m)
            if is_final:
                final_real_gerr.append(real_gerr_m)
        if real_gerr_m is not None and indicated_gerr_m is not None:
            indicated_minus_real_gerr.append(indicated_gerr_m - real_gerr_m)

        ias_mps = _nested(record, "state", "ias_mps")
        vs_mps = _nested(record, "state", "vertical_speed_mps")
        throttle = _nested(record, "command", "throttle_norm")
        speedbrake = _nested(record, "command", "speedbrake_cmd_ratio")
        if ias_mps is not None:
            speed_kt = ias_mps * KT_PER_MPS
            ias_kt.append(speed_kt)
            speed_error = speed_kt - config.energy_target_speed_kt
            speed_error_kt.append(speed_error)
            if throttle is not None and throttle <= config.energy_low_throttle and speed_error > 10.0:
                low_throttle_fast_count += 1
            if speedbrake is not None and speedbrake >= config.energy_drag_speedbrake and speed_error > 10.0:
                drag_while_fast_count += 1
        if vs_mps is not None:
            vertical_speeds.append(vs_mps)
        if throttle is not None:
            throttle_values.append(throttle)
        if speedbrake is not None:
            speedbrake_values.append(speedbrake)
        if ias_mps is not None and throttle is not None and speedbrake is not None:
            energy_residuals.append((ias_mps * KT_PER_MPS - config.energy_target_speed_kt) - 35.0 * throttle + 18.0 * speedbrake)

        roll_cmd = _nested(record, "command", "roll_cmd_deg")
        roll_deg = _nested(record, "state", "roll_deg")
        if roll_cmd is not None:
            roll_cmd_abs.append(abs(roll_cmd))
            if seq is not None and roll_deg is not None:
                roll_series.append((seq, roll_deg))

    lat_rates = [abs(value) for _seq, value in _series_delta(lat_series)]
    heading_rates = [abs(value) for _seq, value in _series_delta(hdg_err_series)]
    roll_rates = [abs(value) for _seq, value in _series_delta(roll_series)]

    if roll_cmd_abs and roll_rates:
        command_scale = _mean([value for value in roll_cmd_abs if value >= config.turn_response_command_deg])
        response_scale = _p95(roll_rates)
        ratio = _safe_ratio(response_scale, command_scale)
        if ratio is not None:
            roll_response_ratios.append(ratio)
        roll_response_abs.extend(roll_rates)

    if roll_cmd_abs and heading_rates:
        command_scale = _mean([value for value in roll_cmd_abs if value >= config.turn_response_command_deg])
        response_scale = _p95(heading_rates)
        ratio = _safe_ratio(response_scale, command_scale)
        if ratio is not None:
            heading_response_ratios.append(ratio)
        heading_response_abs.extend(heading_rates)

    gerr_offset = statistics.median(indicated_minus_real_gerr) if indicated_minus_real_gerr else 0.0
    gerr_residuals = [abs(value - gerr_offset) for value in indicated_minus_real_gerr]
    final_xte_rms = _rms(final_xte)
    final_heading_rms = _rms(final_heading_errors)

    features = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "sample_count": len(records),
        "used_sample_count": sample_count,
        "observer_kind": "deterministic_pd_pinn_scaffold",
        "hidden_state_estimates": {
            "cross_track_rms_m": _rms(xte),
            "final_cross_track_rms_m": final_xte_rms,
            "heading_error_rms_deg": _rms(heading_errors),
            "final_heading_error_rms_deg": final_heading_rms,
            "glideslope_error_rms_m": _rms(real_gerr),
            "final_glideslope_error_rms_m": _rms(final_real_gerr),
            "sensor_glideslope_bias_median_m": gerr_offset,
            "sensor_glideslope_residual_p95_m": _p95(gerr_residuals),
            "roll_response_ratio_proxy": _mean(roll_response_ratios),
            "heading_response_ratio_proxy": _mean(heading_response_ratios),
            "roll_response_rate_p95_proxy": _p95(roll_response_abs),
            "heading_response_rate_p95_proxy": _p95(heading_response_abs),
            "lateral_drift_rate_p95_m_per_seq": _p95(lat_rates),
            "speed_error_mean_kt": _mean(speed_error_kt),
            "speed_error_rms_kt": _rms(speed_error_kt),
            "vertical_speed_rms_mps": _rms(vertical_speeds),
            "throttle_mean": _mean(throttle_values),
            "speedbrake_mean": _mean(speedbrake_values),
            "energy_residual_mean": _mean(energy_residuals),
            "energy_residual_rms": _rms(energy_residuals),
            "low_throttle_fast_ratio": low_throttle_fast_count / sample_count if sample_count else None,
            "drag_while_fast_ratio": drag_while_fast_count / sample_count if sample_count else None,
        },
        "physics_residuals": {
            "glideslope_bias_removed_residual_mean_m": _mean(gerr_residuals),
            "glideslope_bias_removed_residual_max_m": max(gerr_residuals, default=0.0),
            "energy_residual_mean": _mean(energy_residuals),
            "energy_residual_rms": _rms(energy_residuals),
        },
        "quality_flags": {
            "has_enough_samples": sample_count >= 20,
            "has_lateral_observation": bool(xte),
            "has_vertical_observation": bool(real_gerr),
            "has_control_response_observation": bool(roll_response_abs or heading_response_abs),
        },
        "notes": [
            "This is an offline deterministic observer scaffold, not trained PINN weights.",
            "Features are safe inputs for supervised PIDNN experiments and future PPO reward diagnostics.",
            "No live controller path consumes these estimates yet.",
        ],
    }
    return features


def estimate_telemetry_file(
    telemetry_jsonl: Path,
    *,
    config: ObserverConfig = ObserverConfig(),
) -> dict[str, Any]:
    return estimate_observer_features(_read_jsonl(telemetry_jsonl), config=config)


def main() -> None:
    parser = argparse.ArgumentParser(description="Estimate deterministic Neural-PID observer/PINN scaffold features from telemetry JSONL.")
    parser.add_argument("--telemetry-jsonl", required=True)
    parser.add_argument("--out-json", default=None)
    args = parser.parse_args()

    result = estimate_telemetry_file(Path(args.telemetry_jsonl))
    if args.out_json:
        out = Path(args.out_json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
