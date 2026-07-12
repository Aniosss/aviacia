from __future__ import annotations

import argparse
import json
import math
import statistics
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INDEX = ROOT / "runs" / "datasets" / "xppython_a330_glideslope_quality_v0" / "quality_dataset_index.json"
DEFAULT_BASELINE_CONFIG = ROOT / "config" / "ismpu_bridge_06r_smooth_glideslope_config.json"
DEFAULT_OPTIMIZED_CONFIG = ROOT / "config" / "ismpu_bridge_06r_smooth_glideslope_optimized.json"


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def _float(value: Any) -> float | None:
    return float(value) if _is_number(value) else None


def _mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _rms(values: list[float]) -> float | None:
    return math.sqrt(statistics.fmean([value * value for value in values])) if values else None


def _percentile(values: list[float], percentile: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, round((len(ordered) - 1) * percentile)))
    return ordered[index]


def _rate_abs(values: list[tuple[float, float]]) -> list[float]:
    rates: list[float] = []
    previous: tuple[float, float] | None = None
    for seq, value in values:
        if previous is None:
            previous = (seq, value)
            continue
        prev_seq, prev_value = previous
        # Controller stdout is rate-limited, so sequence delta is only a proxy. Keep this
        # as a smoothness diagnostic, not a physical deg/s claim.
        dt_proxy = max(seq - prev_seq, 1.0)
        rates.append(abs(value - prev_value) / dt_proxy)
        previous = (seq, value)
    return rates


@dataclass(slots=True)
class RunScore:
    scenario: str
    layer: str
    accepted: bool
    telemetry_jsonl: str
    sample_count: int
    final_sample_count: int
    early_sample_count: int
    real_gerr_rms_m: float | None
    real_gerr_mean_m: float | None
    real_gerr_positive_mean_m: float | None
    real_gerr_positive_excess_mean_m: float | None
    real_gerr_below_gt_5m_ratio: float | None
    real_gerr_max_positive_m: float | None
    final_real_gerr_rms_m: float | None
    final_real_gerr_mean_m: float | None
    final_real_gerr_positive_excess_mean_m: float | None
    final_real_gerr_below_gt_5m_ratio: float | None
    final_real_gerr_max_positive_m: float | None
    early_real_gerr_rms_m: float | None
    early_real_gerr_mean_m: float | None
    early_real_gerr_positive_excess_mean_m: float | None
    early_real_gerr_below_gt_5m_ratio: float | None
    early_real_gerr_max_positive_m: float | None
    threshold_real_gerr_m: float | None
    threshold_radio_altitude_m: float | None
    threshold_ias_kt: float | None
    threshold_vertical_speed_mps: float | None
    threshold_localizer_dots: float | None
    threshold_glideslope_dots: float | None
    threshold_heading_error_deg: float | None
    max_abs_vs_mps: float | None
    early_max_abs_vs_mps: float | None
    early_min_vs_mps: float | None
    early_vertical_drop_mps: float | None
    early_vertical_drop_excess_mps: float | None
    early_min_ias_kt: float | None
    early_low_ias_excess_kt: float | None
    final_max_abs_vs_mps: float | None
    above_profile_climb_ratio: float | None
    above_profile_climb_max_vs_mps: float | None
    above_profile_climb_excess_mean_mps: float | None
    idle_drag_above_profile_climb_count: int
    gerr_disagreement_mean_abs_m: float | None
    gerr_disagreement_max_abs_m: float | None
    gerr_reference_offset_median_m: float | None
    gerr_residual_disagreement_mean_abs_m: float | None
    gerr_residual_disagreement_max_abs_m: float | None
    controller_above_real_not_above_ratio: float | None
    controller_above_real_not_above_count: int
    pitch_cmd_saturation_ratio: float | None
    pitch_cmd_rate_proxy_p95: float | None
    score: float


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    if not path.exists():
        return records
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.strip():
            records.append(json.loads(line))
    return records


def score_records(dataset_record: dict[str, Any], root: Path) -> RunScore:
    telemetry_path = root / dataset_record["artifacts"]["telemetry_jsonl"]
    records = _read_jsonl(telemetry_path)
    values: list[float] = []
    final_values: list[float] = []
    early_values: list[float] = []
    vertical_speeds: list[float] = []
    final_vertical_speeds: list[float] = []
    early_vertical_speeds: list[float] = []
    early_ias_kt_values: list[float] = []
    above_profile_samples = 0
    above_profile_climb_vs: list[float] = []
    idle_drag_above_profile_climb_count = 0
    gerr_disagreement_signed: list[float] = []
    gerr_disagreement_abs: list[float] = []
    controller_above_with_real_samples = 0
    controller_above_real_not_above_count = 0
    pitch_cmds: list[float] = []
    pitch_cmd_series: list[tuple[float, float]] = []
    threshold: dict[str, Any] | None = None

    closest_threshold_distance = math.inf
    for record in records:
        state = record.get("state", {})
        errors = record.get("errors", {})
        command = record.get("command", {})
        distance_m = _float(state.get("distance_to_threshold_m"))
        indicated_gerr_m = _float(errors.get("geometric_error_m"))
        real_gerr_m = _float(errors.get("real_geometric_error_m"))
        vertical_speed_mps = _float(state.get("vertical_speed_mps"))
        ias_mps = _float(state.get("ias_mps"))
        pitch_cmd_deg = _float(command.get("pitch_cmd_deg"))
        throttle_norm = _float(command.get("throttle_norm"))
        speedbrake_cmd_ratio = _float(command.get("speedbrake_cmd_ratio"))
        seq = _float(record.get("seq"))
        if distance_m is not None and abs(distance_m) < closest_threshold_distance:
            closest_threshold_distance = abs(distance_m)
            threshold = record
        if real_gerr_m is not None and distance_m is not None and distance_m <= 24000.0:
            values.append(real_gerr_m)
            if distance_m <= 6500.0:
                final_values.append(real_gerr_m)
            else:
                early_values.append(real_gerr_m)
        if (
            indicated_gerr_m is not None
            and real_gerr_m is not None
            and distance_m is not None
            and distance_m <= 24000.0
        ):
            signed_disagreement = indicated_gerr_m - real_gerr_m
            gerr_disagreement_signed.append(signed_disagreement)
            gerr_disagreement_abs.append(abs(signed_disagreement))
            if 2500.0 <= distance_m <= 12500.0 and indicated_gerr_m <= -12.0:
                controller_above_with_real_samples += 1
                if real_gerr_m > -12.0:
                    controller_above_real_not_above_count += 1
        if vertical_speed_mps is not None and distance_m is not None and distance_m <= 24000.0:
            vertical_speeds.append(vertical_speed_mps)
            if distance_m <= 6500.0:
                final_vertical_speeds.append(vertical_speed_mps)
            else:
                early_vertical_speeds.append(vertical_speed_mps)
                if ias_mps is not None:
                    early_ias_kt_values.append(ias_mps * 1.94384)
        if (
            indicated_gerr_m is not None
            and vertical_speed_mps is not None
            and distance_m is not None
            and 2500.0 <= distance_m <= 12500.0
            and indicated_gerr_m <= -12.0
        ):
            above_profile_samples += 1
            if vertical_speed_mps > 0.5:
                above_profile_climb_vs.append(vertical_speed_mps)
                if (
                    throttle_norm is not None
                    and throttle_norm <= 0.08
                    and speedbrake_cmd_ratio is not None
                    and speedbrake_cmd_ratio >= 0.20
                    and pitch_cmd_deg is not None
                    and pitch_cmd_deg < -1.0
                ):
                    idle_drag_above_profile_climb_count += 1
        if pitch_cmd_deg is not None and distance_m is not None and distance_m <= 24000.0:
            pitch_cmds.append(pitch_cmd_deg)
            if seq is not None:
                pitch_cmd_series.append((seq, pitch_cmd_deg))

    def positive(values_: list[float]) -> list[float]:
        return [max(value, 0.0) for value in values_]

    def positive_excess(values_: list[float]) -> list[float]:
        return [max(value - 5.0, 0.0) for value in values_]

    def below_ratio(values_: list[float]) -> float | None:
        return None if not values_ else sum(1 for value in values_ if value > 5.0) / len(values_)

    threshold_errors = (threshold or {}).get("errors", {})
    threshold_state = (threshold or {}).get("state", {})
    threshold_real_gerr_m = _float(threshold_errors.get("real_geometric_error_m"))
    threshold_ra_m = _float(threshold_state.get("radio_altitude_m"))
    threshold_ias_mps = _float(threshold_state.get("ias_mps"))
    threshold_ias_kt = None if threshold_ias_mps is None else threshold_ias_mps * 1.94384
    threshold_vs_mps = _float(threshold_state.get("vertical_speed_mps"))
    threshold_localizer_dots = _float(threshold_errors.get("localizer_dots"))
    threshold_glideslope_dots = _float(threshold_errors.get("glideslope_dots"))
    threshold_heading_error_deg = _float(threshold_errors.get("heading_deg"))

    max_abs_vs_mps = max([abs(value) for value in vertical_speeds], default=None)
    early_max_abs_vs_mps = max([abs(value) for value in early_vertical_speeds], default=None)
    early_min_vs_mps = min(early_vertical_speeds, default=None)
    early_vertical_drop_mps = None if early_min_vs_mps is None else max(-early_min_vs_mps, 0.0)
    early_vertical_drop_excess_mps = None if early_vertical_drop_mps is None else max(early_vertical_drop_mps - 14.0, 0.0)
    early_min_ias_kt = min(early_ias_kt_values, default=None)
    early_low_ias_excess_kt = None if early_min_ias_kt is None else max(120.0 - early_min_ias_kt, 0.0)
    final_max_abs_vs_mps = max([abs(value) for value in final_vertical_speeds], default=None)
    above_profile_climb_ratio = (
        None if above_profile_samples <= 0 else len(above_profile_climb_vs) / above_profile_samples
    )
    above_profile_climb_max_vs_mps = max(above_profile_climb_vs, default=None)
    above_profile_climb_excess_mean_mps = _mean([max(value - 0.5, 0.0) for value in above_profile_climb_vs])
    gerr_reference_offset_median_m = (
        statistics.median(gerr_disagreement_signed) if gerr_disagreement_signed else None
    )
    gerr_residual_disagreement_abs = (
        []
        if gerr_reference_offset_median_m is None
        else [abs(value - gerr_reference_offset_median_m) for value in gerr_disagreement_signed]
    )
    gerr_disagreement_mean_abs_m = _mean(gerr_disagreement_abs)
    gerr_disagreement_max_abs_m = max(gerr_disagreement_abs, default=None)
    gerr_residual_disagreement_mean_abs_m = _mean(gerr_residual_disagreement_abs)
    gerr_residual_disagreement_max_abs_m = max(gerr_residual_disagreement_abs, default=None)
    controller_above_real_not_above_ratio = (
        None
        if controller_above_with_real_samples <= 0
        else controller_above_real_not_above_count / controller_above_with_real_samples
    )
    pitch_saturation_ratio = (
        None if not pitch_cmds else sum(1 for value in pitch_cmds if abs(value) >= 10.5) / len(pitch_cmds)
    )
    pitch_rate_proxy = _percentile(_rate_abs(pitch_cmd_series), 0.95)

    all_positive_excess = _mean(positive_excess(values)) or 0.0
    final_positive_excess = _mean(positive_excess(final_values)) or 0.0
    all_rms = _rms(values) or 120.0
    final_rms = _rms(final_values) or all_rms
    max_positive = max(positive(values), default=0.0)
    final_max_positive = max(positive(final_values), default=0.0)
    threshold_low_penalty = max((threshold_real_gerr_m or 0.0) - 8.0, 0.0)
    threshold_high_penalty = max(-28.0 - (threshold_real_gerr_m or 0.0), 0.0)
    threshold_high_target_penalty = max(-15.0 - (threshold_real_gerr_m or 0.0), 0.0)
    threshold_upward_vs_penalty = max((threshold_vs_mps or 0.0) - 0.5, 0.0)
    threshold_localizer_penalty = max(abs(threshold_localizer_dots or 0.0) - 0.15, 0.0)
    threshold_glideslope_window_penalty = max(abs(threshold_glideslope_dots or 0.0) - 0.5, 0.0)
    threshold_glideslope_saturation_penalty = max(abs(threshold_glideslope_dots or 0.0) - 2.45, 0.0)
    threshold_heading_penalty = max(abs(threshold_heading_error_deg or 0.0) - 1.0, 0.0)
    early_vs_penalty = max((early_max_abs_vs_mps or 0.0) - 14.0, 0.0)
    early_drop_penalty = early_vertical_drop_excess_mps or 0.0
    early_low_ias_penalty = early_low_ias_excess_kt or 0.0
    vs_penalty = max((final_max_abs_vs_mps or 0.0) - 8.0, 0.0)
    above_profile_climb_penalty = 0.0
    above_profile_climb_penalty += 18.0 * (above_profile_climb_excess_mean_mps or 0.0)
    above_profile_climb_penalty += 12.0 * (above_profile_climb_ratio or 0.0)
    above_profile_climb_penalty += 0.75 * idle_drag_above_profile_climb_count
    saturation_penalty = 80.0 * (pitch_saturation_ratio or 0.0)
    score = (
        0.55 * all_rms
        + 1.10 * final_rms
        + 2.20 * all_positive_excess
        + 2.80 * final_positive_excess
        + 0.18 * max_positive
        + 0.32 * final_max_positive
        + 4.00 * threshold_low_penalty
        + 1.50 * threshold_high_penalty
        + 4.00 * threshold_high_target_penalty
        + 6.00 * threshold_upward_vs_penalty
        + 80.0 * threshold_localizer_penalty
        + 45.0 * threshold_glideslope_window_penalty
        + 180.0 * threshold_glideslope_saturation_penalty
        + 3.00 * threshold_heading_penalty
        + 1.75 * early_vs_penalty
        + 2.75 * early_drop_penalty
        + 0.18 * early_low_ias_penalty
        + 3.50 * vs_penalty
        + above_profile_climb_penalty
        + saturation_penalty
    )

    return RunScore(
        scenario=str(dataset_record.get("scenario", "")),
        layer=str(dataset_record.get("layer", "")),
        accepted=bool(dataset_record.get("quality_accepted", False)),
        telemetry_jsonl=str(telemetry_path),
        sample_count=len(values),
        final_sample_count=len(final_values),
        early_sample_count=len(early_values),
        real_gerr_rms_m=_rms(values),
        real_gerr_mean_m=_mean(values),
        real_gerr_positive_mean_m=_mean(positive(values)),
        real_gerr_positive_excess_mean_m=_mean(positive_excess(values)),
        real_gerr_below_gt_5m_ratio=below_ratio(values),
        real_gerr_max_positive_m=max(positive(values), default=None),
        final_real_gerr_rms_m=_rms(final_values),
        final_real_gerr_mean_m=_mean(final_values),
        final_real_gerr_positive_excess_mean_m=_mean(positive_excess(final_values)),
        final_real_gerr_below_gt_5m_ratio=below_ratio(final_values),
        final_real_gerr_max_positive_m=max(positive(final_values), default=None),
        early_real_gerr_rms_m=_rms(early_values),
        early_real_gerr_mean_m=_mean(early_values),
        early_real_gerr_positive_excess_mean_m=_mean(positive_excess(early_values)),
        early_real_gerr_below_gt_5m_ratio=below_ratio(early_values),
        early_real_gerr_max_positive_m=max(positive(early_values), default=None),
        threshold_real_gerr_m=threshold_real_gerr_m,
        threshold_radio_altitude_m=threshold_ra_m,
        threshold_ias_kt=threshold_ias_kt,
        threshold_vertical_speed_mps=threshold_vs_mps,
        threshold_localizer_dots=threshold_localizer_dots,
        threshold_glideslope_dots=threshold_glideslope_dots,
        threshold_heading_error_deg=threshold_heading_error_deg,
        max_abs_vs_mps=max_abs_vs_mps,
        early_max_abs_vs_mps=early_max_abs_vs_mps,
        early_min_vs_mps=early_min_vs_mps,
        early_vertical_drop_mps=early_vertical_drop_mps,
        early_vertical_drop_excess_mps=early_vertical_drop_excess_mps,
        early_min_ias_kt=early_min_ias_kt,
        early_low_ias_excess_kt=early_low_ias_excess_kt,
        final_max_abs_vs_mps=final_max_abs_vs_mps,
        above_profile_climb_ratio=above_profile_climb_ratio,
        above_profile_climb_max_vs_mps=above_profile_climb_max_vs_mps,
        above_profile_climb_excess_mean_mps=above_profile_climb_excess_mean_mps,
        idle_drag_above_profile_climb_count=idle_drag_above_profile_climb_count,
        gerr_disagreement_mean_abs_m=gerr_disagreement_mean_abs_m,
        gerr_disagreement_max_abs_m=gerr_disagreement_max_abs_m,
        gerr_reference_offset_median_m=gerr_reference_offset_median_m,
        gerr_residual_disagreement_mean_abs_m=gerr_residual_disagreement_mean_abs_m,
        gerr_residual_disagreement_max_abs_m=gerr_residual_disagreement_max_abs_m,
        controller_above_real_not_above_ratio=controller_above_real_not_above_ratio,
        controller_above_real_not_above_count=controller_above_real_not_above_count,
        pitch_cmd_saturation_ratio=pitch_saturation_ratio,
        pitch_cmd_rate_proxy_p95=pitch_rate_proxy,
        score=score,
    )


def _asdict(score: RunScore) -> dict[str, Any]:
    return {field: getattr(score, field) for field in RunScore.__dataclass_fields__}


def _finite(values: list[float | None]) -> list[float]:
    return [float(value) for value in values if value is not None and math.isfinite(float(value))]


def summarize(scores: list[RunScore]) -> dict[str, Any]:
    accepted = [score for score in scores if score.accepted]
    scored = accepted if accepted else scores
    return {
        "scored_count": len(scores),
        "run_count": len(scores),
        "accepted_count": len(accepted),
        "used_for_summary_count": len(scored),
        "used_rejected_for_summary": not accepted,
        "score_mean": _mean([score.score for score in scored]),
        "score_p90": _percentile([score.score for score in scored], 0.90),
        "real_gerr_rms_mean_m": _mean(_finite([score.real_gerr_rms_m for score in scored])),
        "early_real_gerr_rms_mean_m": _mean(_finite([score.early_real_gerr_rms_m for score in scored])),
        "final_real_gerr_rms_mean_m": _mean(_finite([score.final_real_gerr_rms_m for score in scored])),
        "below_gt_5m_ratio_mean": _mean(_finite([score.real_gerr_below_gt_5m_ratio for score in scored])),
        "early_below_gt_5m_ratio_mean": _mean(_finite([score.early_real_gerr_below_gt_5m_ratio for score in scored])),
        "final_below_gt_5m_ratio_mean": _mean(_finite([score.final_real_gerr_below_gt_5m_ratio for score in scored])),
        "positive_excess_mean_m": _mean(_finite([score.real_gerr_positive_excess_mean_m for score in scored])),
        "early_positive_excess_mean_m": _mean(_finite([score.early_real_gerr_positive_excess_mean_m for score in scored])),
        "final_positive_excess_mean_m": _mean(_finite([score.final_real_gerr_positive_excess_mean_m for score in scored])),
        "early_max_abs_vs_p90_mps": _percentile(_finite([score.early_max_abs_vs_mps for score in scored]), 0.90),
        "early_vertical_drop_p90_mps": _percentile(_finite([score.early_vertical_drop_mps for score in scored]), 0.90),
        "early_vertical_drop_excess_mean_mps": _mean(_finite([score.early_vertical_drop_excess_mps for score in scored])),
        "early_min_ias_p10_kt": _percentile(_finite([score.early_min_ias_kt for score in scored]), 0.10),
        "early_low_ias_excess_mean_kt": _mean(_finite([score.early_low_ias_excess_kt for score in scored])),
        "above_profile_climb_ratio_mean": _mean(_finite([score.above_profile_climb_ratio for score in scored])),
        "above_profile_climb_max_vs_p90_mps": _percentile(
            _finite([score.above_profile_climb_max_vs_mps for score in scored]),
            0.90,
        ),
        "above_profile_climb_excess_mean_mps": _mean(
            _finite([score.above_profile_climb_excess_mean_mps for score in scored])
        ),
        "idle_drag_above_profile_climb_count": sum(
            score.idle_drag_above_profile_climb_count for score in scored
        ),
        "gerr_disagreement_mean_abs_m": _mean(_finite([score.gerr_disagreement_mean_abs_m for score in scored])),
        "gerr_disagreement_max_abs_m": max(
            _finite([score.gerr_disagreement_max_abs_m for score in scored]),
            default=None,
        ),
        "gerr_reference_offset_median_m": _mean(_finite([score.gerr_reference_offset_median_m for score in scored])),
        "gerr_residual_disagreement_mean_abs_m": _mean(
            _finite([score.gerr_residual_disagreement_mean_abs_m for score in scored])
        ),
        "gerr_residual_disagreement_max_abs_m": max(
            _finite([score.gerr_residual_disagreement_max_abs_m for score in scored]),
            default=None,
        ),
        "controller_above_real_not_above_ratio_mean": _mean(
            _finite([score.controller_above_real_not_above_ratio for score in scored])
        ),
        "controller_above_real_not_above_count": sum(
            score.controller_above_real_not_above_count for score in scored
        ),
        "threshold_real_gerr_mean_m": _mean(_finite([score.threshold_real_gerr_m for score in scored])),
        "threshold_real_gerr_p10_m": _percentile(_finite([score.threshold_real_gerr_m for score in scored]), 0.10),
        "threshold_real_gerr_p90_m": _percentile(_finite([score.threshold_real_gerr_m for score in scored]), 0.90),
        "pitch_saturation_ratio_mean": _mean(_finite([score.pitch_cmd_saturation_ratio for score in scored])),
        "worst_runs": [_asdict(score) for score in sorted(scored, key=lambda item: item.score, reverse=True)[:12]],
    }


def _set(raw: dict[str, Any], path: tuple[str, ...], value: Any) -> None:
    current = raw
    for key in path[:-1]:
        current = current.setdefault(key, {})
    current[path[-1]] = value


def make_candidates(baseline: dict[str, Any], summary: dict[str, Any]) -> dict[str, dict[str, Any]]:
    high_below_exposure = (summary.get("below_gt_5m_ratio_mean") or 0.0) > 0.20
    threshold_mean = summary.get("threshold_real_gerr_mean_m") or 0.0

    candidates: dict[str, dict[str, Any]] = {"baseline": deepcopy(baseline)}

    balanced = deepcopy(baseline)
    _set(balanced, ("geometric_profile_start_distance_m",), 28000.0)
    _set(balanced, ("geometric_profile_vs_gain",), 0.052 if high_below_exposure else 0.045)
    _set(balanced, ("geometric_profile_vs_correction_limit_mps",), 7.0)
    _set(balanced, ("max_glideslope_climb_mps",), 1.0)
    _set(balanced, ("max_glideslope_descent_mps",), 6.3)
    _set(balanced, ("final_below_profile_guard_distance_m",), 26000.0)
    _set(balanced, ("final_below_profile_guard_error_m",), 24.0)
    _set(balanced, ("final_below_profile_min_vs_mps",), 0.35)
    _set(balanced, ("glideslope_vs_gain",), 2.15)
    _set(balanced, ("pitch_attitude_damping_gain",), 0.07)
    _set(balanced, ("pitch_rate_damping_gain",), 0.10)
    _set(balanced, ("max_pitch_command_rate_deg_s",), 2.2)
    if threshold_mean < -18.0:
        _set(balanced, ("final_below_profile_guard_error_m",), 28.0)
        _set(balanced, ("final_below_profile_min_vs_mps",), 0.25)
    candidates["v1_balanced_vertical"] = balanced

    smooth = deepcopy(balanced)
    _set(smooth, ("geometric_profile_vs_gain",), 0.047)
    _set(smooth, ("max_glideslope_climb_mps",), 0.8)
    _set(smooth, ("final_below_profile_guard_error_m",), 28.0)
    _set(smooth, ("final_below_profile_min_vs_mps",), 0.25)
    _set(smooth, ("glideslope_vs_gain",), 1.95)
    _set(smooth, ("max_pitch_command_rate_deg_s",), 2.0)
    candidates["v1_smooth_vertical"] = smooth

    capture = deepcopy(balanced)
    _set(capture, ("geometric_profile_vs_gain",), 0.060)
    _set(capture, ("max_glideslope_climb_mps",), 1.2)
    _set(capture, ("final_below_profile_guard_error_m",), 18.0)
    _set(capture, ("final_below_profile_min_vs_mps",), 0.55)
    _set(capture, ("glideslope_vs_gain",), 2.25)
    _set(capture, ("pitch_attitude_damping_gain",), 0.08)
    _set(capture, ("pitch_rate_damping_gain",), 0.12)
    candidates["v1_capture_vertical"] = capture

    return candidates


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def write_report(out_dir: Path, summary: dict[str, Any], recommended_name: str, optimized_config: Path) -> None:
    def fmt(value: Any, digits: int = 1) -> str:
        return "n/a" if value is None else f"{float(value):.{digits}f}"

    lines = [
        "# PID Data Tuning Report",
        "",
        f"- Accepted runs analyzed: `{summary['accepted_count']}` of `{summary['scored_count']}`.",
        f"- Runs used for tuning summary: `{summary['used_for_summary_count']}`.",
        f"- Rejected runs used because no accepted runs existed: `{summary['used_rejected_for_summary']}`.",
        f"- Mean objective score: `{fmt(summary['score_mean'], 3)}`.",
        f"- P90 objective score: `{fmt(summary['score_p90'], 3)}`.",
        f"- Mean signed GS RMS: `{fmt(summary['real_gerr_rms_mean_m'])} m`.",
        f"- Mean final signed GS RMS: `{fmt(summary['final_real_gerr_rms_mean_m'])} m`.",
        f"- Mean below-profile ratio >5 m: `{fmt(summary['below_gt_5m_ratio_mean'], 2)}`.",
        f"- Mean final below-profile ratio >5 m: `{fmt(summary['final_below_gt_5m_ratio_mean'], 2)}`.",
        f"- Mean threshold real_gerr: `{fmt(summary['threshold_real_gerr_mean_m'])} m`.",
        f"- Recommended config: `{recommended_name}` -> `{_relative(optimized_config)}`.",
        "",
        "## Interpretation",
        "",
        "The dataset shows vertical-profile error and pitch saturation exposure even when the aircraft remains "
        "controllable. The tuned candidate adjusts geometric glidepath guidance and vertical-speed authority while "
        "keeping pitch damping/rate limiting conservative to avoid a new pitch oscillation.",
        "",
        "## Worst Accepted Runs By Objective",
        "",
    ]
    for run in summary["worst_runs"][:8]:
        lines.append(
            "- `{scenario}` layer=`{layer}` score=`{score:.1f}` below_ratio=`{below:.2f}` "
            "final_below_ratio=`{final_below:.2f}` threshold_gerr=`{threshold}`".format(
                scenario=run["scenario"],
                layer=run["layer"],
                score=run["score"],
                below=run["real_gerr_below_gt_5m_ratio"] or 0.0,
                final_below=run["final_real_gerr_below_gt_5m_ratio"] or 0.0,
                threshold=run["threshold_real_gerr_m"],
            )
        )
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Score the quality dataset and generate PID tuning candidates.")
    parser.add_argument("--dataset-index", default=str(DEFAULT_INDEX))
    parser.add_argument("--baseline-config", default=str(DEFAULT_BASELINE_CONFIG))
    parser.add_argument("--out-dir", default="")
    parser.add_argument("--optimized-config", default=str(DEFAULT_OPTIMIZED_CONFIG))
    parser.add_argument("--recommended-name", default="v1_balanced_vertical")
    args = parser.parse_args()

    out_dir = Path(args.out_dir) if args.out_dir else ROOT / "runs" / "tuning" / f"pid_data_tuning_{datetime.now():%Y%m%d_%H%M%S}"
    dataset_index = json.loads(Path(args.dataset_index).read_text(encoding="utf-8"))
    records = list(dataset_index.get("accepted", [])) + list(dataset_index.get("rejected", []))
    scores = [score_records(record, ROOT) for record in records]
    summary = summarize(scores)
    baseline = json.loads(Path(args.baseline_config).read_text(encoding="utf-8"))
    candidates = make_candidates(baseline, summary)
    recommended = candidates[args.recommended_name]

    configs_dir = out_dir / "configs"
    for name, config in candidates.items():
        _write_json(configs_dir / f"{name}.json", config)
    optimized_config = Path(args.optimized_config)
    _write_json(optimized_config, recommended)
    _write_json(out_dir / "run_scores.json", [_asdict(score) for score in scores])
    _write_json(out_dir / "summary.json", summary)
    _write_json(
        out_dir / "candidate_manifest.json",
        {
            "created_at": datetime.now().isoformat(),
            "dataset_index": _relative(Path(args.dataset_index)),
            "baseline_config": _relative(Path(args.baseline_config)),
            "optimized_config": _relative(optimized_config),
            "recommended_name": args.recommended_name,
            "candidates": {name: _relative(configs_dir / f"{name}.json") for name in candidates},
        },
    )
    write_report(out_dir, summary, args.recommended_name, optimized_config)
    print(
        json.dumps(
            {
                "out_dir": _relative(out_dir),
                "optimized_config": _relative(optimized_config),
                "recommended_name": args.recommended_name,
                "summary": summary,
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
