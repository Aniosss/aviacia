from __future__ import annotations

import json
import math
import re
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from .contracts import json_safe
from .glideslope_controller import ControllerConfig


REPORT_SECTION_START = "<!-- final-entry-gate-replay:start -->"
REPORT_SECTION_END = "<!-- final-entry-gate-replay:end -->"


@dataclass(slots=True)
class GateSnapshot:
    record_index: int
    phase: str
    distance_to_threshold_m: float
    lateral_deviation_m: float
    heading_error_deg: float
    localizer_deviation_dots: float
    glideslope_deviation_dots: float
    normalized_miss_score: float
    failed_reasons: list[str]

    def to_dict(self) -> dict[str, Any]:
        return json_safe(asdict(self))


@dataclass(slots=True)
class GateForecast:
    target_distance_m: float
    window_s: float
    samples: int
    start_record_index: int
    end_record_index: int
    start_distance_m: float
    end_distance_m: float
    start_lateral_abs_m: float
    end_lateral_abs_m: float
    start_heading_abs_deg: float
    end_heading_abs_deg: float
    lateral_slope_m_per_m: float
    heading_slope_deg_per_m: float
    projected_lateral_abs_m: float
    projected_heading_abs_deg: float
    projected_pass_lateral: bool
    projected_pass_heading: bool
    projected_failed_reasons: list[str]

    def to_dict(self) -> dict[str, Any]:
        return json_safe(asdict(self))


def _float(value: Any) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def _fmt(value: Any, precision: int = 1) -> str:
    numeric = _float(value)
    if not math.isfinite(numeric):
        return "n/a"
    return f"{numeric:.{precision}f}"


def _excess_abs(value: float, limit: float) -> float:
    if not (math.isfinite(value) and math.isfinite(limit)):
        return math.inf
    return max(abs(value) - limit, 0.0)


def _excess_upper(value: float, limit: float) -> float:
    if not (math.isfinite(value) and math.isfinite(limit)):
        return math.inf
    return max(value - limit, 0.0)


def _snapshot(index: int, record: dict[str, Any], config: ControllerConfig) -> GateSnapshot:
    state = record.get("state", {})
    reference = record.get("reference", {})
    distance_m = _float(state.get("distance_to_threshold_m"))
    lateral_m = _float(state.get("lateral_deviation_m"))
    heading_deg = _float(state.get("heading_error_deg"))
    loc_dots = _float(state.get("localizer_deviation_dots"))
    gs_dots = _float(state.get("glideslope_deviation_dots"))

    failed_reasons: list[str] = []
    checks = [
        ("distance", _excess_upper(distance_m, config.intercept_max_distance_m), max(config.intercept_max_distance_m, 1.0)),
        ("lateral", _excess_abs(lateral_m, config.intercept_lateral_arm_m), max(config.intercept_lateral_arm_m, 1.0)),
        ("heading", _excess_abs(heading_deg, config.intercept_heading_arm_deg), max(config.intercept_heading_arm_deg, 1.0)),
        ("localizer", _excess_abs(loc_dots, config.intercept_localizer_arm_dots), max(config.intercept_localizer_arm_dots, 0.1)),
        ("glideslope", _excess_abs(gs_dots, config.intercept_glideslope_arm_dots), max(config.intercept_glideslope_arm_dots, 0.1)),
    ]
    score = 0.0
    for name, excess, scale in checks:
        if excess > 0.0:
            failed_reasons.append(name)
        score += excess / scale if math.isfinite(excess) else math.inf
    return GateSnapshot(
        record_index=index,
        phase=str(reference.get("phase", "")),
        distance_to_threshold_m=distance_m,
        lateral_deviation_m=lateral_m,
        heading_error_deg=heading_deg,
        localizer_deviation_dots=loc_dots,
        glideslope_deviation_dots=gs_dots,
        normalized_miss_score=score,
        failed_reasons=failed_reasons,
    )


def _finite_state_value(record: dict[str, Any], name: str) -> float:
    return _float(record.get("state", {}).get(name))


def _forecast_final_entry(
    records: list[dict[str, Any]],
    config: ControllerConfig,
    window_s: float = 30.0,
) -> GateForecast | None:
    if len(records) < 2 or not math.isfinite(config.intercept_max_distance_m):
        return None

    indexed = [
        (index, record)
        for index, record in enumerate(records)
        if math.isfinite(_finite_state_value(record, "distance_to_threshold_m"))
        and math.isfinite(_finite_state_value(record, "lateral_deviation_m"))
        and math.isfinite(_finite_state_value(record, "heading_error_deg"))
    ]
    if len(indexed) < 2:
        return None

    last_t = _finite_state_value(indexed[-1][1], "sim_time_s")
    if math.isfinite(last_t):
        windowed = [
            item
            for item in indexed
            if math.isfinite(_finite_state_value(item[1], "sim_time_s"))
            and last_t - _finite_state_value(item[1], "sim_time_s") <= window_s
        ]
        if len(windowed) >= 2:
            indexed = windowed
        else:
            indexed = indexed[-120:]
    else:
        indexed = indexed[-120:]

    start_index, start_record = indexed[0]
    end_index, end_record = indexed[-1]
    start_distance_m = _finite_state_value(start_record, "distance_to_threshold_m")
    end_distance_m = _finite_state_value(end_record, "distance_to_threshold_m")
    if not math.isfinite(start_distance_m) or not math.isfinite(end_distance_m):
        return None
    if abs(end_distance_m - start_distance_m) < 1.0:
        return None

    start_lateral_abs_m = abs(_finite_state_value(start_record, "lateral_deviation_m"))
    end_lateral_abs_m = abs(_finite_state_value(end_record, "lateral_deviation_m"))
    start_heading_abs_deg = abs(_finite_state_value(start_record, "heading_error_deg"))
    end_heading_abs_deg = abs(_finite_state_value(end_record, "heading_error_deg"))

    lateral_slope = (end_lateral_abs_m - start_lateral_abs_m) / (end_distance_m - start_distance_m)
    heading_slope = (end_heading_abs_deg - start_heading_abs_deg) / (end_distance_m - start_distance_m)
    distance_delta = config.intercept_max_distance_m - end_distance_m
    projected_lateral_abs_m = end_lateral_abs_m + distance_delta * lateral_slope
    projected_heading_abs_deg = end_heading_abs_deg + distance_delta * heading_slope

    lateral_limit_m = config.intercept_lateral_arm_m
    heading_limit_deg = config.intercept_heading_arm_deg
    projected_pass_lateral = (
        math.isfinite(projected_lateral_abs_m)
        and math.isfinite(lateral_limit_m)
        and projected_lateral_abs_m <= lateral_limit_m
    )
    projected_pass_heading = (
        math.isfinite(projected_heading_abs_deg)
        and math.isfinite(heading_limit_deg)
        and projected_heading_abs_deg <= heading_limit_deg
    )
    failed_reasons: list[str] = []
    if not projected_pass_lateral:
        failed_reasons.append("lateral")
    if not projected_pass_heading:
        failed_reasons.append("heading")

    return GateForecast(
        target_distance_m=config.intercept_max_distance_m,
        window_s=window_s,
        samples=len(indexed),
        start_record_index=start_index,
        end_record_index=end_index,
        start_distance_m=start_distance_m,
        end_distance_m=end_distance_m,
        start_lateral_abs_m=start_lateral_abs_m,
        end_lateral_abs_m=end_lateral_abs_m,
        start_heading_abs_deg=start_heading_abs_deg,
        end_heading_abs_deg=end_heading_abs_deg,
        lateral_slope_m_per_m=lateral_slope,
        heading_slope_deg_per_m=heading_slope,
        projected_lateral_abs_m=projected_lateral_abs_m,
        projected_heading_abs_deg=projected_heading_abs_deg,
        projected_pass_lateral=projected_pass_lateral,
        projected_pass_heading=projected_pass_heading,
        projected_failed_reasons=failed_reasons,
    )


def _recommendations(
    first_allowed: GateSnapshot | None,
    closest: GateSnapshot | None,
    forecast: GateForecast | None,
) -> list[str]:
    if first_allowed is not None:
        return [
            "Final-entry gates were reached. Use the first_allowed_final_entry record as the earliest safe switch point."
        ]
    if closest is None:
        return ["No telemetry records were available for final-entry gate replay."]

    recommendations: list[str] = []
    if forecast is not None:
        if "lateral" in forecast.projected_failed_reasons:
            recommendations.append(
                "Projected lateral error at the final-entry distance remains above the gate. Tune lateral intercept/lookahead before glideslope PID."
            )
        if "heading" in forecast.projected_failed_reasons:
            recommendations.append(
                "Projected heading error at the final-entry distance remains above the gate. Reduce intercept angle or soften/retune lateral capture."
            )
        if not forecast.projected_failed_reasons and "distance" in closest.failed_reasons:
            recommendations.append(
                "Trajectory is projected to satisfy lateral/heading gates at the final-entry distance. Run the live episode longer before retuning."
            )
    if not recommendations and closest.failed_reasons:
        recommendations.append(
            "Closest final-entry candidate still fails gates: " + ", ".join(closest.failed_reasons) + "."
        )
    if not recommendations:
        recommendations.append("No final-entry gate recommendation generated.")
    return recommendations


def render_final_entry_replay_markdown(result: dict[str, Any]) -> str:
    closest = result.get("closest_final_entry_candidate") or {}
    forecast = result.get("final_entry_forecast") or {}
    first_allowed = result.get("first_allowed_final_entry") or {}
    gate_limits = result.get("gate_limits") or {}
    lines = [
        REPORT_SECTION_START,
        "## Final-entry gate replay",
        "",
    ]
    if first_allowed:
        lines.append(
            "- First allowed final entry: "
            f"record={first_allowed.get('record_index')} "
            f"dist={_fmt(first_allowed.get('distance_to_threshold_m'), 0)}m "
            f"lat={_fmt(first_allowed.get('lateral_deviation_m'), 1)}m "
            f"hdg={_fmt(first_allowed.get('heading_error_deg'), 1)}deg"
        )
    else:
        lines.append("- First allowed final entry: n/a")
    if closest:
        lines.append(
            "- Closest candidate: "
            f"record={closest.get('record_index')} "
            f"dist={_fmt(closest.get('distance_to_threshold_m'), 0)}m "
            f"lat={_fmt(closest.get('lateral_deviation_m'), 1)}m "
            f"hdg={_fmt(closest.get('heading_error_deg'), 1)}deg "
            f"failed={closest.get('failed_reasons', [])}"
        )
    if forecast:
        lines.append(
            "- Forecast at gate: "
            f"target_dist={_fmt(forecast.get('target_distance_m'), 0)}m "
            f"lat={_fmt(forecast.get('projected_lateral_abs_m'), 1)}m/"
            f"{_fmt(gate_limits.get('intercept_lateral_arm_m'), 0)}m "
            f"hdg={_fmt(forecast.get('projected_heading_abs_deg'), 1)}deg/"
            f"{_fmt(gate_limits.get('intercept_heading_arm_deg'), 1)}deg "
            f"pass_lat={forecast.get('projected_pass_lateral')} "
            f"pass_hdg={forecast.get('projected_pass_heading')}"
        )
    recommendations = result.get("recommendations") or []
    if recommendations:
        lines.extend(["", "### Replay recommendation"])
        for item in recommendations:
            lines.append(f"- {item}")
    lines.append(REPORT_SECTION_END)
    return "\n".join(lines) + "\n"


def write_final_entry_replay_report(run_dir: str | Path, result: dict[str, Any]) -> None:
    run_dir = Path(run_dir)
    section = render_final_entry_replay_markdown(result)
    (run_dir / "phase_gate_replay.md").write_text(section, encoding="utf-8")

    report_path = run_dir / "report.md"
    if not report_path.exists():
        return
    report = report_path.read_text(encoding="utf-8")
    pattern = re.compile(
        rf"\n?{re.escape(REPORT_SECTION_START)}.*?{re.escape(REPORT_SECTION_END)}\n?",
        re.DOTALL,
    )
    report = pattern.sub("\n", report).rstrip() + "\n\n" + section
    report_path.write_text(report, encoding="utf-8")


def replay_final_entry_gates(run_dir: str | Path, config: ControllerConfig) -> dict[str, Any]:
    run_dir = Path(run_dir)
    telemetry_path = run_dir / "telemetry.jsonl"
    records = [
        json.loads(line)
        for line in telemetry_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    first_allowed: GateSnapshot | None = None
    closest: GateSnapshot | None = None
    for index, record in enumerate(records):
        snapshot = _snapshot(index, record, config)
        if closest is None or snapshot.normalized_miss_score < closest.normalized_miss_score:
            closest = snapshot
        if first_allowed is None and not snapshot.failed_reasons:
            first_allowed = snapshot

    forecast = _forecast_final_entry(records, config)
    result = {
        "run_dir": str(run_dir),
        "records": len(records),
        "first_allowed_final_entry": first_allowed.to_dict() if first_allowed else None,
        "closest_final_entry_candidate": closest.to_dict() if closest else None,
        "final_record": _snapshot(len(records) - 1, records[-1], config).to_dict() if records else None,
        "final_entry_forecast": forecast.to_dict() if forecast else None,
        "recommendations": _recommendations(first_allowed, closest, forecast),
        "gate_limits": {
            "intercept_max_distance_m": config.intercept_max_distance_m,
            "intercept_lateral_arm_m": config.intercept_lateral_arm_m,
            "intercept_heading_arm_deg": config.intercept_heading_arm_deg,
            "intercept_localizer_arm_dots": config.intercept_localizer_arm_dots,
            "intercept_glideslope_arm_dots": config.intercept_glideslope_arm_dots,
        },
    }
    (run_dir / "phase_gate_replay.json").write_text(
        json.dumps(json_safe(result), ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    write_final_entry_replay_report(run_dir, result)
    return result
