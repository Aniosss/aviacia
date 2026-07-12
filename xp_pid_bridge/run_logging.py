from __future__ import annotations

import json
import math
import statistics
import time
from dataclasses import asdict
from pathlib import Path
from typing import Any

from .contracts import ApproachCommand, ApproachState, ReferenceState, ScenarioConfig, json_safe


APPROACH_ENTRY_PHASES = {
    "APPROACH",
    "GS_CAPTURE",
    "TRACK_TO_THRESHOLD",
    "LOCALIZER_TRACK",
    "GS_ARM",
    "GLIDESLOPE_TRACK",
    "THRESHOLD_HOLD",
}


def _rms(values: list[float]) -> float:
    finite = [value for value in values if math.isfinite(value)]
    if not finite:
        return math.nan
    return math.sqrt(sum(value * value for value in finite) / len(finite))


def _float_or_nan(value: Any) -> float:
    if value is None:
        return math.nan
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def _finite_values(values: list[float]) -> list[float]:
    return [value for value in values if math.isfinite(value)]


def _max_abs(values: list[float]) -> float:
    finite_abs = [abs(value) for value in values if math.isfinite(value)]
    return max(finite_abs or [math.nan])


def _mean_abs(values: list[float]) -> float:
    finite_abs = [abs(value) for value in values if math.isfinite(value)]
    if not finite_abs:
        return math.nan
    return statistics.fmean(finite_abs)


def _last_finite(values: list[float]) -> float:
    for value in reversed(values):
        if math.isfinite(value):
            return value
    return math.nan


def _ratio(values: list[float], predicate) -> float:
    finite = [value for value in values if math.isfinite(value)]
    if not finite:
        return math.nan
    return sum(1 for value in finite if predicate(value)) / len(finite)


def _combined_ratio(series: list[list[float]], predicate) -> float:
    rows = [
        values
        for values in zip(*series)
        if all(math.isfinite(value) for value in values)
    ]
    if not rows:
        return math.nan
    return sum(1 for values in rows if predicate(*values)) / len(rows)


def _reverse_deploy_ratio(raw: dict[str, Any]) -> float:
    jet_handle = _float_or_nan(raw.get("throttle_jet_rev_ratio_all"))
    deploy_values = [
        _float_or_nan(raw.get("thrust_reverser_deploy_ratio_0")),
        _float_or_nan(raw.get("thrust_reverser_deploy_ratio_1")),
    ]
    deployed = max([value for value in deploy_values if math.isfinite(value)] or [0.0])
    reverser_bit = _float_or_nan(raw.get("reverser_deployed"))
    if math.isfinite(reverser_bit) and reverser_bit > 0.5:
        deployed = max(deployed, 1.0)
    if math.isfinite(jet_handle) and jet_handle < 0.0:
        deployed = max(deployed, abs(jet_handle))
    return deployed


def _rate(current: float, previous: float, dt_s: float) -> float:
    if not (math.isfinite(current) and math.isfinite(previous) and dt_s > 0.0):
        return math.nan
    return (current - previous) / dt_s


def _rate_dt_s(current_time_s: float, previous_time_s: float, fallback_dt_s: float = math.nan) -> float:
    dt_s = current_time_s - previous_time_s
    if not math.isfinite(dt_s) or dt_s < 0.04:
        dt_s = fallback_dt_s
    if not math.isfinite(dt_s) or dt_s <= 0.0:
        return math.nan
    return max(0.04, min(dt_s, 1.5))


def _fmt(value: Any, precision: int = 2) -> str:
    numeric = _float_or_nan(value)
    if not math.isfinite(numeric):
        return "n/a"
    return f"{numeric:.{precision}f}"


def _nan_pass_le(value: Any, limit: float) -> bool:
    numeric = _float_or_nan(value)
    return not math.isfinite(numeric) or numeric <= limit


def _nan_pass_ge(value: Any, limit: float) -> bool:
    numeric = _float_or_nan(value)
    return not math.isfinite(numeric) or numeric >= limit


def _is_approach_entry_phase(phase: Any) -> bool:
    return str(phase or "").upper() in APPROACH_ENTRY_PHASES


class RunLogger:
    def __init__(self, root: str | Path, scenario: ScenarioConfig) -> None:
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.run_dir = Path(root) / f"{stamp}_{scenario.name}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.telemetry_path = self.run_dir / "telemetry.jsonl"
        self.commands_path = self.run_dir / "commands.jsonl"
        self.events_path = self.run_dir / "events.jsonl"
        self._telemetry = self.telemetry_path.open("a", encoding="utf-8")
        self._commands = self.commands_path.open("a", encoding="utf-8")
        self._events = self.events_path.open("a", encoding="utf-8")
        self._records = 0
        self._start = time.monotonic()
        self._metrics: dict[str, list[float]] = {
            "loc_dots": [],
            "gs_dots": [],
            "guidance_gs_dots": [],
            "geometric_gs_dots": [],
            "lateral_m": [],
            "heading_error_deg": [],
            "speed_error_mps": [],
            "speed_error_final_mps": [],
            "vertical_error_m": [],
            "vertical_speed_mps": [],
            "flight_path_angle_deg": [],
            "roll_deg": [],
            "roll_final_deg": [],
            "pitch_rate_deg_s": [],
            "roll_rate_deg_s": [],
            "pitch_rate_accel_deg_s2": [],
            "roll_rate_accel_deg_s2": [],
            "normal_accel_error_g": [],
            "normal_accel_rate_g_s": [],
            "pitch_cmd_tracking_error_deg": [],
            "roll_cmd_tracking_error_deg": [],
            "rate_dt_s": [],
            "pitch_cmd_rate_deg_s": [],
            "roll_cmd_rate_deg_s": [],
            "throttle_cmd_rate_per_s": [],
            "speedbrake_cmd_rate_per_s": [],
            "pitch_cmd_accel_deg_s2": [],
            "roll_cmd_accel_deg_s2": [],
            "throttle_cmd_accel_per_s2": [],
            "final_loc_dots": [],
            "final_lateral_m": [],
            "final_heading_error_deg": [],
            "final_vertical_error_m": [],
            "final_guidance_gs_dots": [],
            "final_geometric_gs_dots": [],
            "final_vertical_speed_mps": [],
            "final_flight_path_angle_deg": [],
            "final_pitch_cmd_tracking_error_deg": [],
            "final_roll_cmd_tracking_error_deg": [],
            "gs_track_loc_dots": [],
            "gs_track_lateral_m": [],
            "gs_track_heading_error_deg": [],
            "gs_track_guidance_gs_dots": [],
            "gs_track_speed_error_mps": [],
            "gs_track_localizer_loss": [],
            "gs_arm_guidance_gs_dots": [],
            "gs_arm_vertical_speed_mps": [],
            "gs_arm_pitch_cmd_deg": [],
            "gs_arm_target_vs_mps": [],
            "throttle_reverse_ratio": [],
            "engine_thrust_total_n": [],
            "engine_n1_min_percent": [],
            "phase_gate_failed_any": [],
        }
        self._saturation_count = 0
        self._warning_count = 0
        self._threshold_state: dict[str, Any] | None = None
        self._first_approach_state: dict[str, Any] | None = None
        self._phase_counts: dict[str, int] = {}
        self._phase_gate_fail_counts: dict[str, int] = {}
        self._last_state: ApproachState | None = None
        self._last_command: ApproachCommand | None = None
        self._last_pitch_cmd_rate_deg_s: float = math.nan
        self._last_roll_cmd_rate_deg_s: float = math.nan
        self._last_throttle_cmd_rate_per_s: float = math.nan
        manifest = {
            "scenario": json_safe(scenario.to_dict()),
            "created_unix_s": time.time(),
            "schema_version": 1,
            "files": ["telemetry.jsonl", "commands.jsonl", "events.jsonl", "metrics.json", "report.md"],
        }
        (self.run_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")

    def log_tick(
        self,
        state: ApproachState,
        reference: ReferenceState,
        command: ApproachCommand,
        pid: dict[str, Any],
        adapter_timing: dict[str, Any],
    ) -> None:
        diagnostics = pid.get("diagnostics", {})
        guidance_gs_dots = _float_or_nan(diagnostics.get("glideslope_error"))
        if not math.isfinite(guidance_gs_dots):
            guidance_gs_dots = state.glideslope_deviation_dots
        geometric_gs_dots = _float_or_nan(diagnostics.get("geometric_glideslope_error", guidance_gs_dots))
        if not math.isfinite(geometric_gs_dots):
            geometric_gs_dots = guidance_gs_dots
        speed_error_mps = reference.vapp_mps - state.indicated_airspeed_mps
        managed_speed_target_kt = _float_or_nan(diagnostics.get("managed_speed_target_kt"))
        phase_gate_failed = diagnostics.get("phase_gate_failed", [])
        if not isinstance(phase_gate_failed, list):
            phase_gate_failed = []
        pitch_cmd_tracking_error_deg = command.pitch_cmd_deg - state.pitch_deg
        roll_cmd_tracking_error_deg = command.roll_cmd_deg - state.roll_deg
        dt_s = math.nan
        if self._last_state is not None:
            dt_s = _rate_dt_s(state.sim_time_s, self._last_state.sim_time_s)
        pitch_cmd_rate_deg_s = _rate(
            command.pitch_cmd_deg,
            self._last_command.pitch_cmd_deg if self._last_command else math.nan,
            dt_s,
        )
        roll_cmd_rate_deg_s = _rate(
            command.roll_cmd_deg,
            self._last_command.roll_cmd_deg if self._last_command else math.nan,
            dt_s,
        )
        throttle_cmd_rate_per_s = _rate(
            command.throttle_norm,
            self._last_command.throttle_norm if self._last_command else math.nan,
            dt_s,
        )
        speedbrake_cmd_rate_per_s = _rate(
            command.speedbrake_ratio,
            self._last_command.speedbrake_ratio if self._last_command else math.nan,
            dt_s,
        )
        pitch_rate_accel_deg_s2 = _rate(state.q_deg_s, self._last_state.q_deg_s if self._last_state else math.nan, dt_s)
        roll_rate_accel_deg_s2 = _rate(state.p_deg_s, self._last_state.p_deg_s if self._last_state else math.nan, dt_s)
        normal_accel_rate_g_s = _rate(
            state.normal_accel_g,
            self._last_state.normal_accel_g if self._last_state else math.nan,
            dt_s,
        )
        pitch_cmd_accel_deg_s2 = _rate(pitch_cmd_rate_deg_s, self._last_pitch_cmd_rate_deg_s, dt_s)
        roll_cmd_accel_deg_s2 = _rate(roll_cmd_rate_deg_s, self._last_roll_cmd_rate_deg_s, dt_s)
        throttle_cmd_accel_per_s2 = _rate(throttle_cmd_rate_per_s, self._last_throttle_cmd_rate_per_s, dt_s)
        final_segment = state.distance_to_threshold_m <= 6500.0
        flight_path_angle_deg = math.degrees(
            math.atan2(state.vertical_speed_mps, max(abs(state.ground_speed_mps), 1.0))
        )
        throttle_reverse_ratio = _reverse_deploy_ratio(state.raw)
        throttle_jet_rev_handle = _float_or_nan(state.raw.get("throttle_jet_rev_ratio_all"))
        engine_thrust_total_n = _float_or_nan(state.raw.get("engine_thrust_n"))
        left_thrust_n = _float_or_nan(state.raw.get("engine_thrust_n_0"))
        right_thrust_n = _float_or_nan(state.raw.get("engine_thrust_n_1"))
        if math.isfinite(left_thrust_n) or math.isfinite(right_thrust_n):
            engine_thrust_total_n = (
                left_thrust_n if math.isfinite(left_thrust_n) else 0.0
            ) + (right_thrust_n if math.isfinite(right_thrust_n) else 0.0)
        n1_values = [
            _float_or_nan(state.raw.get("engine_n1_percent_0")),
            _float_or_nan(state.raw.get("engine_n1_percent_1")),
        ]
        n1_values = [value for value in n1_values if math.isfinite(value)]
        engine_n1_min_percent = min(n1_values) if n1_values else math.nan
        self._phase_counts[reference.phase] = self._phase_counts.get(reference.phase, 0) + 1
        if self._first_approach_state is None and _is_approach_entry_phase(reference.phase):
            self._first_approach_state = {
                "record_index": self._records,
                "phase": reference.phase,
                "sim_time_s": state.sim_time_s,
                "distance_to_threshold_m": state.distance_to_threshold_m,
                "lateral_deviation_m": state.lateral_deviation_m,
                "heading_error_deg": state.heading_error_deg,
                "localizer_deviation_dots": state.localizer_deviation_dots,
                "glideslope_deviation_dots": state.glideslope_deviation_dots,
                "guidance_glideslope_deviation_dots": guidance_gs_dots,
                "geometric_glideslope_deviation_dots": geometric_gs_dots,
                "indicated_airspeed_kt": state.indicated_airspeed_mps / 0.514444,
                "vapp_kt": state.vapp_kt,
                "managed_speed_target_kt": managed_speed_target_kt,
                "target_heading_error_deg": _float_or_nan(diagnostics.get("target_heading_error_deg")),
                "lateral_target_heading_deg": _float_or_nan(diagnostics.get("lateral_target_heading_deg")),
                "localizer_captured": diagnostics.get("localizer_captured"),
                "glideslope_ready": diagnostics.get("glideslope_ready"),
                "altitude_error_m": _float_or_nan(diagnostics.get("altitude_error_m")),
            }
        telemetry = {
            "t": time.time(),
            "state": asdict(state),
            "reference": asdict(reference),
            "pid": pid,
            "command": asdict(command),
            "adapter_timing": adapter_timing,
            "metrics_partial": {
                "speed_error_mps": speed_error_mps,
                "speed_error_kt": speed_error_mps / 0.514444,
                "abs_lateral_m": abs(state.lateral_deviation_m),
                "abs_gs_dots": abs(state.glideslope_deviation_dots),
                "abs_guidance_gs_dots": abs(guidance_gs_dots),
                "abs_geometric_gs_dots": abs(geometric_gs_dots),
                "abs_bank_deg": abs(state.roll_deg),
                "abs_roll_rate_deg_s": abs(state.p_deg_s),
                "abs_pitch_rate_deg_s": abs(state.q_deg_s),
                "normal_accel_error_g": state.normal_accel_g - 1.0,
                "normal_accel_rate_g_s": normal_accel_rate_g_s,
                "pitch_cmd_tracking_error_deg": pitch_cmd_tracking_error_deg,
                "roll_cmd_tracking_error_deg": roll_cmd_tracking_error_deg,
                "rate_dt_s": dt_s,
                "pitch_cmd_rate_deg_s": pitch_cmd_rate_deg_s,
                "roll_cmd_rate_deg_s": roll_cmd_rate_deg_s,
                "throttle_cmd_rate_per_s": throttle_cmd_rate_per_s,
                "speedbrake_cmd_rate_per_s": speedbrake_cmd_rate_per_s,
                "pitch_rate_accel_deg_s2": pitch_rate_accel_deg_s2,
                "roll_rate_accel_deg_s2": roll_rate_accel_deg_s2,
                "pitch_cmd_accel_deg_s2": pitch_cmd_accel_deg_s2,
                "roll_cmd_accel_deg_s2": roll_cmd_accel_deg_s2,
                "throttle_cmd_accel_per_s2": throttle_cmd_accel_per_s2,
                "vertical_error_m": reference.vertical_error_m,
                "flight_path_angle_deg": flight_path_angle_deg,
                "flight_path_angle_error_deg": flight_path_angle_deg + 3.0,
                "abs_vertical_error_m": abs(reference.vertical_error_m),
                "below_glidepath_gt_5m": reference.vertical_error_m > 5.0,
                "above_glidepath_gt_5m": reference.vertical_error_m < -5.0,
                "final_segment": final_segment,
                "glideslope_track_segment": reference.phase == "GLIDESLOPE_TRACK",
                "final_speed_within_vapp_10kt": abs(speed_error_mps / 0.514444) <= 10.0,
                "final_lateral_within_30m": abs(state.lateral_deviation_m) <= 30.0,
                "final_heading_within_3deg": abs(state.heading_error_deg) <= 3.0,
                "final_guidance_gs_within_0_5dot": abs(guidance_gs_dots) <= 0.5,
                "throttle_reverse_ratio": throttle_reverse_ratio,
                "throttle_jet_rev_handle": throttle_jet_rev_handle,
                "engine_thrust_total_n": engine_thrust_total_n,
                "engine_n1_min_percent": engine_n1_min_percent,
            },
        }
        command_record = {
            "t": time.time(),
            "phase": reference.phase,
            "command": asdict(command),
            "fault_flags": state.fault_flags,
        }
        self._telemetry.write(json.dumps(json_safe(telemetry), ensure_ascii=False) + "\n")
        self._commands.write(json.dumps(json_safe(command_record), ensure_ascii=False) + "\n")
        self._records += 1
        self._metrics["loc_dots"].append(state.localizer_deviation_dots)
        self._metrics["gs_dots"].append(state.glideslope_deviation_dots)
        self._metrics["throttle_reverse_ratio"].append(throttle_reverse_ratio)
        self._metrics["engine_thrust_total_n"].append(engine_thrust_total_n)
        self._metrics["engine_n1_min_percent"].append(engine_n1_min_percent)
        self._metrics["guidance_gs_dots"].append(guidance_gs_dots)
        self._metrics["geometric_gs_dots"].append(geometric_gs_dots)
        self._metrics["lateral_m"].append(state.lateral_deviation_m)
        self._metrics["heading_error_deg"].append(state.heading_error_deg)
        self._metrics["speed_error_mps"].append(speed_error_mps)
        self._metrics["vertical_error_m"].append(reference.vertical_error_m)
        self._metrics["vertical_speed_mps"].append(state.vertical_speed_mps)
        self._metrics["flight_path_angle_deg"].append(flight_path_angle_deg)
        self._metrics["roll_deg"].append(state.roll_deg)
        self._metrics["pitch_rate_deg_s"].append(state.q_deg_s)
        self._metrics["roll_rate_deg_s"].append(state.p_deg_s)
        self._metrics["pitch_rate_accel_deg_s2"].append(pitch_rate_accel_deg_s2)
        self._metrics["roll_rate_accel_deg_s2"].append(roll_rate_accel_deg_s2)
        self._metrics["normal_accel_error_g"].append(state.normal_accel_g - 1.0)
        self._metrics["normal_accel_rate_g_s"].append(normal_accel_rate_g_s)
        self._metrics["pitch_cmd_tracking_error_deg"].append(pitch_cmd_tracking_error_deg)
        self._metrics["roll_cmd_tracking_error_deg"].append(roll_cmd_tracking_error_deg)
        self._metrics["phase_gate_failed_any"].append(1.0 if phase_gate_failed else 0.0)
        self._metrics["rate_dt_s"].append(dt_s)
        self._metrics["pitch_cmd_rate_deg_s"].append(pitch_cmd_rate_deg_s)
        self._metrics["roll_cmd_rate_deg_s"].append(roll_cmd_rate_deg_s)
        self._metrics["throttle_cmd_rate_per_s"].append(throttle_cmd_rate_per_s)
        self._metrics["speedbrake_cmd_rate_per_s"].append(speedbrake_cmd_rate_per_s)
        self._metrics["pitch_cmd_accel_deg_s2"].append(pitch_cmd_accel_deg_s2)
        self._metrics["roll_cmd_accel_deg_s2"].append(roll_cmd_accel_deg_s2)
        self._metrics["throttle_cmd_accel_per_s2"].append(throttle_cmd_accel_per_s2)
        if final_segment:
            self._metrics["speed_error_final_mps"].append(speed_error_mps)
            self._metrics["roll_final_deg"].append(state.roll_deg)
            self._metrics["final_loc_dots"].append(state.localizer_deviation_dots)
            self._metrics["final_lateral_m"].append(state.lateral_deviation_m)
            self._metrics["final_heading_error_deg"].append(state.heading_error_deg)
            self._metrics["final_vertical_error_m"].append(reference.vertical_error_m)
            self._metrics["final_guidance_gs_dots"].append(guidance_gs_dots)
            self._metrics["final_geometric_gs_dots"].append(geometric_gs_dots)
            self._metrics["final_vertical_speed_mps"].append(state.vertical_speed_mps)
            self._metrics["final_flight_path_angle_deg"].append(flight_path_angle_deg)
            self._metrics["final_pitch_cmd_tracking_error_deg"].append(pitch_cmd_tracking_error_deg)
            self._metrics["final_roll_cmd_tracking_error_deg"].append(roll_cmd_tracking_error_deg)
        if reference.phase == "GLIDESLOPE_TRACK":
            self._metrics["gs_track_loc_dots"].append(state.localizer_deviation_dots)
            self._metrics["gs_track_lateral_m"].append(state.lateral_deviation_m)
            self._metrics["gs_track_heading_error_deg"].append(state.heading_error_deg)
            self._metrics["gs_track_guidance_gs_dots"].append(guidance_gs_dots)
            self._metrics["gs_track_speed_error_mps"].append(speed_error_mps)
            localizer_lost = (
                abs(state.localizer_deviation_dots) > 0.5
                or abs(state.lateral_deviation_m) > 180.0
                or abs(state.heading_error_deg) > 9.0
            )
            self._metrics["gs_track_localizer_loss"].append(1.0 if localizer_lost else 0.0)
        if reference.phase == "GS_ARM":
            self._metrics["gs_arm_guidance_gs_dots"].append(guidance_gs_dots)
            self._metrics["gs_arm_vertical_speed_mps"].append(state.vertical_speed_mps)
            self._metrics["gs_arm_pitch_cmd_deg"].append(command.pitch_cmd_deg)
            self._metrics["gs_arm_target_vs_mps"].append(_float_or_nan(diagnostics.get("v3_target_vs_mps")))
        for reason in phase_gate_failed:
            self._phase_gate_fail_counts[str(reason)] = self._phase_gate_fail_counts.get(str(reason), 0) + 1
        if command.saturated():
            self._saturation_count += 1
        if state.stall_warning or state.overspeed_warning or reference.abort_reason:
            self._warning_count += 1
            self.log_event("warning", {"abort_reason": reference.abort_reason, "state": asdict(state)})
        if state.distance_to_threshold_m <= 100.0 and self._threshold_state is None:
            self._threshold_state = asdict(state)
            self._threshold_state["guidance_glideslope_deviation_dots"] = guidance_gs_dots
            self._threshold_state["geometric_glideslope_deviation_dots"] = geometric_gs_dots
        self._last_state = state
        self._last_command = command
        self._last_pitch_cmd_rate_deg_s = pitch_cmd_rate_deg_s
        self._last_roll_cmd_rate_deg_s = roll_cmd_rate_deg_s
        self._last_throttle_cmd_rate_per_s = throttle_cmd_rate_per_s

    def log_event(self, event_type: str, payload: dict[str, Any]) -> None:
        self._events.write(
            json.dumps(json_safe({"t": time.time(), "type": event_type, "payload": payload}), ensure_ascii=False) + "\n"
        )

    def close(self) -> dict[str, Any]:
        for handle in (self._telemetry, self._commands, self._events):
            handle.flush()
            handle.close()
        metrics = compute_metrics_from_records(
            self._metrics,
            self._records,
            self._saturation_count,
            self._warning_count,
            time.monotonic() - self._start,
            self._threshold_state,
            self._phase_counts,
            self._first_approach_state,
            self._phase_gate_fail_counts,
        )
        (self.run_dir / "metrics.json").write_text(json.dumps(json_safe(metrics), indent=2), encoding="utf-8")
        (self.run_dir / "report.md").write_text(render_report(metrics), encoding="utf-8")
        return metrics


def compute_metrics_from_records(
    metrics: dict[str, list[float]],
    records: int,
    saturation_count: int,
    warning_count: int,
    elapsed_s: float,
    threshold_state: dict[str, Any] | None,
    phase_counts: dict[str, int] | None = None,
    first_approach_state: dict[str, Any] | None = None,
    phase_gate_fail_counts: dict[str, int] | None = None,
) -> dict[str, Any]:
    lateral_abs = [abs(value) for value in metrics["lateral_m"] if math.isfinite(value)]
    speed_abs = [abs(value) for value in metrics["speed_error_mps"] if math.isfinite(value)]
    final_speed_abs = [abs(value) for value in metrics.get("speed_error_final_mps", []) if math.isfinite(value)]
    threshold_raw_gs = _float_or_nan((threshold_state or {}).get("glideslope_deviation_dots"))
    threshold_guidance_gs = _float_or_nan((threshold_state or {}).get("guidance_glideslope_deviation_dots"))
    threshold_accept_gs = threshold_guidance_gs
    if not math.isfinite(threshold_accept_gs):
        threshold_accept_gs = threshold_raw_gs
    final_guidance_gs = metrics.get("final_guidance_gs_dots", [])
    final_geometric_gs = metrics.get("final_geometric_gs_dots", [])
    final_loc = metrics.get("final_loc_dots", [])
    final_lateral = metrics.get("final_lateral_m", [])
    final_heading = metrics.get("final_heading_error_deg", [])
    vertical_error = metrics.get("vertical_error_m", [])
    final_vertical_error = metrics.get("final_vertical_error_m", [])
    final_vertical_speed = metrics.get("final_vertical_speed_mps", [])
    final_fpa = metrics.get("final_flight_path_angle_deg", [])
    final_fpa_error = [value + 3.0 if math.isfinite(value) else math.nan for value in final_fpa]
    final_pitch_tracking = metrics.get("final_pitch_cmd_tracking_error_deg", [])
    final_roll_tracking = metrics.get("final_roll_cmd_tracking_error_deg", [])
    gs_track_loc = metrics.get("gs_track_loc_dots", [])
    gs_track_lateral = metrics.get("gs_track_lateral_m", [])
    gs_track_heading = metrics.get("gs_track_heading_error_deg", [])
    gs_track_guidance_gs = metrics.get("gs_track_guidance_gs_dots", [])
    gs_track_speed = metrics.get("gs_track_speed_error_mps", [])
    gs_track_localizer_loss = metrics.get("gs_track_localizer_loss", [])
    gs_arm_guidance_gs = metrics.get("gs_arm_guidance_gs_dots", [])
    gs_arm_vertical_speed = metrics.get("gs_arm_vertical_speed_mps", [])
    gs_arm_pitch_cmd = metrics.get("gs_arm_pitch_cmd_deg", [])
    gs_arm_target_vs = metrics.get("gs_arm_target_vs_mps", [])
    throttle_reverse = metrics.get("throttle_reverse_ratio", [])
    engine_thrust_total = metrics.get("engine_thrust_total_n", [])
    engine_n1_min = metrics.get("engine_n1_min_percent", [])
    phase_gate_fail_counts = phase_gate_fail_counts or {}
    phase_gate_fail_ratios = {
        reason: count / records if records else math.nan
        for reason, count in sorted(phase_gate_fail_counts.items())
    }
    phase_gate_blocked_records = sum(
        1 for value in metrics.get("phase_gate_failed_any", []) if math.isfinite(value) and value > 0.0
    )
    speed_error_max_abs_kt = max(speed_abs or [math.nan]) / 0.514444
    final_speed_error_max_abs_kt = max(final_speed_abs or [math.nan]) / 0.514444
    approach_entry_distance = _float_or_nan((first_approach_state or {}).get("distance_to_threshold_m"))
    approach_entry_lateral = _float_or_nan((first_approach_state or {}).get("lateral_deviation_m"))
    approach_entry_heading = _float_or_nan((first_approach_state or {}).get("heading_error_deg"))
    approach_entry_gs = _float_or_nan((first_approach_state or {}).get("guidance_glideslope_deviation_dots"))
    if not math.isfinite(approach_entry_gs):
        approach_entry_gs = _float_or_nan((first_approach_state or {}).get("glideslope_deviation_dots"))
    comfort = {
        "max_bank_deg": _max_abs(metrics.get("roll_deg", [])),
        "final_max_bank_deg": _max_abs(metrics.get("roll_final_deg", [])),
        "max_roll_rate_deg_s": _max_abs(metrics.get("roll_rate_deg_s", [])),
        "max_pitch_rate_deg_s": _max_abs(metrics.get("pitch_rate_deg_s", [])),
        "max_roll_accel_deg_s2": _max_abs(metrics.get("roll_rate_accel_deg_s2", [])),
        "max_pitch_accel_deg_s2": _max_abs(metrics.get("pitch_rate_accel_deg_s2", [])),
        "normal_accel_error_rms_g": _rms(metrics.get("normal_accel_error_g", [])),
        "normal_accel_error_max_abs_g": _max_abs(metrics.get("normal_accel_error_g", [])),
        "normal_accel_rate_max_abs_g_s": _max_abs(metrics.get("normal_accel_rate_g_s", [])),
        "roll_command_rate_max_abs_deg_s": _max_abs(metrics.get("roll_cmd_rate_deg_s", [])),
        "pitch_command_rate_max_abs_deg_s": _max_abs(metrics.get("pitch_cmd_rate_deg_s", [])),
        "pitch_command_rate_mean_abs_deg_s": _mean_abs(metrics.get("pitch_cmd_rate_deg_s", [])),
        "throttle_command_rate_max_abs_per_s": _max_abs(metrics.get("throttle_cmd_rate_per_s", [])),
        "throttle_command_rate_mean_abs_per_s": _mean_abs(metrics.get("throttle_cmd_rate_per_s", [])),
        "speedbrake_command_rate_max_abs_per_s": _max_abs(metrics.get("speedbrake_cmd_rate_per_s", [])),
        "speedbrake_command_rate_mean_abs_per_s": _mean_abs(metrics.get("speedbrake_cmd_rate_per_s", [])),
        "roll_command_accel_max_abs_deg_s2": _max_abs(metrics.get("roll_cmd_accel_deg_s2", [])),
        "pitch_command_accel_max_abs_deg_s2": _max_abs(metrics.get("pitch_cmd_accel_deg_s2", [])),
        "throttle_command_accel_max_abs_per_s2": _max_abs(metrics.get("throttle_cmd_accel_per_s2", [])),
    }
    approach_quality = {
        "final_sample_count": len(_finite_values(final_lateral)),
        "final_speed_within_vapp_10kt_ratio": _ratio(
            metrics.get("speed_error_final_mps", []), lambda value: abs(value / 0.514444) <= 10.0
        ),
        "final_guidance_gs_within_0_5dot_ratio": _ratio(final_guidance_gs, lambda value: abs(value) <= 0.5),
        "final_guidance_gs_within_0_35dot_ratio": _ratio(final_guidance_gs, lambda value: abs(value) <= 0.35),
        "final_loc_within_0_5dot_ratio": _ratio(final_loc, lambda value: abs(value) <= 0.5),
        "final_lateral_within_30m_ratio": _ratio(final_lateral, lambda value: abs(value) <= 30.0),
        "final_heading_within_3deg_ratio": _ratio(final_heading, lambda value: abs(value) <= 3.0),
        "final_vertical_speed_reasonable_ratio": _ratio(final_vertical_speed, lambda value: -6.0 <= value <= -1.0),
        "final_fpa_within_1deg_ratio": _ratio(final_fpa_error, lambda value: abs(value) <= 1.0),
        "final_vertical_error_within_20m_ratio": _ratio(final_vertical_error, lambda value: abs(value) <= 20.0),
        "final_below_glidepath_gt_5m_ratio": _ratio(final_vertical_error, lambda value: value > 5.0),
        "final_above_glidepath_gt_5m_ratio": _ratio(final_vertical_error, lambda value: value < -5.0),
        "final_fully_stable_ratio": _combined_ratio(
            [
                metrics.get("speed_error_final_mps", []),
                final_guidance_gs,
                final_lateral,
                final_heading,
                final_vertical_speed,
                final_fpa_error,
                final_vertical_error,
            ],
            lambda speed, gs, lateral, heading, vs, fpa_error, vertical: (
                abs(speed / 0.514444) <= 10.0
                and abs(gs) <= 0.5
                and abs(lateral) <= 30.0
                and abs(heading) <= 3.0
                and -6.0 <= vs <= -1.0
                and abs(fpa_error) <= 1.0
                and abs(vertical) <= 20.0
            ),
        ),
    }
    glideslope_track_quality = {
        "sample_count": len(_finite_values(gs_track_loc)),
        "localizer_held_ratio": _ratio(gs_track_localizer_loss, lambda value: value <= 0.0),
        "localizer_loss_ratio": _ratio(gs_track_localizer_loss, lambda value: value > 0.0),
        "loc_within_0_5dot_ratio": _ratio(gs_track_loc, lambda value: abs(value) <= 0.5),
        "lateral_within_180m_ratio": _ratio(gs_track_lateral, lambda value: abs(value) <= 180.0),
        "heading_within_9deg_ratio": _ratio(gs_track_heading, lambda value: abs(value) <= 9.0),
        "gs_within_0_5dot_ratio": _ratio(gs_track_guidance_gs, lambda value: abs(value) <= 0.5),
        "speed_within_vapp_10kt_ratio": _ratio(gs_track_speed, lambda value: abs(value / 0.514444) <= 10.0),
        "loc_rms_dots": _rms(gs_track_loc),
        "lateral_rms_m": _rms(gs_track_lateral),
        "heading_error_rms_deg": _rms(gs_track_heading),
        "guidance_gs_rms_dots": _rms(gs_track_guidance_gs),
    }
    gs_arm_quality = {
        "sample_count": len(_finite_values(gs_arm_guidance_gs)),
        "guidance_gs_rms_dots": _rms(gs_arm_guidance_gs),
        "guidance_gs_max_abs_dots": _max_abs(gs_arm_guidance_gs),
        "guidance_gs_last_dots": _last_finite(gs_arm_guidance_gs),
        "below_glidepath_ratio": _ratio(gs_arm_guidance_gs, lambda value: value > 0.0),
        "within_capture_band_0_8dot_ratio": _ratio(gs_arm_guidance_gs, lambda value: abs(value) <= 0.8),
        "vertical_speed_mean_mps": (
            statistics.fmean(_finite_values(gs_arm_vertical_speed))
            if _finite_values(gs_arm_vertical_speed)
            else math.nan
        ),
        "target_vs_mean_mps": (
            statistics.fmean(_finite_values(gs_arm_target_vs)) if _finite_values(gs_arm_target_vs) else math.nan
        ),
        "hold_vs_nonnegative_ratio": _ratio(gs_arm_target_vs, lambda value: value >= -0.05),
        "pitch_cmd_max_abs_deg": _max_abs(gs_arm_pitch_cmd),
    }
    command_tracking = {
        "pitch_tracking_error_rms_deg": _rms(metrics.get("pitch_cmd_tracking_error_deg", [])),
        "pitch_tracking_error_max_abs_deg": _max_abs(metrics.get("pitch_cmd_tracking_error_deg", [])),
        "roll_tracking_error_rms_deg": _rms(metrics.get("roll_cmd_tracking_error_deg", [])),
        "roll_tracking_error_max_abs_deg": _max_abs(metrics.get("roll_cmd_tracking_error_deg", [])),
        "final_pitch_tracking_error_rms_deg": _rms(final_pitch_tracking),
        "final_pitch_tracking_error_max_abs_deg": _max_abs(final_pitch_tracking),
        "final_roll_tracking_error_rms_deg": _rms(final_roll_tracking),
        "final_roll_tracking_error_max_abs_deg": _max_abs(final_roll_tracking),
    }
    rate_dt_values = _finite_values(metrics.get("rate_dt_s", []))
    timing_quality = {
        "rate_dt_sample_count": len(rate_dt_values),
        "rate_dt_min_s": min(rate_dt_values or [math.nan]),
        "rate_dt_mean_s": statistics.fmean(rate_dt_values) if rate_dt_values else math.nan,
        "rate_dt_max_s": max(rate_dt_values or [math.nan]),
    }
    engine_thrust_values = _finite_values(engine_thrust_total)
    engine_n1_values = _finite_values(engine_n1_min)
    energy_quality = {
        "reverse_ratio_max": _max_abs(throttle_reverse),
        "reverse_closed_ratio": _ratio(throttle_reverse, lambda value: abs(value) <= 0.01),
        "engine_thrust_mean_n": statistics.fmean(engine_thrust_values) if engine_thrust_values else math.nan,
        "engine_thrust_min_n": min(engine_thrust_values or [math.nan]),
        "negative_thrust_ratio": _ratio(engine_thrust_total, lambda value: value < -100.0),
        "positive_thrust_ratio": _ratio(engine_thrust_total, lambda value: value > 100.0),
        "engine_n1_min_percent": min(engine_n1_values or [math.nan]),
        "engine_n1_mean_percent": statistics.fmean(engine_n1_values) if engine_n1_values else math.nan,
    }
    gates = {
        "threshold_crossed": bool(threshold_state),
        "lateral_at_threshold_le_10m": bool(
            threshold_state and abs(float(threshold_state.get("lateral_deviation_m", math.inf))) <= 10.0
        ),
        "heading_at_threshold_le_3deg": bool(
            threshold_state and abs(float(threshold_state.get("heading_error_deg", math.inf))) <= 3.0
        ),
        "glideslope_at_threshold_le_0_5dot": bool(threshold_state and abs(threshold_accept_gs) <= 0.5),
        "final_guidance_gs_rms_le_0_35dot": bool(_rms(final_guidance_gs) <= 0.35),
        "final_guidance_gs_in_0_5dot_95pct": bool(
            approach_quality["final_guidance_gs_within_0_5dot_ratio"] >= 0.95
        ),
        "final_lateral_rms_le_30m": bool(_rms(final_lateral) <= 30.0),
        "final_lateral_in_30m_95pct": bool(approach_quality["final_lateral_within_30m_ratio"] >= 0.95),
        "final_heading_rms_le_3deg": bool(_rms(final_heading) <= 3.0),
        "final_heading_in_3deg_95pct": bool(approach_quality["final_heading_within_3deg_ratio"] >= 0.95),
        "final_vertical_speed_reasonable_95pct": bool(
            approach_quality["final_vertical_speed_reasonable_ratio"] >= 0.95
        ),
        "final_fpa_within_1deg_95pct": bool(approach_quality["final_fpa_within_1deg_ratio"] >= 0.95),
        "final_vertical_error_rms_le_20m": bool(_rms(final_vertical_error) <= 20.0),
        "final_vertical_error_in_20m_95pct": bool(
            approach_quality["final_vertical_error_within_20m_ratio"] >= 0.95
        ),
        "entered_approach_phase": bool(first_approach_state),
        "approach_entry_lateral_le_200m": bool(first_approach_state and abs(approach_entry_lateral) <= 200.0),
        "approach_entry_heading_le_10deg": bool(first_approach_state and abs(approach_entry_heading) <= 10.0),
        "approach_entry_gs_le_1dot": bool(first_approach_state and abs(approach_entry_gs) <= 1.0),
        "approach_entry_distance_4_15km": bool(
            first_approach_state and math.isfinite(approach_entry_distance) and 4000.0 <= approach_entry_distance <= 15000.0
        ),
        "speed_within_vapp_plus_minus_10kt": bool(final_speed_error_max_abs_kt <= 10.0),
        "speed_within_vapp_plus_minus_10kt_95pct": bool(
            approach_quality["final_speed_within_vapp_10kt_ratio"] >= 0.95
        ),
        "bank_le_15deg": bool(comfort["max_bank_deg"] <= 15.0),
        "final_bank_le_8deg": bool(comfort["final_max_bank_deg"] <= 8.0),
        "roll_rate_le_5deg_s": bool(comfort["max_roll_rate_deg_s"] <= 5.0),
        "pitch_rate_le_3deg_s": bool(comfort["max_pitch_rate_deg_s"] <= 3.0),
        "roll_accel_le_8deg_s2": _nan_pass_le(comfort["max_roll_accel_deg_s2"], 8.0),
        "pitch_accel_le_6deg_s2": _nan_pass_le(comfort["max_pitch_accel_deg_s2"], 6.0),
        "roll_command_rate_le_5deg_s": bool(comfort["roll_command_rate_max_abs_deg_s"] <= 5.0),
        "pitch_command_rate_le_3deg_s": bool(comfort["pitch_command_rate_max_abs_deg_s"] <= 3.0),
        "roll_command_accel_le_10deg_s2": _nan_pass_le(comfort["roll_command_accel_max_abs_deg_s2"], 10.0),
        "pitch_command_accel_le_8deg_s2": _nan_pass_le(comfort["pitch_command_accel_max_abs_deg_s2"], 8.0),
        "normal_accel_rate_le_0_08g_s": _nan_pass_le(comfort["normal_accel_rate_max_abs_g_s"], 0.08),
        "pitch_tracking_rms_le_3deg": bool(command_tracking["pitch_tracking_error_rms_deg"] <= 3.0),
        "roll_tracking_rms_le_5deg": bool(command_tracking["roll_tracking_error_rms_deg"] <= 5.0),
        "normal_accel_rms_le_0_05g": bool(comfort["normal_accel_error_rms_g"] <= 0.05),
        "reverse_closed_99pct": _nan_pass_ge(energy_quality["reverse_closed_ratio"], 0.99),
        "negative_thrust_le_1pct": _nan_pass_le(energy_quality["negative_thrust_ratio"], 0.01),
        "engine_n1_min_ge_20pct": _nan_pass_ge(energy_quality["engine_n1_min_percent"], 20.0),
        "final_fully_stable_95pct": bool(approach_quality["final_fully_stable_ratio"] >= 0.95),
        "gs_track_localizer_loss_le_5pct": bool(
            glideslope_track_quality["localizer_held_ratio"] >= 0.95
        ),
        "gs_track_gs_in_0_5dot_95pct": bool(glideslope_track_quality["gs_within_0_5dot_ratio"] >= 0.95),
        "gs_track_speed_in_vapp_10kt_95pct": bool(
            glideslope_track_quality["speed_within_vapp_10kt_ratio"] >= 0.95
        ),
        "no_stall_or_overspeed": warning_count == 0,
        "low_saturation": bool((saturation_count / records if records else math.inf) <= 0.10),
    }
    accepted_v1 = bool(
        gates["threshold_crossed"]
        and gates["lateral_at_threshold_le_10m"]
        and gates["heading_at_threshold_le_3deg"]
        and gates["glideslope_at_threshold_le_0_5dot"]
        and gates["no_stall_or_overspeed"]
    )
    passenger_comfort_pass = bool(
        gates["speed_within_vapp_plus_minus_10kt"]
        and gates["speed_within_vapp_plus_minus_10kt_95pct"]
        and gates["bank_le_15deg"]
        and gates["final_bank_le_8deg"]
        and gates["roll_rate_le_5deg_s"]
        and gates["pitch_rate_le_3deg_s"]
        and gates["roll_accel_le_8deg_s2"]
        and gates["pitch_accel_le_6deg_s2"]
        and gates["roll_command_rate_le_5deg_s"]
        and gates["pitch_command_rate_le_3deg_s"]
        and gates["roll_command_accel_le_10deg_s2"]
        and gates["pitch_command_accel_le_8deg_s2"]
        and gates["pitch_tracking_rms_le_3deg"]
        and gates["roll_tracking_rms_le_5deg"]
        and gates["normal_accel_rms_le_0_05g"]
        and gates["normal_accel_rate_le_0_08g_s"]
        and gates["reverse_closed_99pct"]
        and gates["negative_thrust_le_1pct"]
        and gates["engine_n1_min_ge_20pct"]
        and gates["low_saturation"]
    )
    approach_quality_pass = bool(
        gates["final_guidance_gs_rms_le_0_35dot"]
        and gates["final_guidance_gs_in_0_5dot_95pct"]
        and gates["final_vertical_error_rms_le_20m"]
        and gates["final_vertical_error_in_20m_95pct"]
        and gates["final_lateral_rms_le_30m"]
        and gates["final_lateral_in_30m_95pct"]
        and gates["final_heading_rms_le_3deg"]
        and gates["final_heading_in_3deg_95pct"]
        and gates["final_vertical_speed_reasonable_95pct"]
        and gates["final_fpa_within_1deg_95pct"]
        and gates["final_fully_stable_95pct"]
    )
    threshold_radio_altitude_m = _float_or_nan((threshold_state or {}).get("radio_altitude_m"))
    threshold_crossing_height_ft = threshold_radio_altitude_m / 0.3048 if math.isfinite(threshold_radio_altitude_m) else math.nan
    return {
        "records": records,
        "elapsed_s": elapsed_s,
        "loc_rms_dots": _rms(metrics["loc_dots"]),
        "loc_max_abs_dots": max([abs(v) for v in metrics["loc_dots"] if math.isfinite(v)] or [math.nan]),
        "gs_rms_dots": _rms(metrics["gs_dots"]),
        "gs_max_abs_dots": max([abs(v) for v in metrics["gs_dots"] if math.isfinite(v)] or [math.nan]),
        "guidance_gs_rms_dots": _rms(metrics.get("guidance_gs_dots", [])),
        "guidance_gs_max_abs_dots": max(
            [abs(v) for v in metrics.get("guidance_gs_dots", []) if math.isfinite(v)] or [math.nan]
        ),
        "geometric_gs_rms_dots": _rms(metrics.get("geometric_gs_dots", [])),
        "geometric_gs_max_abs_dots": max(
            [abs(v) for v in metrics.get("geometric_gs_dots", []) if math.isfinite(v)] or [math.nan]
        ),
        "lateral_rms_m": _rms(metrics["lateral_m"]),
        "lateral_max_abs_m": max(lateral_abs or [math.nan]),
        "heading_error_rms_deg": _rms(metrics.get("heading_error_deg", [])),
        "heading_error_max_abs_deg": _max_abs(metrics.get("heading_error_deg", [])),
        "final_lateral_rms_m": _rms(final_lateral),
        "final_lateral_max_abs_m": _max_abs(final_lateral),
        "final_heading_error_rms_deg": _rms(final_heading),
        "final_heading_error_max_abs_deg": _max_abs(final_heading),
        "final_loc_rms_dots": _rms(final_loc),
        "final_loc_max_abs_dots": _max_abs(final_loc),
        "final_guidance_gs_rms_dots": _rms(final_guidance_gs),
        "final_guidance_gs_max_abs_dots": _max_abs(final_guidance_gs),
        "final_geometric_gs_rms_dots": _rms(final_geometric_gs),
        "final_geometric_gs_max_abs_dots": _max_abs(final_geometric_gs),
        "vertical_error_rms_m": _rms(vertical_error),
        "vertical_error_max_abs_m": _max_abs(vertical_error),
        "final_vertical_error_rms_m": _rms(final_vertical_error),
        "final_vertical_error_max_abs_m": _max_abs(final_vertical_error),
        "speed_error_rms_mps": _rms(metrics["speed_error_mps"]),
        "speed_error_max_abs_mps": max(speed_abs or [math.nan]),
        "speed_error_max_abs_kt": speed_error_max_abs_kt,
        "final_speed_error_rms_mps": _rms(metrics.get("speed_error_final_mps", [])),
        "final_speed_error_max_abs_mps": max(final_speed_abs or [math.nan]),
        "final_speed_error_max_abs_kt": final_speed_error_max_abs_kt,
        "vertical_speed_mean_mps": statistics.fmean(metrics["vertical_speed_mps"]) if metrics["vertical_speed_mps"] else math.nan,
        "vertical_speed_max_abs_mps": _max_abs(metrics["vertical_speed_mps"]),
        "final_vertical_speed_mean_mps": (
            statistics.fmean(_finite_values(final_vertical_speed)) if _finite_values(final_vertical_speed) else math.nan
        ),
        "final_vertical_speed_max_abs_mps": _max_abs(final_vertical_speed),
        "flight_path_angle_rms_deg": _rms(metrics.get("flight_path_angle_deg", [])),
        "final_flight_path_angle_rms_deg": _rms(final_fpa),
        "final_flight_path_angle_error_rms_deg": _rms(final_fpa_error),
        "final_flight_path_angle_error_max_abs_deg": _max_abs(final_fpa_error),
        "threshold_crossing_height_ft": threshold_crossing_height_ft,
        "comfort": comfort,
        "approach_quality": approach_quality,
        "glideslope_track_quality": glideslope_track_quality,
        "gs_arm_quality": gs_arm_quality,
        "energy_quality": energy_quality,
        "command_tracking": command_tracking,
        "timing_quality": timing_quality,
        "quality_gates": gates,
        "phase_gate_fail_counts": phase_gate_fail_counts,
        "phase_gate_fail_ratios": phase_gate_fail_ratios,
        "phase_gate_blocked_record_count": phase_gate_blocked_records,
        "phase_gate_blocked_ratio": phase_gate_blocked_records / records if records else math.nan,
        "saturation_ratio": saturation_count / records if records else math.nan,
        "warning_count": warning_count,
        "threshold_state": threshold_state,
        "phase_counts": phase_counts or {},
        "first_approach_state": first_approach_state,
        "accepted_v1": accepted_v1,
        "passenger_comfort_pass": passenger_comfort_pass,
        "approach_quality_pass": approach_quality_pass,
        "accepted_smooth_approach": bool(accepted_v1 and passenger_comfort_pass and approach_quality_pass),
    }


def analyze_run(run_dir: str | Path) -> dict[str, Any]:
    run_dir = Path(run_dir)
    telemetry_path = run_dir / "telemetry.jsonl"
    metrics: dict[str, list[float]] = {
        "loc_dots": [],
        "gs_dots": [],
        "guidance_gs_dots": [],
        "geometric_gs_dots": [],
        "lateral_m": [],
        "heading_error_deg": [],
        "speed_error_mps": [],
        "speed_error_final_mps": [],
        "vertical_error_m": [],
        "vertical_speed_mps": [],
        "flight_path_angle_deg": [],
        "roll_deg": [],
        "roll_final_deg": [],
        "pitch_rate_deg_s": [],
        "roll_rate_deg_s": [],
        "pitch_rate_accel_deg_s2": [],
        "roll_rate_accel_deg_s2": [],
        "normal_accel_error_g": [],
        "normal_accel_rate_g_s": [],
        "pitch_cmd_tracking_error_deg": [],
        "roll_cmd_tracking_error_deg": [],
        "rate_dt_s": [],
        "pitch_cmd_rate_deg_s": [],
        "roll_cmd_rate_deg_s": [],
        "throttle_cmd_rate_per_s": [],
        "speedbrake_cmd_rate_per_s": [],
        "pitch_cmd_accel_deg_s2": [],
        "roll_cmd_accel_deg_s2": [],
        "throttle_cmd_accel_per_s2": [],
        "final_loc_dots": [],
        "final_lateral_m": [],
        "final_heading_error_deg": [],
        "final_vertical_error_m": [],
        "final_guidance_gs_dots": [],
        "final_geometric_gs_dots": [],
        "final_vertical_speed_mps": [],
        "final_flight_path_angle_deg": [],
        "final_pitch_cmd_tracking_error_deg": [],
        "final_roll_cmd_tracking_error_deg": [],
        "gs_track_loc_dots": [],
        "gs_track_lateral_m": [],
        "gs_track_heading_error_deg": [],
        "gs_track_guidance_gs_dots": [],
        "gs_track_speed_error_mps": [],
        "gs_track_localizer_loss": [],
        "gs_arm_guidance_gs_dots": [],
        "gs_arm_vertical_speed_mps": [],
        "gs_arm_pitch_cmd_deg": [],
        "gs_arm_target_vs_mps": [],
        "throttle_reverse_ratio": [],
        "engine_thrust_total_n": [],
        "engine_n1_min_percent": [],
        "phase_gate_failed_any": [],
    }
    threshold_state = None
    first_approach_state = None
    phase_counts: dict[str, int] = {}
    phase_gate_fail_counts: dict[str, int] = {}
    saturation_count = 0
    warning_count = 0
    records = 0
    previous_state = None
    previous_command = None
    previous_record_time_s = math.nan
    previous_pitch_cmd_rate_deg_s = math.nan
    previous_roll_cmd_rate_deg_s = math.nan
    previous_throttle_cmd_rate_per_s = math.nan
    for line in telemetry_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        state = record["state"]
        reference = record["reference"]
        command = record.get("command", {})
        records += 1
        phase = str(reference.get("phase", ""))
        phase_counts[phase] = phase_counts.get(phase, 0) + 1
        metrics["loc_dots"].append(_float_or_nan(state.get("localizer_deviation_dots")))
        metrics["gs_dots"].append(_float_or_nan(state.get("glideslope_deviation_dots")))
        raw = state.get("raw", {}) if isinstance(state.get("raw"), dict) else {}
        throttle_reverse_ratio = _reverse_deploy_ratio(raw)
        engine_thrust_total_n = _float_or_nan(raw.get("engine_thrust_n"))
        left_thrust_n = _float_or_nan(raw.get("engine_thrust_n_0"))
        right_thrust_n = _float_or_nan(raw.get("engine_thrust_n_1"))
        if math.isfinite(left_thrust_n) or math.isfinite(right_thrust_n):
            engine_thrust_total_n = (
                left_thrust_n if math.isfinite(left_thrust_n) else 0.0
            ) + (right_thrust_n if math.isfinite(right_thrust_n) else 0.0)
        n1_values = [
            _float_or_nan(raw.get("engine_n1_percent_0")),
            _float_or_nan(raw.get("engine_n1_percent_1")),
        ]
        n1_values = [value for value in n1_values if math.isfinite(value)]
        metrics["throttle_reverse_ratio"].append(throttle_reverse_ratio)
        metrics["engine_thrust_total_n"].append(engine_thrust_total_n)
        metrics["engine_n1_min_percent"].append(min(n1_values) if n1_values else math.nan)
        diagnostics = record.get("pid", {}).get("diagnostics", {})
        guidance_gs_dots = _float_or_nan(diagnostics.get("glideslope_error"))
        if not math.isfinite(guidance_gs_dots):
            guidance_gs_dots = _float_or_nan(state.get("glideslope_deviation_dots"))
        geometric_gs_dots = _float_or_nan(diagnostics.get("geometric_glideslope_error", guidance_gs_dots))
        if not math.isfinite(geometric_gs_dots):
            geometric_gs_dots = guidance_gs_dots
        metrics["guidance_gs_dots"].append(guidance_gs_dots)
        metrics["geometric_gs_dots"].append(geometric_gs_dots)
        metrics["lateral_m"].append(_float_or_nan(state.get("lateral_deviation_m")))
        metrics["heading_error_deg"].append(_float_or_nan(state.get("heading_error_deg")))
        speed_error_mps = _float_or_nan(reference.get("vapp_mps")) - _float_or_nan(state.get("indicated_airspeed_mps"))
        metrics["speed_error_mps"].append(speed_error_mps)
        vertical_error_m = _float_or_nan(reference.get("vertical_error_m"))
        metrics["vertical_error_m"].append(vertical_error_m)
        vertical_speed_mps = _float_or_nan(state.get("vertical_speed_mps"))
        ground_speed_mps = _float_or_nan(state.get("ground_speed_mps"))
        flight_path_angle_deg = math.degrees(math.atan2(vertical_speed_mps, max(abs(ground_speed_mps), 1.0)))
        metrics["vertical_speed_mps"].append(vertical_speed_mps)
        metrics["flight_path_angle_deg"].append(flight_path_angle_deg)
        roll_deg = _float_or_nan(state.get("roll_deg"))
        metrics["roll_deg"].append(roll_deg)
        pitch_rate_deg_s = _float_or_nan(state.get("q_deg_s"))
        roll_rate_deg_s = _float_or_nan(state.get("p_deg_s"))
        normal_accel_g = _float_or_nan(state.get("normal_accel_g"))
        metrics["pitch_rate_deg_s"].append(pitch_rate_deg_s)
        metrics["roll_rate_deg_s"].append(roll_rate_deg_s)
        metrics["normal_accel_error_g"].append(_float_or_nan(state.get("normal_accel_g")) - 1.0)
        pitch_cmd_tracking_error_deg = _float_or_nan(command.get("pitch_cmd_deg")) - _float_or_nan(state.get("pitch_deg"))
        roll_cmd_tracking_error_deg = _float_or_nan(command.get("roll_cmd_deg")) - _float_or_nan(state.get("roll_deg"))
        metrics["pitch_cmd_tracking_error_deg"].append(pitch_cmd_tracking_error_deg)
        metrics["roll_cmd_tracking_error_deg"].append(roll_cmd_tracking_error_deg)
        phase_gate_failed = diagnostics.get("phase_gate_failed", [])
        if not isinstance(phase_gate_failed, list):
            phase_gate_failed = []
        metrics["phase_gate_failed_any"].append(1.0 if phase_gate_failed else 0.0)
        for reason in phase_gate_failed:
            phase_gate_fail_counts[str(reason)] = phase_gate_fail_counts.get(str(reason), 0) + 1
        record_time_s = _float_or_nan(record.get("t"))
        fallback_dt_s = record_time_s - previous_record_time_s
        dt_s = _rate_dt_s(
            _float_or_nan(state.get("sim_time_s")),
            _float_or_nan((previous_state or {}).get("sim_time_s")),
            fallback_dt_s,
        )
        metrics["rate_dt_s"].append(dt_s)
        pitch_cmd_rate_deg_s = _rate(
            _float_or_nan(command.get("pitch_cmd_deg")),
            _float_or_nan((previous_command or {}).get("pitch_cmd_deg")),
            dt_s,
        )
        roll_cmd_rate_deg_s = _rate(
            _float_or_nan(command.get("roll_cmd_deg")),
            _float_or_nan((previous_command or {}).get("roll_cmd_deg")),
            dt_s,
        )
        throttle_cmd_rate_per_s = _rate(
            _float_or_nan(command.get("throttle_norm")),
            _float_or_nan((previous_command or {}).get("throttle_norm")),
            dt_s,
        )
        metrics["speedbrake_cmd_rate_per_s"].append(
            _rate(_float_or_nan(command.get("speedbrake_ratio")), _float_or_nan((previous_command or {}).get("speedbrake_ratio")), dt_s)
        )
        metrics["pitch_cmd_rate_deg_s"].append(pitch_cmd_rate_deg_s)
        metrics["roll_cmd_rate_deg_s"].append(roll_cmd_rate_deg_s)
        metrics["throttle_cmd_rate_per_s"].append(throttle_cmd_rate_per_s)
        metrics["pitch_rate_accel_deg_s2"].append(
            _rate(pitch_rate_deg_s, _float_or_nan((previous_state or {}).get("q_deg_s")), dt_s)
        )
        metrics["roll_rate_accel_deg_s2"].append(
            _rate(roll_rate_deg_s, _float_or_nan((previous_state or {}).get("p_deg_s")), dt_s)
        )
        metrics["normal_accel_rate_g_s"].append(
            _rate(normal_accel_g, _float_or_nan((previous_state or {}).get("normal_accel_g")), dt_s)
        )
        metrics["pitch_cmd_accel_deg_s2"].append(_rate(pitch_cmd_rate_deg_s, previous_pitch_cmd_rate_deg_s, dt_s))
        metrics["roll_cmd_accel_deg_s2"].append(_rate(roll_cmd_rate_deg_s, previous_roll_cmd_rate_deg_s, dt_s))
        metrics["throttle_cmd_accel_per_s2"].append(_rate(throttle_cmd_rate_per_s, previous_throttle_cmd_rate_per_s, dt_s))
        distance_to_threshold_m = _float_or_nan(state.get("distance_to_threshold_m"))
        if math.isfinite(distance_to_threshold_m) and distance_to_threshold_m <= 6500.0:
            metrics["speed_error_final_mps"].append(speed_error_mps)
            metrics["roll_final_deg"].append(roll_deg)
            metrics["final_loc_dots"].append(_float_or_nan(state.get("localizer_deviation_dots")))
            metrics["final_lateral_m"].append(_float_or_nan(state.get("lateral_deviation_m")))
            metrics["final_heading_error_deg"].append(_float_or_nan(state.get("heading_error_deg")))
            metrics["final_vertical_error_m"].append(vertical_error_m)
            metrics["final_guidance_gs_dots"].append(guidance_gs_dots)
            metrics["final_geometric_gs_dots"].append(geometric_gs_dots)
            metrics["final_vertical_speed_mps"].append(vertical_speed_mps)
            metrics["final_flight_path_angle_deg"].append(flight_path_angle_deg)
            metrics["final_pitch_cmd_tracking_error_deg"].append(pitch_cmd_tracking_error_deg)
            metrics["final_roll_cmd_tracking_error_deg"].append(roll_cmd_tracking_error_deg)
        if phase == "GLIDESLOPE_TRACK":
            metrics["gs_track_loc_dots"].append(_float_or_nan(state.get("localizer_deviation_dots")))
            metrics["gs_track_lateral_m"].append(_float_or_nan(state.get("lateral_deviation_m")))
            metrics["gs_track_heading_error_deg"].append(_float_or_nan(state.get("heading_error_deg")))
            metrics["gs_track_guidance_gs_dots"].append(guidance_gs_dots)
            metrics["gs_track_speed_error_mps"].append(speed_error_mps)
            loc_dots = _float_or_nan(state.get("localizer_deviation_dots"))
            lateral_m = _float_or_nan(state.get("lateral_deviation_m"))
            heading_error_deg = _float_or_nan(state.get("heading_error_deg"))
            localizer_lost = (
                (math.isfinite(loc_dots) and abs(loc_dots) > 0.5)
                or (math.isfinite(lateral_m) and abs(lateral_m) > 180.0)
                or (math.isfinite(heading_error_deg) and abs(heading_error_deg) > 9.0)
            )
            metrics["gs_track_localizer_loss"].append(1.0 if localizer_lost else 0.0)
        if phase == "GS_ARM":
            metrics["gs_arm_guidance_gs_dots"].append(guidance_gs_dots)
            metrics["gs_arm_vertical_speed_mps"].append(vertical_speed_mps)
            metrics["gs_arm_pitch_cmd_deg"].append(_float_or_nan(command.get("pitch_cmd_deg")))
            metrics["gs_arm_target_vs_mps"].append(_float_or_nan(diagnostics.get("v3_target_vs_mps")))
        if first_approach_state is None and _is_approach_entry_phase(phase):
            first_approach_state = {
                "record_index": records - 1,
                "phase": phase,
                "sim_time_s": _float_or_nan(state.get("sim_time_s")),
                "distance_to_threshold_m": distance_to_threshold_m,
                "lateral_deviation_m": _float_or_nan(state.get("lateral_deviation_m")),
                "heading_error_deg": _float_or_nan(state.get("heading_error_deg")),
                "localizer_deviation_dots": _float_or_nan(state.get("localizer_deviation_dots")),
                "glideslope_deviation_dots": _float_or_nan(state.get("glideslope_deviation_dots")),
                "guidance_glideslope_deviation_dots": guidance_gs_dots,
                "geometric_glideslope_deviation_dots": geometric_gs_dots,
                "indicated_airspeed_kt": _float_or_nan(state.get("indicated_airspeed_mps")) / 0.514444,
                "vapp_kt": _float_or_nan(state.get("vapp_kt")),
                "managed_speed_target_kt": _float_or_nan(diagnostics.get("managed_speed_target_kt")),
                "target_heading_error_deg": _float_or_nan(diagnostics.get("target_heading_error_deg")),
                "lateral_target_heading_deg": _float_or_nan(diagnostics.get("lateral_target_heading_deg")),
                "localizer_captured": diagnostics.get("localizer_captured"),
                "glideslope_ready": diagnostics.get("glideslope_ready"),
                "altitude_error_m": _float_or_nan(diagnostics.get("altitude_error_m")),
            }
        if state.get("stall_warning") or state.get("overspeed_warning") or reference.get("abort_reason"):
            warning_count += 1
        if command and ApproachCommand(**command).saturated():
            saturation_count += 1
        if math.isfinite(distance_to_threshold_m) and distance_to_threshold_m <= 100.0 and threshold_state is None:
            threshold_state = state
            threshold_state["guidance_glideslope_deviation_dots"] = guidance_gs_dots
            threshold_state["geometric_glideslope_deviation_dots"] = geometric_gs_dots
        previous_state = state
        previous_command = command
        previous_record_time_s = record_time_s
        previous_pitch_cmd_rate_deg_s = pitch_cmd_rate_deg_s
        previous_roll_cmd_rate_deg_s = roll_cmd_rate_deg_s
        previous_throttle_cmd_rate_per_s = throttle_cmd_rate_per_s
    result = compute_metrics_from_records(
        metrics,
        records,
        saturation_count,
        warning_count,
        0.0,
        threshold_state,
        phase_counts,
        first_approach_state,
        phase_gate_fail_counts,
    )
    (run_dir / "metrics.json").write_text(json.dumps(json_safe(result), indent=2), encoding="utf-8")
    (run_dir / "report.md").write_text(render_report(result), encoding="utf-8")
    return result


def tuning_recommendations(metrics: dict[str, Any]) -> list[str]:
    gates = metrics.get("quality_gates", {})
    comfort = metrics.get("comfort", {})
    approach_quality = metrics.get("approach_quality", {})
    gs_track_quality = metrics.get("glideslope_track_quality", {})
    gs_arm_quality = metrics.get("gs_arm_quality", {})
    energy_quality = metrics.get("energy_quality", {})
    command_tracking = metrics.get("command_tracking", {})
    timing_quality = metrics.get("timing_quality", {})
    phase_gate_fail_counts = metrics.get("phase_gate_fail_counts", {})
    first_approach = metrics.get("first_approach_state") or {}
    recommendations: list[str] = []

    reverse_max = _float_or_nan(energy_quality.get("reverse_ratio_max"))
    negative_thrust_ratio = _float_or_nan(energy_quality.get("negative_thrust_ratio"))
    n1_min = _float_or_nan(energy_quality.get("engine_n1_min_percent"))
    if math.isfinite(reverse_max) and reverse_max > 0.01:
        recommendations.append(
            "Reverse thrust channel is not closed during approach. Fix actuator/DataRef mapping before tuning PID gains."
        )
    if math.isfinite(negative_thrust_ratio) and negative_thrust_ratio > 0.01:
        recommendations.append(
            "Engine thrust is negative for part of the run. Treat this as an energy/actuator blocker before judging "
            "glideslope tracking."
        )
    if math.isfinite(n1_min) and n1_min < 20.0:
        recommendations.append(
            "Engine N1 is too low during the run. Verify engine start/recovery and throttle DataRefs before tuning speed PID."
        )

    if not gates.get("entered_approach_phase", False):
        recommendations.append(
            "APPROACH/final tracking never engaged. Focus on intercept gates first: localizer capture, heading "
            "alignment, and glideslope-ready logic."
        )
        if phase_gate_fail_counts:
            primary_gate = max(phase_gate_fail_counts.items(), key=lambda item: item[1])[0]
            recommendations.append(
                f"Most frequent final-entry blocker was `{primary_gate}`. Use gate_fail counts before changing PID gains."
            )
    else:
        entry_distance = _float_or_nan(first_approach.get("distance_to_threshold_m"))
        entry_lateral = _float_or_nan(first_approach.get("lateral_deviation_m"))
        entry_heading = _float_or_nan(first_approach.get("heading_error_deg"))
        entry_gs = _float_or_nan(first_approach.get("guidance_glideslope_deviation_dots"))
        if not math.isfinite(entry_gs):
            entry_gs = _float_or_nan(first_approach.get("glideslope_deviation_dots"))
        if math.isfinite(entry_distance) and entry_distance < 4000.0:
            recommendations.append(
                "APPROACH engaged too late. Spawn/intercept farther out or relax the capture gate only if "
                "alignment is already good."
            )
        if math.isfinite(entry_distance) and entry_distance > 15000.0:
            recommendations.append(
                "APPROACH engaged very far from threshold. Keep altitude/intercept mode longer so descent "
                "does not start before the aircraft is established."
            )
        if math.isfinite(entry_lateral) and abs(entry_lateral) > 200.0:
            recommendations.append(
                "APPROACH engaged while still far from runway centerline. Tighten lateral entry gate or keep "
                "the aircraft in INTERCEPT until lateral deviation is below about 200 m."
            )
        if math.isfinite(entry_heading) and abs(entry_heading) > 10.0:
            recommendations.append(
                "APPROACH engaged with a large heading error. Increase intercept distance/reduce intercept angle "
                "or require heading error below 10 deg before descent tracking."
            )
        if math.isfinite(entry_gs) and abs(entry_gs) > 1.0:
            recommendations.append(
                "APPROACH engaged with more than 1 dot glideslope error. Stabilize altitude/energy before GS "
                "capture, then let pitch PID track smaller errors."
            )
        gs_track_held_ratio = _float_or_nan(gs_track_quality.get("localizer_held_ratio"))
        if math.isfinite(gs_track_held_ratio) and gs_track_held_ratio < 0.95:
            recommendations.append(
                "Localizer degrades after GLIDESLOPE_TRACK engagement. Tune GS-phase lateral recapture/course "
                "hold before judging glideslope or speed performance."
            )
        gs_arm_sample_count = int(gs_arm_quality.get("sample_count") or 0)
        gs_arm_last = _float_or_nan(gs_arm_quality.get("guidance_gs_last_dots"))
        gs_arm_target_vs = _float_or_nan(gs_arm_quality.get("target_vs_mean_mps"))
        gs_arm_actual_vs = _float_or_nan(gs_arm_quality.get("vertical_speed_mean_mps"))
        if gs_arm_sample_count > 0 and math.isfinite(gs_arm_last) and gs_arm_last > 0.8:
            recommendations.append(
                "GS_ARM still ended below the glideslope. Arm earlier, reduce pre-capture descent, or increase "
                "the GS_ARM hold/climb authority before tuning final GS PID gains."
            )
        if (
            gs_arm_sample_count > 0
            and math.isfinite(gs_arm_target_vs)
            and gs_arm_target_vs >= -0.05
            and math.isfinite(gs_arm_actual_vs)
            and gs_arm_actual_vs < -1.0
        ):
            recommendations.append(
                "GS_ARM commanded level/climb on average, but the aircraft still descended. Inspect pitch inner-loop "
                "tracking and elevator/yoke override before increasing the outer glideslope gain."
            )

    if not gates.get("threshold_crossed", False):
        recommendations.append(
            "Run did not reach threshold/final completion. First inspect capture timing and max_seconds; "
            "do not tune touchdown/final-speed gates until the aircraft enters the final segment."
        )

    lateral_rms = _float_or_nan(metrics.get("lateral_rms_m"))
    final_lateral_rms = _float_or_nan(metrics.get("final_lateral_rms_m"))
    if (math.isfinite(lateral_rms) and lateral_rms > 150.0) or (
        math.isfinite(final_lateral_rms) and final_lateral_rms > 30.0
    ):
        recommendations.append(
            "Lateral capture is the primary blocker. Prefer a farther/shallower intercept first; then tune "
            "SmoothLateralDirector lookahead/heading_gain before increasing bank authority."
        )

    gs_rms = _float_or_nan(metrics.get("guidance_gs_rms_dots"))
    final_gs_rms = _float_or_nan(metrics.get("final_guidance_gs_rms_dots"))
    if (math.isfinite(gs_rms) and gs_rms > 0.5) or (math.isfinite(final_gs_rms) and final_gs_rms > 0.35):
        recommendations.append(
            "Glideslope tracking is outside the target band. Check whether APPROACH engages too early/late; "
            "then tune glideslope PID and pitch smoothing together."
        )
    gs_in_band_ratio = _float_or_nan(approach_quality.get("final_guidance_gs_within_0_5dot_ratio"))
    if math.isfinite(gs_in_band_ratio) and gs_in_band_ratio < 0.95:
        recommendations.append(
            "Glideslope is not held inside +/-0.5 dot for at least 95% of the final segment. Inspect GS trend "
            "before changing touchdown/threshold gates."
        )
    final_vertical_error_rms_m = _float_or_nan(metrics.get("final_vertical_error_rms_m"))
    below_glidepath_ratio = _float_or_nan(approach_quality.get("final_below_glidepath_gt_5m_ratio"))
    above_glidepath_ratio = _float_or_nan(approach_quality.get("final_above_glidepath_gt_5m_ratio"))
    if math.isfinite(final_vertical_error_rms_m) and final_vertical_error_rms_m > 20.0:
        if math.isfinite(below_glidepath_ratio) and below_glidepath_ratio > 0.75:
            recommendations.append(
                "The aircraft is consistently below the glidepath in the final segment. Increase approach pitch "
                "feed-forward or glideslope nose-up authority before touching speed tuning."
            )
        elif math.isfinite(above_glidepath_ratio) and above_glidepath_ratio > 0.75:
            recommendations.append(
                "The aircraft is consistently above the glidepath in the final segment. Reduce approach pitch "
                "feed-forward or glideslope nose-up authority."
            )
        else:
            recommendations.append(
                "Final vertical error in meters is high. Inspect the altitude trace alongside GS dots before "
                "changing lateral tuning."
            )
    final_fpa_error_rms = _float_or_nan(metrics.get("final_flight_path_angle_error_rms_deg"))
    if math.isfinite(final_fpa_error_rms) and final_fpa_error_rms > 1.0:
        recommendations.append(
            "Final flight-path angle is not close to the 3 degree glidepath. Tune vertical-speed target and "
            "pitch inner-loop damping before judging GS dot tracking as stable."
        )

    max_pitch_rate = _float_or_nan(comfort.get("max_pitch_rate_deg_s"))
    max_pitch_command_rate = _float_or_nan(comfort.get("pitch_command_rate_max_abs_deg_s"))
    if math.isfinite(max_pitch_rate) and max_pitch_rate > 3.0:
        if math.isfinite(max_pitch_command_rate) and max_pitch_command_rate > 2.8:
            recommendations.append(
                "Aircraft pitch rate is too high and command rate is also high. Lower "
                "`max_pitch_command_rate_deg_s` before changing PID gains."
            )
        else:
            recommendations.append(
                "Aircraft pitch rate is too high even though command rate is limited. Lower `pitch_hold_kp`, "
                "`max_yoke_pitch_ratio`, or glideslope PID gain."
            )
    max_pitch_accel = _float_or_nan(comfort.get("max_pitch_accel_deg_s2"))
    pitch_command_accel = _float_or_nan(comfort.get("pitch_command_accel_max_abs_deg_s2"))
    if (math.isfinite(max_pitch_accel) and max_pitch_accel > 6.0) or (
        math.isfinite(pitch_command_accel) and pitch_command_accel > 8.0
    ):
        recommendations.append(
            "Pitch motion is jerky. Soften vertical-speed gain, pitch damping, or pitch command rate before "
            "tightening glideslope error bands."
        )

    max_roll_rate = _float_or_nan(comfort.get("max_roll_rate_deg_s"))
    max_bank = _float_or_nan(comfort.get("max_bank_deg"))
    if (math.isfinite(max_roll_rate) and max_roll_rate > 5.0) or (math.isfinite(max_bank) and max_bank > 15.0):
        recommendations.append(
            "Lateral motion is too aggressive. Lower roll command rate/heading gain, or increase lookahead "
            "so intercept geometry changes more gradually."
        )
    max_roll_accel = _float_or_nan(comfort.get("max_roll_accel_deg_s2"))
    roll_command_accel = _float_or_nan(comfort.get("roll_command_accel_max_abs_deg_s2"))
    if (math.isfinite(max_roll_accel) and max_roll_accel > 8.0) or (
        math.isfinite(roll_command_accel) and roll_command_accel > 10.0
    ):
        recommendations.append(
            "Roll motion is jerky. Reduce lateral heading jumps, increase path lookahead, or lower roll "
            "command rate before adding bank authority."
        )
    roll_tracking_rms = _float_or_nan(command_tracking.get("roll_tracking_error_rms_deg"))
    if math.isfinite(roll_tracking_rms) and roll_tracking_rms > 5.0:
        recommendations.append(
            "Roll command tracking error is high. Inspect XPlaneConnectX yoke/override application and roll-hold gain "
            "before retuning lateral PID."
        )
    accel_rms = _float_or_nan(comfort.get("normal_accel_error_rms_g"))
    if math.isfinite(accel_rms) and accel_rms > 0.05:
        recommendations.append(
            "Normal acceleration variation is too high for a passenger-like approach. Soften pitch command "
            "rate and glideslope gains before increasing tracking aggressiveness."
        )
    normal_accel_rate = _float_or_nan(comfort.get("normal_accel_rate_max_abs_g_s"))
    if math.isfinite(normal_accel_rate) and normal_accel_rate > 0.08:
        recommendations.append(
            "Normal acceleration changes too quickly. Treat this as passenger-comfort jerk: smooth pitch and "
            "throttle transients before judging the PID as acceptable."
        )
    pitch_tracking_rms = _float_or_nan(command_tracking.get("pitch_tracking_error_rms_deg"))
    if math.isfinite(pitch_tracking_rms) and pitch_tracking_rms > 3.0:
        recommendations.append(
            "Pitch command tracking error is high. Inspect pitch-hold gain, command rate limit, and elevator/yoke "
            "override before retuning glideslope PID."
        )

    final_speed_error_kt = _float_or_nan(metrics.get("final_speed_error_max_abs_kt"))
    speed_error_kt = _float_or_nan(metrics.get("speed_error_max_abs_kt"))
    if math.isfinite(final_speed_error_kt) and final_speed_error_kt > 10.0:
        recommendations.append(
            "Final speed is outside VAPP +/-10 kt. Tune managed speed schedule, speed PID, or throttle rate "
            "limit before changing path control."
        )
    final_speed_in_band_ratio = _float_or_nan(approach_quality.get("final_speed_within_vapp_10kt_ratio"))
    final_stable_ratio = _float_or_nan(approach_quality.get("final_fully_stable_ratio"))
    if math.isfinite(final_stable_ratio) and final_stable_ratio < 0.95:
        recommendations.append(
            "Final segment is not continuously stabilized. Rework intercept/path-following so speed, GS, "
            "centerline, heading, and vertical speed are all in band before the threshold."
        )
    if math.isfinite(final_speed_in_band_ratio) and final_speed_in_band_ratio < 0.95:
        recommendations.append(
            "Final speed is not inside VAPP +/-10 kt for 95% of the final segment. Treat this as an energy "
            "management problem before tightening LOC/GS gains."
        )
    elif not math.isfinite(final_speed_error_kt) and math.isfinite(speed_error_kt) and speed_error_kt > 10.0:
        recommendations.append(
            "Overall speed error is already outside 10 kt before final. Inspect managed speed target and "
            "throttle authority."
        )

    if metrics.get("warning_count", 0) > 0:
        recommendations.append(
            "Warnings occurred. Treat stall/overspeed/master warning as a safety blocker before smoothness tuning."
        )

    saturation_ratio = _float_or_nan(metrics.get("saturation_ratio"))
    if math.isfinite(saturation_ratio) and saturation_ratio > 0.10:
        recommendations.append(
            "Control saturation is high. Reduce gains or improve intercept/setup so the controller is not "
            "fighting large initial errors."
        )

    if not recommendations:
        recommendations.append(
            "No dominant single blocker from metrics. Compare time histories for LOC/GS and command rates, then "
            "run a small sweep around current gains."
        )
    return recommendations


def render_report(metrics: dict[str, Any]) -> str:
    accepted = "PASS" if metrics.get("accepted_v1") else "FAIL"
    comfort = metrics.get("comfort", {})
    approach_quality = metrics.get("approach_quality", {})
    gs_track_quality = metrics.get("glideslope_track_quality", {})
    gs_arm_quality = metrics.get("gs_arm_quality", {})
    energy_quality = metrics.get("energy_quality", {})
    command_tracking = metrics.get("command_tracking", {})
    timing_quality = metrics.get("timing_quality", {})
    first_approach = metrics.get("first_approach_state") or {}
    phase_gate_fail_counts = metrics.get("phase_gate_fail_counts", {})
    phase_gate_summary = ", ".join(f"{key}:{value}" for key, value in sorted(phase_gate_fail_counts.items()))
    if not phase_gate_summary:
        phase_gate_summary = "-"
    lines = [
        f"# Run analysis: {accepted}",
        "",
        f"- Records: {metrics.get('records')}",
        f"- Phase counts: {metrics.get('phase_counts', {})}",
        f"- LOC RMS/max: {_fmt(metrics.get('loc_rms_dots'), 3)} / {_fmt(metrics.get('loc_max_abs_dots'), 3)} dots",
        f"- GS RMS/max: {_fmt(metrics.get('gs_rms_dots'), 3)} / {_fmt(metrics.get('gs_max_abs_dots'), 3)} dots",
        f"- Guidance GS RMS/max: {_fmt(metrics.get('guidance_gs_rms_dots'), 3)} / {_fmt(metrics.get('guidance_gs_max_abs_dots'), 3)} dots",
        f"- Geometric GS RMS/max: {_fmt(metrics.get('geometric_gs_rms_dots'), 3)} / {_fmt(metrics.get('geometric_gs_max_abs_dots'), 3)} dots",
        f"- Lateral RMS/max: {_fmt(metrics.get('lateral_rms_m'))} / {_fmt(metrics.get('lateral_max_abs_m'))} m",
        f"- Heading RMS/max: {_fmt(metrics.get('heading_error_rms_deg'))} / {_fmt(metrics.get('heading_error_max_abs_deg'))} deg",
        f"- Final lateral RMS/max: {_fmt(metrics.get('final_lateral_rms_m'))} / {_fmt(metrics.get('final_lateral_max_abs_m'))} m",
        f"- Final heading RMS/max: {_fmt(metrics.get('final_heading_error_rms_deg'))} / {_fmt(metrics.get('final_heading_error_max_abs_deg'))} deg",
        f"- Speed error RMS/max: {_fmt(metrics.get('speed_error_rms_mps'))} / {_fmt(metrics.get('speed_error_max_abs_mps'))} m/s",
        f"- Final speed max error: {_fmt(metrics.get('final_speed_error_max_abs_kt'), 1)} kt",
        f"- Vertical error RMS/max: {_fmt(metrics.get('vertical_error_rms_m'))} / {_fmt(metrics.get('vertical_error_max_abs_m'))} m",
        f"- Final vertical error RMS/max: {_fmt(metrics.get('final_vertical_error_rms_m'))} / {_fmt(metrics.get('final_vertical_error_max_abs_m'))} m",
        f"- Final FPA error RMS/max: {_fmt(metrics.get('final_flight_path_angle_error_rms_deg'))} / {_fmt(metrics.get('final_flight_path_angle_error_max_abs_deg'))} deg",
        f"- Threshold crossing height: {_fmt(metrics.get('threshold_crossing_height_ft'), 1)} ft RA",
        f"- Comfort bank max/final: {_fmt(comfort.get('max_bank_deg'), 1)} / {_fmt(comfort.get('final_max_bank_deg'), 1)} deg",
        f"- Comfort roll/pitch rate max: {_fmt(comfort.get('max_roll_rate_deg_s'), 1)} / {_fmt(comfort.get('max_pitch_rate_deg_s'), 1)} deg/s",
        f"- Comfort roll/pitch accel max: {_fmt(comfort.get('max_roll_accel_deg_s2'), 1)} / {_fmt(comfort.get('max_pitch_accel_deg_s2'), 1)} deg/s^2",
        f"- Comfort normal accel RMS/max: {_fmt(comfort.get('normal_accel_error_rms_g'), 3)} / {_fmt(comfort.get('normal_accel_error_max_abs_g'), 3)} g",
        f"- Comfort normal accel rate max: {_fmt(comfort.get('normal_accel_rate_max_abs_g_s'), 3)} g/s",
        f"- Command accel pitch/roll/throttle max: "
        f"{_fmt(comfort.get('pitch_command_accel_max_abs_deg_s2'), 1)} / "
        f"{_fmt(comfort.get('roll_command_accel_max_abs_deg_s2'), 1)} / "
        f"{_fmt(comfort.get('throttle_command_accel_max_abs_per_s2'), 3)}",
        f"- Command tracking pitch/roll RMS: {_fmt(command_tracking.get('pitch_tracking_error_rms_deg'), 2)} / {_fmt(command_tracking.get('roll_tracking_error_rms_deg'), 2)} deg",
        f"- Rate metric dt min/mean/max: {_fmt(timing_quality.get('rate_dt_min_s'), 3)} / {_fmt(timing_quality.get('rate_dt_mean_s'), 3)} / {_fmt(timing_quality.get('rate_dt_max_s'), 3)} s",
        f"- Final in-band ratios speed/GS/lat/hdg: "
        f"{_fmt(approach_quality.get('final_speed_within_vapp_10kt_ratio'), 2)} / "
        f"{_fmt(approach_quality.get('final_guidance_gs_within_0_5dot_ratio'), 2)} / "
        f"{_fmt(approach_quality.get('final_lateral_within_30m_ratio'), 2)} / "
        f"{_fmt(approach_quality.get('final_heading_within_3deg_ratio'), 2)}",
        f"- Final fully stable ratio: {_fmt(approach_quality.get('final_fully_stable_ratio'), 2)}",
        f"- Final vertical ratios in20m/below5m/above5m: "
        f"{_fmt(approach_quality.get('final_vertical_error_within_20m_ratio'), 2)} / "
        f"{_fmt(approach_quality.get('final_below_glidepath_gt_5m_ratio'), 2)} / "
        f"{_fmt(approach_quality.get('final_above_glidepath_gt_5m_ratio'), 2)}",
        f"- Final FPA within +/-1 deg ratio: {_fmt(approach_quality.get('final_fpa_within_1deg_ratio'), 2)}",
        f"- GS-arm samples/GS last/max/targetVS/actualVS: "
        f"{gs_arm_quality.get('sample_count', 0)} / "
        f"{_fmt(gs_arm_quality.get('guidance_gs_last_dots'), 2)} / "
        f"{_fmt(gs_arm_quality.get('guidance_gs_max_abs_dots'), 2)} / "
        f"{_fmt(gs_arm_quality.get('target_vs_mean_mps'), 2)} / "
        f"{_fmt(gs_arm_quality.get('vertical_speed_mean_mps'), 2)}",
        f"- Energy reverseMax/negThrust/N1min/N1mean/thrustMean: "
        f"{_fmt(energy_quality.get('reverse_ratio_max'), 3)} / "
        f"{_fmt(energy_quality.get('negative_thrust_ratio'), 2)} / "
        f"{_fmt(energy_quality.get('engine_n1_min_percent'), 1)} / "
        f"{_fmt(energy_quality.get('engine_n1_mean_percent'), 1)} / "
        f"{_fmt(energy_quality.get('engine_thrust_mean_n'), 0)} N",
        f"- GS-track samples/LOC held/lost: "
        f"{gs_track_quality.get('sample_count', 0)} / "
        f"{_fmt(gs_track_quality.get('localizer_held_ratio'), 2)} / "
        f"{_fmt(gs_track_quality.get('localizer_loss_ratio'), 2)}",
        f"- GS-track in-band LOC/lat/hdg/GS/speed: "
        f"{_fmt(gs_track_quality.get('loc_within_0_5dot_ratio'), 2)} / "
        f"{_fmt(gs_track_quality.get('lateral_within_180m_ratio'), 2)} / "
        f"{_fmt(gs_track_quality.get('heading_within_9deg_ratio'), 2)} / "
        f"{_fmt(gs_track_quality.get('gs_within_0_5dot_ratio'), 2)} / "
        f"{_fmt(gs_track_quality.get('speed_within_vapp_10kt_ratio'), 2)}",
        f"- Phase-gate fail counts: {phase_gate_summary}",
        f"- Phase-gate blocked ratio: {_fmt(metrics.get('phase_gate_blocked_ratio'), 2)}",
        f"- Saturation ratio: {_fmt(metrics.get('saturation_ratio'), 3)}",
        f"- Warning count: {metrics.get('warning_count')}",
        f"- Passenger comfort gate: {'PASS' if metrics.get('passenger_comfort_pass') else 'FAIL'}",
        f"- Approach quality gate: {'PASS' if metrics.get('approach_quality_pass') else 'FAIL'}",
    ]
    if first_approach:
        lines.append(
            "- First final/APPROACH entry: "
            f"phase={first_approach.get('phase')} "
            f"dist={_fmt(first_approach.get('distance_to_threshold_m'), 0)}m "
            f"lat={_fmt(first_approach.get('lateral_deviation_m'), 1)}m "
            f"hdg={_fmt(first_approach.get('heading_error_deg'), 1)}deg "
            f"gs={_fmt(first_approach.get('guidance_glideslope_deviation_dots'), 2)}dot "
            f"ias={_fmt(first_approach.get('indicated_airspeed_kt'), 1)}kt "
            f"target={_fmt(first_approach.get('managed_speed_target_kt'), 1)}kt"
        )
    else:
        lines.append("- First final/APPROACH entry: n/a")
    if not metrics.get("accepted_v1"):
        lines.extend(["", "## What looks wrong"])
        if metrics.get("warning_count", 0) > 0:
            lines.append("- Safety warning or abort reason appeared during the run.")
        if metrics.get("lateral_max_abs_m", 0.0) > 10.0:
            lines.append("- Lateral path error exceeded the 10 m v1 threshold.")
        threshold_state = metrics.get("threshold_state") or {}
        if abs(_float_or_nan(threshold_state.get("guidance_glideslope_deviation_dots"))) > 0.5:
            lines.append("- Active glideslope guidance error exceeded the 0.5 dot v1 threshold at threshold crossing.")
        if abs(_float_or_nan(threshold_state.get("glideslope_deviation_dots"))) > 0.5:
            lines.append("- Cockpit/ILS glideslope raw data exceeded 0.5 dot near threshold; inspect whether the ILS needle is still reliable that close to the runway.")
        if metrics.get("saturation_ratio", 0.0) > 0.2:
            lines.append("- Controls saturated for a large part of the run; reduce gains or improve energy/configuration logic.")
        if not first_approach:
            lines.append("- Final tracking phase never engaged.")
        elif abs(_float_or_nan(first_approach.get("lateral_deviation_m"))) > 200.0:
            lines.append("- Final tracking phase started before the aircraft was aligned with the runway centerline.")
        gates = metrics.get("quality_gates", {})
        for gate, passed in gates.items():
            if not passed:
                lines.append(f"- Gate failed: {gate}.")
    lines.extend(["", "## Recommended next tuning actions"])
    for item in tuning_recommendations(metrics):
        lines.append(f"- {item}")
    return "\n".join(lines) + "\n"
