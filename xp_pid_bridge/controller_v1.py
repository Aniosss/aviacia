from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from .approach import KT_TO_MPS, angle_diff_deg, clamp
from .contracts import ApproachCommand, ApproachState, ReferenceState
from .pid import PID, PidConfig


PHASES = ("INIT", "INTERCEPT", "LOC_CAPTURE", "GS_CAPTURE", "TRACK_TO_THRESHOLD", "COMPLETE", "ABORT")
GLIDESLOPE_DOT_ANGLE_DEG = 0.35


@dataclass(slots=True)
class BaselineControllerConfig:
    min_dt_s: float = 0.01
    max_dt_s: float = 0.2
    max_pitch_command_deg: float = 11.0
    min_intercept_pitch_command_deg: float = -4.0
    max_roll_command_deg_far: float = 18.0
    max_roll_command_deg_near: float = 6.0
    roll_limit_taper_distance_m: float = 5000.0
    localizer_intercept_deg_per_dot: float = 8.0
    max_intercept_angle_deg: float = 25.0
    lateral_intercept_deg_per_km: float = 8.0
    final_centerline_deadband_m: float = 4.0
    final_lateral_lookahead_m: float = 3200.0
    final_lateral_max_intercept_angle_deg: float = 3.5
    localizer_deadband_dots: float = 0.03
    roll_heading_gain: float = 0.55
    roll_attitude_damping_gain: float = 0.25
    roll_rate_damping_gain: float = 0.08
    altitude_hold_kp: float = 0.014
    altitude_hold_vs_gain: float = 0.35
    max_intercept_climb_mps: float = 2.5
    max_intercept_descent_mps: float = 8.0
    max_glideslope_climb_mps: float = 0.5
    max_glideslope_descent_mps: float = 6.0
    glideslope_descent_vs_gain: float = 1.2
    glideslope_vs_gain: float = 1.0
    glideslope_vs_error_gain_mps_per_dot: float = 1.5
    vertical_guidance_source: str = "geometric"
    ils_glideslope_sign: float = -1.0
    ils_glideslope_max_abs_dots: float = 2.5
    ils_glideslope_blend_weight: float = 0.35
    ils_glideslope_min_distance_m: float = 1700.0
    ils_glideslope_fade_distance_m: float = 1800.0
    pitch_attitude_damping_gain: float = 0.40
    pitch_rate_damping_gain: float = 0.12
    intercept_platform_altitude_m: float = 1106.0
    speed_base_throttle: float = 0.28
    throttle_min: float = 0.0
    throttle_max: float = 0.90
    speedbrake_trigger_mps: float = 7.0
    speedbrake_full_mps: float = 20.0
    max_speedbrake_ratio: float = 0.55
    overspeed_pitch_protect_trigger_kt: float = 10.0
    overspeed_pitch_protect_max_deg: float = 8.0
    speed_priority_trigger_kt: float = 18.0
    speed_priority_severe_trigger_kt: float = 35.0
    speed_priority_pitch_min_deg: float = 4.0
    speed_priority_pitch_max_deg: float = 10.0
    speed_priority_above_profile_pitch_max_deg: float = 4.0
    high_energy_above_profile_margin_m: float = 50.0
    high_energy_descent_pitch_limit_deg: float = 0.0
    loc_capture_dots: float = 1.0
    loc_capture_lateral_m: float = 120.0
    gs_capture_dots: float = 0.9
    gs_arm_from_below_dots: float = -1.2
    heading_capture_deg: float = 12.0
    track_threshold_distance_m: float = 6500.0
    complete_distance_m: float = 80.0
    abort_radio_altitude_m: float = 7.0
    final_speed_band_kt: float = 10.0
    final_speed_target_additive_kt: float = 5.0
    final_config_distance_m: float = 7400.0
    final_flaps_deploy_distance_m: float = 6500.0
    final_flaps_speed_margin_kt: float = 28.0
    flap_rate_limit_per_s: float = 0.04
    roll_command_rate_limit_deg_s: float = 9999.0
    pitch_command_rate_limit_deg_s: float = 9999.0
    throttle_rate_limit_per_s: float = 9999.0
    speedbrake_rate_limit_per_s: float = 9999.0
    command_filter_tau_s: float = 0.0
    intercept_speed_kt: float = 160.0
    intercept_flaps_cmd: float = 0.5
    final_flaps_cmd: float = 1.0
    warning_debounce_s: float = 1.5
    stall_abort_margin_kt: float = 20.0
    stall_abort_severe_margin_kt: float = 35.0
    overspeed_abort_margin_kt: float = 45.0
    glideslope: PidConfig = field(
        default_factory=lambda: PidConfig(-0.75, 0.0, -0.10, -5.0, 5.0, -2.0, 2.0, 0.25)
    )
    speed: PidConfig = field(
        default_factory=lambda: PidConfig(0.024, 0.0007, 0.007, -0.50, 0.55, -80.0, 80.0, 0.5)
    )

    @classmethod
    def from_json(cls, path: str | Path) -> "BaselineControllerConfig":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        data = raw.get("baseline_controller", raw)
        cfg = cls()
        legacy_without_lateral_gate = "loc_capture_lateral_m" not in data
        for key, value in data.items():
            if key in {"glideslope", "speed"}:
                setattr(cfg, key, PidConfig(**value))
            elif hasattr(cfg, key):
                setattr(cfg, key, value)
        if legacy_without_lateral_gate:
            cfg.loc_capture_lateral_m = 99999.0
        return cfg


@dataclass(slots=True)
class PidDiagnostics:
    glideslope_error: float = math.nan
    glideslope_source: str = ""
    raw_glideslope_error: float = math.nan
    geometric_glideslope_error: float = math.nan
    speed_error_mps: float = math.nan
    roll_heading_error_deg: float = math.nan
    saturation: bool = False


class BaselineApproachController:
    def __init__(self, config: BaselineControllerConfig | None = None) -> None:
        self.config = config or BaselineControllerConfig()
        self.glideslope_pid = PID(self.config.glideslope)
        self.speed_pid = PID(self.config.speed)
        self.phase = "INIT"
        self._last_sim_time: float | None = None
        self._last_flaps_cmd: float | None = None
        self._last_command: ApproachCommand | None = None
        self._warning_started_s: dict[str, float] = {}
        self.diagnostics = PidDiagnostics()

    def reset(self) -> None:
        self.phase = "INIT"
        self.glideslope_pid.reset()
        self.speed_pid.reset()
        self._last_sim_time = None
        self._last_flaps_cmd = None
        self._last_command = None
        self._warning_started_s = {}
        self.diagnostics = PidDiagnostics()

    def update(self, state: ApproachState) -> tuple[ApproachCommand, ReferenceState]:
        dt_s = self._dt(state.sim_time_s)
        abort_reason = self._abort_reason(state)
        if abort_reason:
            self.phase = "ABORT"
        elif state.distance_to_threshold_m <= self.config.complete_distance_m:
            self.phase = "COMPLETE"
        elif self.phase == "INIT":
            self.phase = "INTERCEPT"

        loc_captured = (
            math.isfinite(state.localizer_deviation_dots)
            and abs(state.localizer_deviation_dots) <= self.config.loc_capture_dots
            and abs(state.heading_error_deg) <= self.config.heading_capture_deg
            and abs(state.lateral_deviation_m) <= self.config.loc_capture_lateral_m
        )
        glideslope_guidance_dots, _source = self._glideslope_guidance_dots(state)
        gs_captured = loc_captured and (
            math.isfinite(glideslope_guidance_dots)
            and abs(glideslope_guidance_dots) <= self.config.gs_capture_dots
        )

        if self.phase == "INTERCEPT" and loc_captured:
            self.phase = "LOC_CAPTURE"
        if self.phase in {"LOC_CAPTURE", "INTERCEPT"} and loc_captured and gs_captured:
            self.phase = "GS_CAPTURE"
            self.glideslope_pid.reset()
        if (
            self.phase == "GS_CAPTURE"
            and state.distance_to_threshold_m <= self.config.track_threshold_distance_m
            and loc_captured
            and gs_captured
        ):
            self.phase = "TRACK_TO_THRESHOLD"

        reference = self._reference(state, loc_captured, gs_captured, abort_reason)
        command = self._command(state, reference, dt_s)
        self.diagnostics.saturation = command.saturated()
        return command, reference

    def _dt(self, sim_time_s: float) -> float:
        if self._last_sim_time is None:
            self._last_sim_time = sim_time_s
            return self.config.min_dt_s
        dt_s = clamp(sim_time_s - self._last_sim_time, self.config.min_dt_s, self.config.max_dt_s)
        self._last_sim_time = sim_time_s
        return dt_s

    def _abort_reason(self, state: ApproachState) -> str | None:
        ias_kt = state.indicated_airspeed_mps / KT_TO_MPS
        if state.stall_warning and (
            ias_kt <= state.vapp_kt - self.config.stall_abort_severe_margin_kt
            or (
                ias_kt <= state.vapp_kt - self.config.stall_abort_margin_kt
                and self._warning_is_debounced("stall_warning", state.sim_time_s)
            )
        ):
            return "stall_warning"
        else:
            self._clear_warning_if_inactive("stall_warning", state.stall_warning)
        if state.overspeed_warning and (
            ias_kt >= state.vapp_kt + self.config.overspeed_abort_margin_kt
            or self._warning_is_debounced("overspeed_warning", state.sim_time_s)
        ):
            return "overspeed_warning"
        else:
            self._clear_warning_if_inactive("overspeed_warning", state.overspeed_warning)
        if (
            0.0 <= state.radio_altitude_m <= self.config.abort_radio_altitude_m
            and state.distance_to_threshold_m > 150.0
        ):
            return "too_low_before_threshold"
        return None

    def _warning_is_debounced(self, name: str, sim_time_s: float) -> bool:
        started = self._warning_started_s.setdefault(name, sim_time_s)
        return sim_time_s - started >= self.config.warning_debounce_s

    def _clear_warning_if_inactive(self, name: str, active: bool) -> None:
        if not active:
            self._warning_started_s.pop(name, None)

    def _geometric_glideslope_dots(self, state: ApproachState) -> float:
        meters_per_dot = max(
            state.distance_to_threshold_m * math.tan(math.radians(GLIDESLOPE_DOT_ANGLE_DEG)),
            12.0,
        )
        return clamp(-state.vertical_error_m / meters_per_dot, -2.5, 2.5)

    def _raw_ils_glideslope_dots(self, state: ApproachState) -> float:
        raw = self.config.ils_glideslope_sign * state.glideslope_deviation_dots
        if not math.isfinite(raw):
            return math.nan
        return clamp(raw, -self.config.ils_glideslope_max_abs_dots, self.config.ils_glideslope_max_abs_dots)

    def _ils_glideslope_valid(self, state: ApproachState) -> bool:
        raw_abs = abs(state.glideslope_deviation_dots)
        if not math.isfinite(raw_abs) or raw_abs > self.config.ils_glideslope_max_abs_dots:
            return False
        if state.raw.get("hsi_flag_glideslope", 0.0) >= 0.5:
            return False
        if state.raw.get("nav1_flag_glideslope", 0.0) >= 0.5:
            return False
        if "gs_invalid" in str(state.raw.get("faults", "")):
            return False
        return True

    def _glideslope_guidance_dots(self, state: ApproachState) -> tuple[float, str]:
        geometric = self._geometric_glideslope_dots(state)
        source = str(self.config.vertical_guidance_source).lower()
        if source == "geometric":
            return geometric, "geometric"

        raw_ils = self._raw_ils_glideslope_dots(state)
        ils_valid = self._ils_glideslope_valid(state)
        if source == "ils" and ils_valid:
            return raw_ils, "ils"
        if source == "ils" and not ils_valid:
            return math.nan, "ils_invalid"
        if source == "blend" and ils_valid and math.isfinite(geometric):
            fade = clamp(
                (state.distance_to_threshold_m - self.config.ils_glideslope_min_distance_m)
                / max(self.config.ils_glideslope_fade_distance_m, 1.0),
                0.0,
                1.0,
            )
            raw_weight = clamp(self.config.ils_glideslope_blend_weight, 0.0, 1.0) * fade
            return clamp(raw_weight * raw_ils + (1.0 - raw_weight) * geometric, -2.5, 2.5), "blend"
        if source in {"ils_preferred", "ils-preferred", "auto"} and ils_valid:
            return raw_ils, "ils"
        return geometric, "geometric"

    def _reference(self, state: ApproachState, loc_captured: bool, gs_captured: bool, abort_reason: str | None) -> ReferenceState:
        needs_lateral_intercept = (
            self.phase in {"INTERCEPT", "LOC_CAPTURE", "GS_CAPTURE", "TRACK_TO_THRESHOLD"}
            and (
                abs(state.localizer_deviation_dots) > self.config.localizer_deadband_dots
                or abs(state.lateral_deviation_m) > self.config.final_centerline_deadband_m
            )
        )
        if needs_lateral_intercept:
            use_centerline_geometry = (
                self.phase in {"GS_CAPTURE", "TRACK_TO_THRESHOLD"}
                or state.distance_to_threshold_m <= self.config.track_threshold_distance_m
                or abs(state.lateral_deviation_m) > 250.0
                or abs(state.localizer_deviation_dots) >= 2.0
            )
            if use_centerline_geometry:
                if state.distance_to_threshold_m <= self.config.track_threshold_distance_m:
                    lookahead_m = max(self.config.final_lateral_lookahead_m, state.distance_to_threshold_m * 0.75)
                    angle_limit = self.config.final_lateral_max_intercept_angle_deg
                    correction = math.degrees(math.atan2(-state.lateral_deviation_m, lookahead_m))
                else:
                    angle_limit = self.config.max_intercept_angle_deg
                    correction = -self.config.lateral_intercept_deg_per_km * state.lateral_deviation_m / 1000.0
                intercept_angle = clamp(
                    correction,
                    -angle_limit,
                    angle_limit,
                )
            else:
                intercept_angle = clamp(
                    self.config.localizer_intercept_deg_per_dot * state.localizer_deviation_dots,
                    -self.config.max_intercept_angle_deg,
                    self.config.max_intercept_angle_deg,
                )
            target_heading = (state.runway_heading_deg + intercept_angle) % 360.0
        else:
            target_heading = state.runway_heading_deg
        stabilized = (
            self.phase in {"TRACK_TO_THRESHOLD", "GS_CAPTURE"}
            and loc_captured
            and gs_captured
            and state.gear_down
            and state.flap_config >= 6
            and abs(state.indicated_airspeed_mps - state.vapp_mps) <= self.config.final_speed_band_kt * KT_TO_MPS
            and abs(state.roll_deg) <= 7.0
            and not state.stall_warning
            and not state.overspeed_warning
        )
        reference_altitude_m = state.reference_altitude_m
        vertical_error_m = state.vertical_error_m
        if (
            self.phase in {"INTERCEPT", "LOC_CAPTURE"}
            and not gs_captured
            and math.isfinite(self.config.intercept_platform_altitude_m)
            and self.config.intercept_platform_altitude_m > 0.0
        ):
            reference_altitude_m = self.config.intercept_platform_altitude_m
            vertical_error_m = reference_altitude_m - state.altitude_m

        return ReferenceState(
            phase=self.phase,
            target_heading_deg=target_heading,
            reference_altitude_m=reference_altitude_m,
            vertical_error_m=vertical_error_m,
            lateral_error_m=-state.lateral_deviation_m,
            vapp_mps=state.vapp_mps,
            stabilized=stabilized,
            abort_reason=abort_reason,
        )

    def _speed_target_mps(self, state: ApproachState) -> float:
        intercept_speed_mps = self.config.intercept_speed_kt * KT_TO_MPS
        final_target_mps = state.vapp_mps + self.config.final_speed_target_additive_kt * KT_TO_MPS
        if state.distance_to_threshold_m >= self.config.final_config_distance_m:
            return min(intercept_speed_mps, max(final_target_mps + 18.0 * KT_TO_MPS, final_target_mps))
        ratio = clamp(state.distance_to_threshold_m / self.config.final_config_distance_m, 0.0, 1.0)
        return final_target_mps + ratio * (intercept_speed_mps - final_target_mps)

    def _roll_limit(self, state: ApproachState) -> float:
        ratio = clamp(state.distance_to_threshold_m / self.config.roll_limit_taper_distance_m, 0.0, 1.0)
        return self.config.max_roll_command_deg_near + ratio * (
            self.config.max_roll_command_deg_far - self.config.max_roll_command_deg_near
        )

    def _glideslope_target_vs_mps(self, state: ApproachState, max_descent_mps: float) -> float:
        glideslope_guidance_dots, _source = self._glideslope_guidance_dots(state)
        nominal_descent_mps = -max(state.ground_speed_mps, 35.0) * math.tan(math.radians(3.0))
        if math.isfinite(glideslope_guidance_dots):
            nominal_descent_mps -= self.config.glideslope_vs_error_gain_mps_per_dot * glideslope_guidance_dots
        return clamp(
            nominal_descent_mps,
            -max_descent_mps,
            self.config.max_glideslope_climb_mps,
        )

    def _command(self, state: ApproachState, reference: ReferenceState, dt_s: float) -> ApproachCommand:
        if self.phase in {"ABORT", "COMPLETE"}:
            return ApproachCommand(
                pitch_cmd_deg=0.0,
                roll_cmd_deg=0.0,
                throttle_norm=0.0,
                speedbrake_ratio=0.0,
                flaps_cmd=state.flap_ratio,
                valid=self.phase == "COMPLETE",
                mode=self.phase.lower(),
            )

        heading_error = angle_diff_deg(reference.target_heading_deg, state.yaw_deg)
        roll_limit = self._roll_limit(state)
        roll_cmd = clamp(
            self.config.roll_heading_gain * heading_error
            - self.config.roll_attitude_damping_gain * state.roll_deg
            - self.config.roll_rate_damping_gain * state.p_deg_s,
            -roll_limit,
            roll_limit,
        )

        if self.phase in {"INTERCEPT", "LOC_CAPTURE"}:
            if (
                self.config.intercept_platform_altitude_m <= 0.0
                and math.isfinite(self._glideslope_guidance_dots(state)[0])
            ):
                target_vs_mps = self._glideslope_target_vs_mps(state, self.config.max_intercept_descent_mps)
            else:
                target_vs_mps = clamp(
                    self.config.altitude_hold_kp * reference.vertical_error_m,
                    -self.config.max_intercept_descent_mps,
                    self.config.max_intercept_climb_mps,
                )
            pitch_cmd = clamp(
                self.config.altitude_hold_vs_gain * (target_vs_mps - state.vertical_speed_mps),
                self.config.min_intercept_pitch_command_deg,
                self.config.max_pitch_command_deg,
            )
        else:
            target_vs_mps = self._glideslope_target_vs_mps(state, self.config.max_glideslope_descent_mps)
            pitch_cmd = self.config.glideslope_vs_gain * (target_vs_mps - state.vertical_speed_mps)
            pitch_cmd = clamp(pitch_cmd, -self.config.max_pitch_command_deg, self.config.max_pitch_command_deg)

        speed_target_mps = self._speed_target_mps(state)
        speed_error = speed_target_mps - state.indicated_airspeed_mps
        speed_pid_output = self.speed_pid.update(
            speed_error,
            dt_s,
            measurement=state.indicated_airspeed_mps
            if self.config.speed.derivative_on_measurement
            else None,
        )
        throttle = clamp(
            self.config.speed_base_throttle + speed_pid_output,
            self.config.throttle_min,
            self.config.throttle_max,
        )
        self.speed_pid.track(
            throttle - self.config.speed_base_throttle,
            dt_s,
            commanded_output=speed_pid_output,
        )
        overspeed_mps = state.indicated_airspeed_mps - speed_target_mps
        if overspeed_mps > self.config.speedbrake_trigger_mps:
            speedbrake = clamp(
                (overspeed_mps - self.config.speedbrake_trigger_mps)
                / max(self.config.speedbrake_full_mps - self.config.speedbrake_trigger_mps, 0.1),
                0.0,
                self.config.max_speedbrake_ratio,
            )
        else:
            speedbrake = 0.0
        overspeed_kt = overspeed_mps / KT_TO_MPS
        glideslope_guidance_dots, glideslope_source = self._glideslope_guidance_dots(state)
        above_profile = (
            reference.vertical_error_m < -self.config.high_energy_above_profile_margin_m
            or glideslope_guidance_dots > 0.5
        )
        if overspeed_kt > self.config.speed_priority_trigger_kt and not above_profile and state.vertical_speed_mps <= 2.0:
            speed_priority_pitch_max = self.config.speed_priority_pitch_max_deg
            speed_priority_pitch = clamp(
                self.config.speed_priority_pitch_min_deg
                + 0.08 * (overspeed_kt - self.config.speed_priority_trigger_kt),
                self.config.speed_priority_pitch_min_deg,
                speed_priority_pitch_max,
            )
            pitch_cmd = max(pitch_cmd, speed_priority_pitch)
        if (
            self.phase in {"INTERCEPT", "LOC_CAPTURE"}
            and overspeed_kt > self.config.overspeed_pitch_protect_trigger_kt
            and not above_profile
        ):
            protect_max_deg = self.config.overspeed_pitch_protect_max_deg
            protected_pitch = clamp(
                1.0 + 0.05 * (overspeed_kt - self.config.overspeed_pitch_protect_trigger_kt),
                1.0,
                protect_max_deg,
            )
            pitch_cmd = max(pitch_cmd, protected_pitch)
        if above_profile and overspeed_kt > self.config.speed_priority_trigger_kt:
            pitch_cmd = min(pitch_cmd, self.config.high_energy_descent_pitch_limit_deg)
        pitch_cmd = clamp(
            pitch_cmd
            - self.config.pitch_attitude_damping_gain * state.pitch_deg
            - self.config.pitch_rate_damping_gain * state.q_deg_s,
            -self.config.max_pitch_command_deg,
            self.config.max_pitch_command_deg,
        )
        flaps = self._flaps_command(state, dt_s)

        self.diagnostics = PidDiagnostics(
            glideslope_error=glideslope_guidance_dots,
            glideslope_source=glideslope_source,
            raw_glideslope_error=self._raw_ils_glideslope_dots(state),
            geometric_glideslope_error=self._geometric_glideslope_dots(state),
            speed_error_mps=speed_error,
            roll_heading_error_deg=heading_error,
        )
        command = ApproachCommand(
            pitch_cmd_deg=pitch_cmd,
            roll_cmd_deg=roll_cmd,
            throttle_norm=throttle,
            speedbrake_ratio=speedbrake,
            gear_cmd=1,
            flaps_cmd=flaps,
            mode=self.phase.lower(),
        )
        return self._smooth_command(command, dt_s)

    def _smooth_command(self, command: ApproachCommand, dt_s: float) -> ApproachCommand:
        last = self._last_command
        if last is None:
            self._last_command = command
            return command

        pitch = self._smooth_scalar(
            command.pitch_cmd_deg,
            last.pitch_cmd_deg,
            self.config.pitch_command_rate_limit_deg_s,
            dt_s,
        )
        roll = self._smooth_scalar(
            command.roll_cmd_deg,
            last.roll_cmd_deg,
            self.config.roll_command_rate_limit_deg_s,
            dt_s,
        )
        throttle = self._smooth_scalar(
            command.throttle_norm,
            last.throttle_norm,
            self.config.throttle_rate_limit_per_s,
            dt_s,
        )
        speedbrake = self._smooth_scalar(
            command.speedbrake_ratio,
            last.speedbrake_ratio,
            self.config.speedbrake_rate_limit_per_s,
            dt_s,
        )
        smoothed = ApproachCommand(
            pitch_cmd_deg=pitch,
            roll_cmd_deg=roll,
            throttle_norm=clamp(throttle, self.config.throttle_min, self.config.throttle_max),
            speedbrake_ratio=clamp(speedbrake, 0.0, self.config.max_speedbrake_ratio),
            gear_cmd=command.gear_cmd,
            flaps_cmd=command.flaps_cmd,
            autothrottle_override=command.autothrottle_override,
            command_age_ms=command.command_age_ms,
            valid=command.valid,
            mode=command.mode,
        )
        self._last_command = smoothed
        return smoothed

    def _smooth_scalar(self, target: float, last: float, rate_limit: float, dt_s: float) -> float:
        value = target
        if math.isfinite(rate_limit) and rate_limit > 0.0 and rate_limit < 9998.0:
            max_delta = rate_limit * max(dt_s, self.config.min_dt_s)
            value = clamp(value, last - max_delta, last + max_delta)
        tau = self.config.command_filter_tau_s
        if math.isfinite(tau) and tau > 0.0:
            alpha = clamp(dt_s / (tau + dt_s), 0.0, 1.0)
            value = last + alpha * (value - last)
        return value

    def _flaps_command(self, state: ApproachState, dt_s: float) -> float:
        target = self.config.intercept_flaps_cmd
        ias_kt = state.indicated_airspeed_mps / KT_TO_MPS
        final_speed_gate_kt = state.vapp_kt + self.config.final_flaps_speed_margin_kt
        final_config_allowed = (
            state.distance_to_threshold_m <= self.config.final_flaps_deploy_distance_m
            and ias_kt <= final_speed_gate_kt
        )
        if final_config_allowed or self.phase == "TRACK_TO_THRESHOLD":
            target = self.config.final_flaps_cmd

        if self._last_flaps_cmd is None:
            self._last_flaps_cmd = clamp(target, 0.0, 1.0)

        max_step = max(self.config.flap_rate_limit_per_s, 0.001) * max(dt_s, self.config.min_dt_s)
        delta = clamp(target - self._last_flaps_cmd, -max_step, max_step)
        self._last_flaps_cmd = clamp(self._last_flaps_cmd + delta, 0.0, 1.0)
        if abs(self._last_flaps_cmd - target) <= max_step:
            self._last_flaps_cmd = target
        return self._last_flaps_cmd
