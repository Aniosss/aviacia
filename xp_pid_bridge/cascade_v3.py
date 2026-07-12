from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from .approach import KT_TO_MPS, angle_diff_deg, clamp
from .contracts import ApproachCommand, ApproachState, ReferenceState, ScenarioConfig
from .glideslope_controller import ControllerConfig
from .legacy_xpcx import legacy_flaps_command, managed_speed_target_mps, prefinal_vertical_reference_altitude_m
from .packets import (
    CONTROL_VALID_AILERON,
    CONTROL_VALID_AIRBRAKE,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_THROTTLE_NORM,
    ControlCommand,
)
from .pid import PID


@dataclass(slots=True)
class CascadeV3Config:
    loc_capture_lateral_m: float = 180.0
    loc_capture_heading_deg: float = 9.0
    loc_capture_dots: float = 0.9
    gs_capture_dots: float = 0.8
    gs_capture_distance_m: float = 17000.0
    gs_arm_distance_m: float = 22000.0
    gs_arm_hold_min_dots: float = 0.02
    gs_arm_climb_gain_mps_per_dot: float = 1.2
    threshold_hold_distance_m: float = 1200.0
    lateral_lookahead_ratio: float = 0.22
    lateral_lookahead_min_m: float = 1200.0
    lateral_lookahead_max_m: float = 3200.0
    lateral_sign: float = -1.0
    max_track_correction_deg: float = 14.0
    intercept_min_correction_deg: float = 10.0
    intercept_min_loc_dots: float = 0.25
    localizer_trim_deg_per_dot: float = 1.0
    localizer_trim_max_deg: float = 2.0
    course_lock_start_m: float = 3500.0
    course_lock_end_m: float = 700.0
    track_gain: float = 0.70
    roll_damping: float = 0.44
    roll_rate_damping: float = 0.20
    max_intercept_bank_deg: float = 8.0
    max_final_bank_deg: float = 6.0
    roll_command_rate_deg_s: float = 2.5
    gs_prefinal_protection_distance_m: float = 22000.0
    gs_prefinal_protection_min_dots: float = 0.05
    gs_vs_error_gain_mps_per_dot: float = 3.0
    platform_hold_until_gs_track: bool = True
    platform_max_descent_mps: float = 0.8
    vertical_error_gain_mps_per_m: float = 0.025
    vs_gain: float = 0.62
    pitch_attitude_damping: float = 0.30
    pitch_rate_damping: float = 0.30
    pitch_base_deg: float = 0.2
    max_pitch_deg: float = 6.0
    pitch_command_rate_deg_s: float = 1.2
    max_descent_mps: float = 5.8
    max_climb_mps: float = 1.2
    throttle_base: float = 0.12
    throttle_flap_gain: float = 0.10
    throttle_gear_gain: float = 0.03
    throttle_descent_relief: float = -0.03
    throttle_rate_per_s: float = 0.07
    speedbrake_trigger_kt: float = 12.0
    speedbrake_full_kt: float = 28.0
    speedbrake_rate_per_s: float = 0.15
    phase_flaps_enabled: bool = True
    intercept_flaps_ratio: float = 0.25
    gs_arm_flaps_ratio: float = 0.50
    glideslope_flaps_ratio: float = 0.75
    final_flaps_ratio: float = 1.0
    final_flaps_distance_m: float = 6500.0

    @classmethod
    def from_plugin(cls, plugin_config: dict[str, Any]) -> "CascadeV3Config":
        prefix = "v3_"
        values: dict[str, Any] = {}
        for field in cls.__dataclass_fields__.values():
            key = prefix + field.name
            if key in plugin_config:
                values[field.name] = type(getattr(cls(), field.name))(plugin_config[key])
        return cls(**values)


class _RateLimiter:
    def __init__(self) -> None:
        self.value: float | None = None
        self.time_s: float | None = None

    def apply(self, target: float, now_s: float, rate_abs: float, initial: float) -> tuple[float, float]:
        if self.value is None or self.time_s is None:
            self.value = initial
            self.time_s = now_s
        dt_s = clamp(now_s - self.time_s, 0.05, 1.5)
        step = max(rate_abs, 0.001) * dt_s
        value = clamp(target, self.value - step, self.value + step)
        self.value = value
        self.time_s = now_s
        return value, dt_s


class CascadeV3ApproachController:
    def __init__(self, config: ControllerConfig, plugin_config: dict[str, Any], scenario: ScenarioConfig) -> None:
        self.config = config
        self.plugin_config = plugin_config
        self.scenario = scenario
        self.v3 = CascadeV3Config.from_plugin(plugin_config)
        self.speed_pid = PID(config.speed)
        self.phase = "INTERCEPT_ARC"
        self._roll_limiter = _RateLimiter()
        self._pitch_limiter = _RateLimiter()
        self._throttle_limiter = _RateLimiter()
        self._speedbrake_limiter = _RateLimiter()
        self._platform_altitude_m: float | None = None
        self._last_energy_time_s: float | None = None

    def update(
        self,
        state: ApproachState,
    ) -> tuple[ControlCommand, ApproachCommand, ReferenceState, dict[str, Any]]:
        speed_target_mps = managed_speed_target_mps(self.phase, state, self.plugin_config)
        if not math.isfinite(speed_target_mps):
            speed_target_mps = state.vapp_mps if math.isfinite(state.vapp_mps) else self.config.speed_target_mps
        if self._platform_altitude_m is None and math.isfinite(state.altitude_m):
            self._platform_altitude_m = state.altitude_m

        phase_gate = self._phase_gate(state)
        self._update_phase(phase_gate, state)
        flap_cmd = self._flaps_command(state)

        roll_cmd_deg, lateral_diag = self._lateral_command(state)
        pitch_cmd_deg, vertical_diag, reference_altitude_m = self._vertical_command(state)
        throttle_norm, speedbrake_ratio, energy_diag = self._energy_command(state, speed_target_mps, flap_cmd)

        command = ApproachCommand(
            pitch_cmd_deg=pitch_cmd_deg,
            roll_cmd_deg=roll_cmd_deg,
            throttle_norm=throttle_norm,
            speedbrake_ratio=speedbrake_ratio,
            gear_cmd=1,
            flaps_cmd=flap_cmd,
            autothrottle_override=True,
            valid=True,
            mode="cascade_v3",
        )
        legacy_command = ControlCommand(
            control_valid_mask=(
                CONTROL_VALID_ELEVATOR
                | CONTROL_VALID_AILERON
                | CONTROL_VALID_THROTTLE_NORM
                | CONTROL_VALID_AIRBRAKE
            ),
            control_mode=1,
            elevator_cmd_g=command.pitch_cmd_deg,
            aileron_cmd_deg=command.roll_cmd_deg,
            throttle_left_norm=command.throttle_norm,
            throttle_right_norm=command.throttle_norm,
            airbrake_cmd_mm=command.speedbrake_ratio * 55.0,
        )
        reference = ReferenceState(
            phase=self.phase,
            target_heading_deg=float(lateral_diag["v3_target_track_deg"]),
            reference_altitude_m=reference_altitude_m,
            vertical_error_m=reference_altitude_m - state.altitude_m,
            lateral_error_m=-state.lateral_deviation_m,
            vapp_mps=speed_target_mps,
            stabilized=self.phase in {"GLIDESLOPE_TRACK", "THRESHOLD_HOLD"} and not phase_gate["failed"],
            abort_reason=None,
        )
        diagnostics = {
            "controller_mode": "cascade_v3",
            "phase_gate_failed": list(phase_gate["failed"]),
            "localizer_captured": phase_gate["localizer_captured"],
            "glideslope_ready": phase_gate["glideslope_ready"],
            "phase_gate_localizer_dots_ok": phase_gate["localizer_dots_ok"],
            "phase_gate_heading_ok": phase_gate["heading_ok"],
            "phase_gate_lateral_ok": phase_gate["lateral_ok"],
            "phase_gate_distance_ok": phase_gate["distance_ok"],
            "phase_gate_glideslope_ok": phase_gate["glideslope_ok"],
            "managed_speed_target_mps": speed_target_mps,
            "managed_speed_target_kt": speed_target_mps / KT_TO_MPS,
            "state_vapp_kt": state.vapp_kt,
            "legacy_command": {
                "elevator_cmd_g": legacy_command.elevator_cmd_g,
                "aileron_cmd_deg": legacy_command.aileron_cmd_deg,
                "throttle_left_norm": legacy_command.throttle_left_norm,
                "throttle_right_norm": legacy_command.throttle_right_norm,
                "airbrake_cmd_mm": legacy_command.airbrake_cmd_mm,
            },
            **lateral_diag,
            **vertical_diag,
            **energy_diag,
        }
        return legacy_command, command, reference, diagnostics

    def _phase_gate(self, state: ApproachState) -> dict[str, Any]:
        localizer_dots_ok = (
            math.isfinite(state.localizer_deviation_dots)
            and abs(state.localizer_deviation_dots) <= self.v3.loc_capture_dots
        )
        heading_ok = math.isfinite(state.heading_error_deg) and abs(state.heading_error_deg) <= self.v3.loc_capture_heading_deg
        lateral_ok = math.isfinite(state.lateral_deviation_m) and abs(state.lateral_deviation_m) <= self.v3.loc_capture_lateral_m
        distance_ok = math.isfinite(state.distance_to_threshold_m) and state.distance_to_threshold_m <= self.v3.gs_capture_distance_m
        glideslope_ok = (
            math.isfinite(state.glideslope_deviation_dots)
            and abs(state.glideslope_deviation_dots) <= self.v3.gs_capture_dots
        )
        failed = []
        if not localizer_dots_ok:
            failed.append("localizer")
        if not heading_ok:
            failed.append("heading")
        if not lateral_ok:
            failed.append("lateral")
        if not distance_ok:
            failed.append("distance")
        if not glideslope_ok:
            failed.append("glideslope")
        return {
            "localizer_captured": localizer_dots_ok and heading_ok and lateral_ok,
            "glideslope_ready": glideslope_ok,
            "localizer_dots_ok": localizer_dots_ok,
            "heading_ok": heading_ok,
            "lateral_ok": lateral_ok,
            "distance_ok": distance_ok,
            "glideslope_ok": glideslope_ok,
            "failed": tuple(failed),
        }

    def _update_phase(self, phase_gate: dict[str, Any], state: ApproachState) -> None:
        if self.phase == "INTERCEPT_ARC" and phase_gate["localizer_captured"]:
            self.phase = "LOCALIZER_TRACK"
        if (
            self.phase == "LOCALIZER_TRACK"
            and phase_gate["localizer_captured"]
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.v3.gs_arm_distance_m
        ):
            self.phase = "GS_ARM"
        if (
            self.phase == "GS_ARM"
            and phase_gate["localizer_dots_ok"]
            and phase_gate["heading_ok"]
            and phase_gate["glideslope_ready"]
            and phase_gate["distance_ok"]
        ):
            self.phase = "GLIDESLOPE_TRACK"
        if self.phase == "GLIDESLOPE_TRACK" and state.distance_to_threshold_m <= self.v3.threshold_hold_distance_m:
            self.phase = "THRESHOLD_HOLD"

    def _lateral_command(self, state: ApproachState) -> tuple[float, dict[str, float | str]]:
        distance_m = state.distance_to_threshold_m if math.isfinite(state.distance_to_threshold_m) else 12000.0
        lookahead_m = clamp(
            distance_m * self.v3.lateral_lookahead_ratio,
            self.v3.lateral_lookahead_min_m,
            self.v3.lateral_lookahead_max_m,
        )
        cross_track_deg = 0.0
        if math.isfinite(state.lateral_deviation_m):
            cross_track_deg = self.v3.lateral_sign * math.degrees(math.atan2(state.lateral_deviation_m, lookahead_m))
            cross_track_deg = clamp(cross_track_deg, -self.v3.max_track_correction_deg, self.v3.max_track_correction_deg)

        loc_trim_deg = 0.0
        if math.isfinite(state.localizer_deviation_dots):
            loc_trim_deg = clamp(
                self.v3.localizer_trim_deg_per_dot * state.localizer_deviation_dots,
                -self.v3.localizer_trim_max_deg,
                self.v3.localizer_trim_max_deg,
            )

        if distance_m <= self.v3.course_lock_end_m:
            course_weight = 0.0
        elif distance_m >= self.v3.course_lock_start_m:
            course_weight = 1.0
        else:
            span = max(self.v3.course_lock_start_m - self.v3.course_lock_end_m, 1.0)
            course_weight = (distance_m - self.v3.course_lock_end_m) / span
        correction_deg = course_weight * (cross_track_deg + loc_trim_deg)
        needs_intercept_angle = (
            self.phase in {"INTERCEPT_ARC", "LOCALIZER_TRACK", "GS_ARM", "GLIDESLOPE_TRACK"}
            and course_weight > 0.95
            and (
                (
                    math.isfinite(state.lateral_deviation_m)
                    and abs(state.lateral_deviation_m) > self.v3.loc_capture_lateral_m
                )
                or (
                    math.isfinite(state.localizer_deviation_dots)
                    and abs(state.localizer_deviation_dots) > self.v3.intercept_min_loc_dots
                )
            )
        )
        if needs_intercept_angle and abs(correction_deg) > 0.1:
            correction_deg = math.copysign(
                min(
                    max(abs(correction_deg), self.v3.intercept_min_correction_deg),
                    self.v3.max_track_correction_deg,
                ),
                correction_deg,
            )
        target_track_deg = (state.runway_heading_deg + correction_deg) % 360.0
        track_error_deg = angle_diff_deg(target_track_deg, state.yaw_deg)
        max_bank_deg = self.v3.max_final_bank_deg if self.phase in {"GS_ARM", "GLIDESLOPE_TRACK", "THRESHOLD_HOLD"} else self.v3.max_intercept_bank_deg
        raw_roll_cmd_deg = clamp(
            self.v3.track_gain * track_error_deg
            - self.v3.roll_damping * state.roll_deg
            - self.v3.roll_rate_damping * state.p_deg_s,
            -max_bank_deg,
            max_bank_deg,
        )
        roll_cmd_deg, dt_s = self._roll_limiter.apply(
            raw_roll_cmd_deg,
            state.sim_time_s,
            self.v3.roll_command_rate_deg_s,
            initial=state.roll_deg,
        )
        return roll_cmd_deg, {
            "v3_lateral_mode": self.phase,
            "v3_lateral_lookahead_m": lookahead_m,
            "v3_cross_track_correction_deg": cross_track_deg,
            "v3_localizer_trim_deg": loc_trim_deg,
            "v3_course_lock_weight": course_weight,
            "v3_intercept_floor_active": float(needs_intercept_angle),
            "v3_target_track_deg": target_track_deg,
            "target_heading_error_deg": track_error_deg,
            "lateral_target_heading_deg": target_track_deg,
            "v3_raw_roll_cmd_deg": raw_roll_cmd_deg,
            "v3_roll_cmd_deg": roll_cmd_deg,
            "v3_roll_dt_s": dt_s,
        }

    def _vertical_command(self, state: ApproachState) -> tuple[float, dict[str, float | str], float]:
        if self.phase in {"INTERCEPT_ARC", "LOCALIZER_TRACK", "GS_ARM"}:
            reference_altitude_m, prefinal_diag = prefinal_vertical_reference_altitude_m(
                state,
                self.scenario,
                self.plugin_config,
            )
            altitude_error_m = reference_altitude_m - state.altitude_m
            speed_for_path_mps = state.ground_speed_mps if state.ground_speed_mps > 20.0 else state.indicated_airspeed_mps
            nominal_vs_mps = -speed_for_path_mps * math.tan(math.radians(self.scenario.approach.glideslope_deg))
            gs_arm_hold_active = (
                self.phase == "GS_ARM"
                and math.isfinite(state.glideslope_deviation_dots)
                and state.glideslope_deviation_dots >= self.v3.gs_arm_hold_min_dots
            )
            gs_prefinal_protection_active = (
                math.isfinite(state.glideslope_deviation_dots)
                and math.isfinite(state.distance_to_threshold_m)
                and state.distance_to_threshold_m <= self.v3.gs_prefinal_protection_distance_m
                and state.glideslope_deviation_dots >= self.v3.gs_prefinal_protection_min_dots
            )
            altitude_vs_correction_mps = self.v3.vertical_error_gain_mps_per_m * altitude_error_m
            if gs_arm_hold_active:
                target_vs_mps = clamp(
                    self.v3.gs_arm_climb_gain_mps_per_dot * state.glideslope_deviation_dots,
                    0.0,
                    self.v3.max_climb_mps,
                )
                vertical_mode = "gs_arm_hold_until_capture"
                vertical_error_source = "ils_gs_arm_hold"
            elif self.v3.platform_hold_until_gs_track and self._platform_altitude_m is not None:
                reference_altitude_m = self._platform_altitude_m
                altitude_error_m = reference_altitude_m - state.altitude_m
                altitude_vs_correction_mps = self.v3.vertical_error_gain_mps_per_m * altitude_error_m
                target_vs_mps = clamp(
                    altitude_vs_correction_mps,
                    -self.v3.platform_max_descent_mps,
                    self.v3.max_climb_mps,
                )
                prefinal_diag["platform_hold_altitude_m"] = reference_altitude_m
                vertical_mode = "platform_altitude_hold"
                vertical_error_source = "platform_hold"
            else:
                if gs_prefinal_protection_active:
                    altitude_vs_correction_mps = max(altitude_vs_correction_mps, 0.0)
                target_vs_mps = clamp(
                    nominal_vs_mps
                    + altitude_vs_correction_mps
                    + (
                        self.v3.gs_vs_error_gain_mps_per_dot * state.glideslope_deviation_dots
                        if gs_prefinal_protection_active
                        else 0.0
                    ),
                    -self.v3.max_descent_mps,
                    self.v3.max_climb_mps,
                )
                vertical_mode = "prefinal_glidepath_fpa"
                vertical_error_source = "ils_prefinal_protection" if gs_prefinal_protection_active else "geometry_prefinal"
        else:
            reference_altitude_m = state.reference_altitude_m
            altitude_error_m = reference_altitude_m - state.altitude_m
            speed_for_path_mps = state.ground_speed_mps if state.ground_speed_mps > 20.0 else state.indicated_airspeed_mps
            nominal_vs_mps = -speed_for_path_mps * math.tan(math.radians(self.scenario.approach.glideslope_deg))
            target_vs_mps = nominal_vs_mps
            if math.isfinite(state.glideslope_deviation_dots):
                target_vs_mps += self.v3.gs_vs_error_gain_mps_per_dot * state.glideslope_deviation_dots
                vertical_error_source = "ils_glideslope"
            elif math.isfinite(altitude_error_m):
                target_vs_mps += self.v3.vertical_error_gain_mps_per_m * altitude_error_m
                vertical_error_source = "geometry_backup"
            else:
                vertical_error_source = "nominal_path"
            target_vs_mps = clamp(target_vs_mps, -self.v3.max_descent_mps, self.v3.max_climb_mps)
            prefinal_diag = {}
            vertical_mode = "glideslope_vs_cascade"

        raw_pitch_cmd_deg = clamp(
            self.v3.pitch_base_deg
            + self.v3.vs_gain * (target_vs_mps - state.vertical_speed_mps)
            - self.v3.pitch_attitude_damping * state.pitch_deg
            - self.v3.pitch_rate_damping * state.q_deg_s,
            -self.v3.max_pitch_deg,
            self.v3.max_pitch_deg,
        )
        pitch_cmd_deg, dt_s = self._pitch_limiter.apply(
            raw_pitch_cmd_deg,
            state.sim_time_s,
            self.v3.pitch_command_rate_deg_s,
            initial=state.pitch_deg,
        )
        fpa_deg = math.degrees(math.atan2(state.vertical_speed_mps, max(state.ground_speed_mps, 1.0)))
        return pitch_cmd_deg, {
            "vertical_guidance_mode": vertical_mode,
            "v3_reference_altitude_m": reference_altitude_m,
            "v3_vertical_error_m": altitude_error_m,
            "v3_target_vs_mps": target_vs_mps,
            "v3_vertical_error_source": vertical_error_source,
            "v3_raw_pitch_cmd_deg": raw_pitch_cmd_deg,
            "v3_pitch_cmd_deg": pitch_cmd_deg,
            "v3_pitch_dt_s": dt_s,
            "v3_flight_path_angle_deg": fpa_deg,
            "glideslope_error": state.glideslope_deviation_dots,
            "geometric_glideslope_error": state.glideslope_deviation_dots,
            **prefinal_diag,
        }, reference_altitude_m

    def _energy_command(self, state: ApproachState, speed_target_mps: float, flap_cmd: float) -> tuple[float, float, dict[str, float]]:
        speed_feedback_mps = state.indicated_airspeed_mps if state.indicated_airspeed_mps > 30.0 else state.ground_speed_mps
        speed_error_mps = speed_target_mps - speed_feedback_mps
        if self._last_energy_time_s is None or not math.isfinite(state.sim_time_s):
            pid_dt_s = 0.05
        else:
            pid_dt_s = clamp(state.sim_time_s - self._last_energy_time_s, 0.005, 0.2)
        if math.isfinite(state.sim_time_s):
            self._last_energy_time_s = state.sim_time_s
        feed_forward = (
            self.v3.throttle_base
            + self.v3.throttle_flap_gain * clamp(flap_cmd, 0.0, 1.0)
            + (self.v3.throttle_gear_gain if state.gear_down else 0.0)
            + self.v3.throttle_descent_relief
        )
        speed_pid_output = self.speed_pid.update(
            speed_error_mps,
            pid_dt_s,
            measurement=speed_feedback_mps if self.config.speed.derivative_on_measurement else None,
        )
        raw_throttle_norm = clamp(
            feed_forward + speed_pid_output,
            self.config.throttle_min,
            self.config.throttle_max,
        )
        throttle_norm, throttle_dt_s = self._throttle_limiter.apply(
            raw_throttle_norm,
            state.sim_time_s,
            self.v3.throttle_rate_per_s,
            initial=state.throttle_norm,
        )
        self.speed_pid.track(
            throttle_norm - feed_forward,
            throttle_dt_s,
            commanded_output=speed_pid_output,
        )
        overspeed_kt = max((speed_feedback_mps - speed_target_mps) / KT_TO_MPS, 0.0)
        if overspeed_kt <= self.v3.speedbrake_trigger_kt:
            raw_speedbrake_ratio = 0.0
        else:
            raw_speedbrake_ratio = clamp(
                (overspeed_kt - self.v3.speedbrake_trigger_kt)
                / max(self.v3.speedbrake_full_kt - self.v3.speedbrake_trigger_kt, 1.0),
                0.0,
                self.plugin_config.get("max_speedbrake_ratio", 0.65),
            )
        speedbrake_ratio, speedbrake_dt_s = self._speedbrake_limiter.apply(
            raw_speedbrake_ratio,
            state.sim_time_s,
            self.v3.speedbrake_rate_per_s,
            initial=state.speedbrake_ratio,
        )
        return throttle_norm, speedbrake_ratio, {
            "v3_speed_feedback_mps": speed_feedback_mps,
            "v3_speed_error_mps": speed_error_mps,
            "speed_feedback_mps": speed_feedback_mps,
            "speed_error_mps": speed_error_mps,
            "speed_pid_output": speed_pid_output,
            "speed_pid_integral": self.speed_pid.integral,
            "speed_pid_derivative": self.speed_pid.derivative,
            "speed_pid_dt_s": pid_dt_s,
            "overspeed_mps": speed_feedback_mps - speed_target_mps,
            "v3_throttle_feed_forward": feed_forward,
            "v3_raw_throttle_norm": raw_throttle_norm,
            "v3_throttle_norm": throttle_norm,
            "v3_throttle_dt_s": throttle_dt_s,
            "v3_overspeed_kt": overspeed_kt,
            "v3_raw_speedbrake_ratio": raw_speedbrake_ratio,
            "v3_speedbrake_ratio": speedbrake_ratio,
            "v3_speedbrake_dt_s": speedbrake_dt_s,
            "flap_cmd": flap_cmd,
        }

    def _flaps_command(self, state: ApproachState) -> float:
        if self.v3.phase_flaps_enabled:
            distance_m = state.distance_to_threshold_m
            if self.phase in {"INTERCEPT_ARC", "LOCALIZER_TRACK"}:
                target = self.v3.intercept_flaps_ratio
            elif self.phase == "GS_ARM":
                target = self.v3.gs_arm_flaps_ratio
            elif math.isfinite(distance_m) and distance_m <= self.v3.final_flaps_distance_m:
                target = self.v3.final_flaps_ratio
            else:
                target = self.v3.glideslope_flaps_ratio
            return clamp(target, 0.0, 1.0)

        flap_cmd = legacy_flaps_command(state.indicated_airspeed_mps, self.plugin_config)
        if not math.isfinite(flap_cmd):
            flap_cmd = self.scenario.flaps_ratio
        return clamp(flap_cmd, 0.0, 1.0)
