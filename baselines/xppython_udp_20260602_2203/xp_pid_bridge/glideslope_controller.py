from __future__ import annotations

import json
import math
import socket
import time
from dataclasses import dataclass
from pathlib import Path

from .packets import (
    CONTROL_VALID_AILERON,
    CONTROL_VALID_AIRBRAKE,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_THROTTLE_NORM,
    MSG_CONTROL_COMMAND,
    MSG_SIMULATOR_STATE,
    ControlCommand,
    SimulatorState,
    clamp,
    pack_packet,
    unpack_packet,
)
from .pid import PID, PidConfig


@dataclass(slots=True)
class ControllerConfig:
    state_bind_ip: str
    state_bind_port: int
    command_target_ip: str
    command_target_port: int
    send_commands: bool
    console_rate_hz: float
    source_id: int
    min_dt_s: float
    max_dt_s: float
    lateral_heading_gain: float
    localizer_intercept_deg_per_dot: float
    max_intercept_angle_deg: float
    roll_heading_gain: float
    max_pitch_command_deg: float
    approach_pitch_base_deg: float
    glideslope_nominal_deg: float
    glideslope_vs_error_gain_mps_per_dot: float
    glideslope_vs_gain: float
    max_glideslope_climb_mps: float
    max_glideslope_descent_mps: float
    pitch_attitude_damping_gain: float
    pitch_rate_damping_gain: float
    max_roll_command_deg: float
    speed_target_mps: float
    speed_base_throttle: float
    throttle_min: float
    throttle_max: float
    altitude_priority_error_m: float
    altitude_priority_min_throttle: float
    low_ias_guard_mps: float
    low_ias_guard_min_groundspeed_mps: float
    low_ias_guard_min_throttle: float
    low_ias_guard_min_pitch_deg: float
    speedbrake_trigger_mps: float
    speedbrake_full_mps: float
    max_airbrake_cmd_mm: float
    intercept_altitude_m: float
    geometric_glideslope_enabled: bool
    runway_elevation_m: float
    threshold_crossing_height_m: float
    geometric_profile_start_distance_m: float
    geometric_profile_vs_gain: float
    geometric_profile_vs_correction_limit_mps: float
    geometric_profile_ils_blend: float
    final_below_profile_guard_distance_m: float
    final_below_profile_guard_error_m: float
    final_below_profile_min_vs_mps: float
    intercept_geometric_glideslope_arm_m: float
    intercept_glideslope_arm_dots: float
    intercept_localizer_arm_dots: float
    intercept_heading_arm_deg: float
    intercept_lateral_arm_m: float
    intercept_max_distance_m: float
    altitude_hold_kp: float
    altitude_hold_vs_gain: float
    flare_enabled: bool
    flare_radio_altitude_m: float
    flare_touchdown_radio_altitude_m: float
    flare_initial_vs_mps: float
    flare_touchdown_vs_mps: float
    flare_vs_gain: float
    flare_pitch_base_deg: float
    flare_max_pitch_command_deg: float
    rollout_pitch_command_deg: float
    rollout_airbrake_cmd_mm: float
    wow_valid_radio_altitude_m: float
    glideslope: PidConfig
    localizer: PidConfig
    speed: PidConfig


def angle_diff_deg(angle: float, reference: float) -> float:
    return (angle - reference + 180.0) % 360.0 - 180.0


def _pid_config(raw: dict) -> PidConfig:
    return PidConfig(
        kp=float(raw["kp"]),
        ki=float(raw["ki"]),
        kd=float(raw["kd"]),
        output_min=float(raw["output_min"]),
        output_max=float(raw["output_max"]),
        integrator_min=float(raw["integrator_min"]),
        integrator_max=float(raw["integrator_max"]),
        derivative_tau_s=float(raw.get("derivative_tau_s", 0.15)),
        error_sign=float(raw.get("error_sign", 1.0)),
    )


def load_config(path: str | Path) -> ControllerConfig:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    udp = raw["udp"]
    pid = raw["pid"]
    return ControllerConfig(
        state_bind_ip=str(udp.get("state_bind_ip", "0.0.0.0")),
        state_bind_port=int(udp.get("state_bind_port", 50001)),
        command_target_ip=str(udp.get("command_target_ip", "127.0.0.1")),
        command_target_port=int(udp.get("command_target_port", 50000)),
        send_commands=bool(raw.get("send_commands", False)),
        console_rate_hz=float(raw.get("console_rate_hz", 2.0)),
        source_id=int(raw.get("source_id", 0xC0DE0002)),
        min_dt_s=float(raw.get("min_dt_s", 0.005)),
        max_dt_s=float(raw.get("max_dt_s", 0.2)),
        lateral_heading_gain=float(raw.get("lateral_heading_gain", -0.35)),
        localizer_intercept_deg_per_dot=float(raw.get("localizer_intercept_deg_per_dot", 8.0)),
        max_intercept_angle_deg=float(raw.get("max_intercept_angle_deg", 25.0)),
        roll_heading_gain=float(raw.get("roll_heading_gain", 0.55)),
        max_pitch_command_deg=float(raw.get("max_pitch_command_deg", 8.0)),
        approach_pitch_base_deg=float(raw.get("approach_pitch_base_deg", 0.0)),
        glideslope_nominal_deg=float(raw.get("glideslope_nominal_deg", 3.0)),
        glideslope_vs_error_gain_mps_per_dot=float(raw.get("glideslope_vs_error_gain_mps_per_dot", 1.6)),
        glideslope_vs_gain=float(raw.get("glideslope_vs_gain", 0.75)),
        max_glideslope_climb_mps=float(raw.get("max_glideslope_climb_mps", 0.5)),
        max_glideslope_descent_mps=float(raw.get("max_glideslope_descent_mps", 6.0)),
        pitch_attitude_damping_gain=float(raw.get("pitch_attitude_damping_gain", 0.35)),
        pitch_rate_damping_gain=float(raw.get("pitch_rate_damping_gain", 0.12)),
        max_roll_command_deg=float(raw.get("max_roll_command_deg", 12.0)),
        speed_target_mps=float(raw.get("speed_target_mps", 72.0)),
        speed_base_throttle=float(raw.get("speed_base_throttle", 0.28)),
        throttle_min=float(raw.get("throttle_min", 0.02)),
        throttle_max=float(raw.get("throttle_max", 0.85)),
        altitude_priority_error_m=float(raw.get("altitude_priority_error_m", 40.0)),
        altitude_priority_min_throttle=float(raw.get("altitude_priority_min_throttle", 0.28)),
        low_ias_guard_mps=float(raw.get("low_ias_guard_mps", 0.0)),
        low_ias_guard_min_groundspeed_mps=float(raw.get("low_ias_guard_min_groundspeed_mps", 45.0)),
        low_ias_guard_min_throttle=float(raw.get("low_ias_guard_min_throttle", 0.32)),
        low_ias_guard_min_pitch_deg=float(raw.get("low_ias_guard_min_pitch_deg", 1.5)),
        speedbrake_trigger_mps=float(raw.get("speedbrake_trigger_mps", 6.0)),
        speedbrake_full_mps=float(raw.get("speedbrake_full_mps", 20.0)),
        max_airbrake_cmd_mm=float(raw.get("max_airbrake_cmd_mm", 38.0)),
        intercept_altitude_m=float(raw.get("intercept_altitude_m", 1372.0)),
        geometric_glideslope_enabled=bool(raw.get("geometric_glideslope_enabled", False)),
        runway_elevation_m=float(raw.get("runway_elevation_m", 630.0 * 0.3048)),
        threshold_crossing_height_m=float(raw.get("threshold_crossing_height_m", 50.0 * 0.3048)),
        geometric_profile_start_distance_m=float(raw.get("geometric_profile_start_distance_m", math.inf)),
        geometric_profile_vs_gain=float(raw.get("geometric_profile_vs_gain", 0.012)),
        geometric_profile_vs_correction_limit_mps=float(
            raw.get("geometric_profile_vs_correction_limit_mps", 3.0)
        ),
        geometric_profile_ils_blend=float(raw.get("geometric_profile_ils_blend", 1.0)),
        final_below_profile_guard_distance_m=float(raw.get("final_below_profile_guard_distance_m", 0.0)),
        final_below_profile_guard_error_m=float(raw.get("final_below_profile_guard_error_m", 15.0)),
        final_below_profile_min_vs_mps=float(raw.get("final_below_profile_min_vs_mps", 0.5)),
        intercept_geometric_glideslope_arm_m=float(raw.get("intercept_geometric_glideslope_arm_m", math.inf)),
        intercept_glideslope_arm_dots=float(raw.get("intercept_glideslope_arm_dots", 0.7)),
        intercept_localizer_arm_dots=float(raw.get("intercept_localizer_arm_dots", 0.7)),
        intercept_heading_arm_deg=float(raw.get("intercept_heading_arm_deg", 8.0)),
        intercept_lateral_arm_m=float(raw.get("intercept_lateral_arm_m", math.inf)),
        intercept_max_distance_m=float(raw.get("intercept_max_distance_m", math.inf)),
        altitude_hold_kp=float(raw.get("altitude_hold_kp", 0.015)),
        altitude_hold_vs_gain=float(raw.get("altitude_hold_vs_gain", 0.35)),
        flare_enabled=bool(raw.get("flare_enabled", True)),
        flare_radio_altitude_m=float(raw.get("flare_radio_altitude_m", 30.0)),
        flare_touchdown_radio_altitude_m=float(raw.get("flare_touchdown_radio_altitude_m", 3.0)),
        flare_initial_vs_mps=float(raw.get("flare_initial_vs_mps", -2.1)),
        flare_touchdown_vs_mps=float(raw.get("flare_touchdown_vs_mps", -0.7)),
        flare_vs_gain=float(raw.get("flare_vs_gain", 0.9)),
        flare_pitch_base_deg=float(raw.get("flare_pitch_base_deg", 1.0)),
        flare_max_pitch_command_deg=float(raw.get("flare_max_pitch_command_deg", 4.0)),
        rollout_pitch_command_deg=float(raw.get("rollout_pitch_command_deg", -1.0)),
        rollout_airbrake_cmd_mm=float(raw.get("rollout_airbrake_cmd_mm", 55.0)),
        wow_valid_radio_altitude_m=float(raw.get("wow_valid_radio_altitude_m", 25.0)),
        glideslope=_pid_config(pid["glideslope"]),
        localizer=_pid_config(pid["localizer"]),
        speed=_pid_config(pid["speed"]),
    )


class TwoPidApproachController:
    def __init__(self, config: ControllerConfig) -> None:
        self.config = config
        self.glideslope_pid = PID(config.glideslope)
        self.localizer_pid = PID(config.localizer)
        self.speed_pid = PID(config.speed)
        self.sequence = 0
        self._last_time = time.monotonic()
        self.phase = "INTERCEPT"
        self.last_guidance: dict[str, float | str] = {}

    def _geometric_profile(self, state: SimulatorState) -> tuple[bool, float, float, float, float]:
        if (
            not self.config.geometric_glideslope_enabled
            or not math.isfinite(state.distance_to_threshold_m)
            or state.distance_to_threshold_m > self.config.geometric_profile_start_distance_m
        ):
            return False, math.nan, math.nan, math.nan, math.nan
        distance_m = max(state.distance_to_threshold_m, 0.0)
        reference_altitude_m = (
            self.config.runway_elevation_m
            + self.config.threshold_crossing_height_m
            + distance_m * math.tan(math.radians(self.config.glideslope_nominal_deg))
        )
        altitude_error_m = reference_altitude_m - state.baro_altitude_m
        speed_for_path_mps = (
            state.ground_speed_mps
            if math.isfinite(state.ground_speed_mps) and state.ground_speed_mps > 20.0
            else state.indicated_airspeed_mps
        )
        nominal_descent_mps = -speed_for_path_mps * math.tan(math.radians(self.config.glideslope_nominal_deg))
        profile_correction_mps = clamp(
            self.config.geometric_profile_vs_gain * altitude_error_m,
            -self.config.geometric_profile_vs_correction_limit_mps,
            self.config.geometric_profile_vs_correction_limit_mps,
        )
        return True, reference_altitude_m, altitude_error_m, nominal_descent_mps, profile_correction_mps

    def _final_below_profile_guard_active(self, state: SimulatorState, altitude_error_m: float) -> bool:
        return (
            self.config.geometric_glideslope_enabled
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_below_profile_guard_distance_m
            and math.isfinite(altitude_error_m)
            and altitude_error_m >= self.config.final_below_profile_guard_error_m
        )

    def update(self, state: SimulatorState) -> ControlCommand:
        now = time.monotonic()
        dt_s = clamp(now - self._last_time, self.config.min_dt_s, self.config.max_dt_s)
        self._last_time = now

        valid_weight_on_wheels = bool(state.weight_on_wheels) and (
            not math.isfinite(state.radio_altitude_m)
            or state.radio_altitude_m <= self.config.wow_valid_radio_altitude_m
        )

        if valid_weight_on_wheels:
            self.phase = "ROLLOUT"
        elif (
            self.phase == "ROLLOUT"
            and math.isfinite(state.radio_altitude_m)
            and state.radio_altitude_m > max(self.config.flare_radio_altitude_m * 2.0, 80.0)
        ):
            self.phase = "INTERCEPT"
            self.glideslope_pid.reset()
            self.speed_pid.reset()

        (
            geometric_profile_ready,
            reference_altitude_m,
            geometric_altitude_error_m,
            nominal_profile_vs_mps,
            profile_vs_correction_mps,
        ) = self._geometric_profile(state)

        localizer_captured = (
            math.isfinite(state.localizer_deviation_dots)
            and abs(state.localizer_deviation_dots) <= self.config.intercept_localizer_arm_dots
            and abs(state.heading_error_deg) <= self.config.intercept_heading_arm_deg
            and (
                not math.isfinite(self.config.intercept_lateral_arm_m)
                or not math.isfinite(state.lateral_deviation_m)
                or abs(state.lateral_deviation_m) <= self.config.intercept_lateral_arm_m
            )
            and (
                not math.isfinite(self.config.intercept_max_distance_m)
                or not math.isfinite(state.distance_to_threshold_m)
                or state.distance_to_threshold_m <= self.config.intercept_max_distance_m
            )
        )
        geometric_glideslope_ready = (
            geometric_profile_ready
            and math.isfinite(geometric_altitude_error_m)
            and abs(geometric_altitude_error_m) <= self.config.intercept_geometric_glideslope_arm_m
        )
        glideslope_ready = (
            (
                math.isfinite(state.glideslope_deviation_dots)
                and abs(state.glideslope_deviation_dots) <= self.config.intercept_glideslope_arm_dots
            )
            or geometric_glideslope_ready
        )
        if self.phase == "INTERCEPT" and localizer_captured and glideslope_ready:
            self.phase = "APPROACH"
            self.glideslope_pid.reset()

        if (
            self.config.flare_enabled
            and self.phase == "APPROACH"
            and math.isfinite(state.radio_altitude_m)
            and state.radio_altitude_m <= self.config.flare_radio_altitude_m
        ):
            self.phase = "FLARE"

        altitude_error_m = (
            geometric_altitude_error_m
            if self.phase == "INTERCEPT" and geometric_profile_ready
            else self.config.intercept_altitude_m - state.baro_altitude_m
        )
        if self.phase == "INTERCEPT":
            if geometric_profile_ready:
                target_vs_mps = nominal_profile_vs_mps + profile_vs_correction_mps
                final_guard_active = self._final_below_profile_guard_active(state, geometric_altitude_error_m)
                if final_guard_active:
                    target_vs_mps = max(target_vs_mps, self.config.final_below_profile_min_vs_mps)
                vertical_speed_error_mps = target_vs_mps - state.vertical_speed_mps
                pitch_cmd_deg = clamp(
                    self.config.altitude_hold_kp * geometric_altitude_error_m
                    + self.config.altitude_hold_vs_gain * vertical_speed_error_mps,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                self.last_guidance = {
                    "vertical_guidance_mode": "intercept_geometric_glideslope",
                    "reference_altitude_m": reference_altitude_m,
                    "geometric_altitude_error_m": geometric_altitude_error_m,
                    "geometric_nominal_vs_mps": nominal_profile_vs_mps,
                    "geometric_target_vs_mps": target_vs_mps,
                    "geometric_vs_error_mps": vertical_speed_error_mps,
                    "final_below_profile_guard_active": float(final_guard_active),
                    "pitch_raw_cmd_deg": pitch_cmd_deg,
                }
            else:
                target_vs_mps = self.config.altitude_hold_kp * altitude_error_m
                pitch_cmd_deg = clamp(
                    target_vs_mps
                    - self.config.altitude_hold_vs_gain * state.vertical_speed_mps,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                self.last_guidance = {
                    "vertical_guidance_mode": "intercept_altitude_hold",
                    "intercept_altitude_error_m": altitude_error_m,
                    "intercept_target_vs_proxy_mps": target_vs_mps,
                    "pitch_raw_cmd_deg": pitch_cmd_deg,
                }
        elif self.phase == "ROLLOUT":
            final_guard_active = False
            pitch_cmd_deg = self.config.rollout_pitch_command_deg
            self.last_guidance = {
                "vertical_guidance_mode": "rollout",
                "reference_altitude_m": reference_altitude_m,
                "geometric_altitude_error_m": geometric_altitude_error_m,
                "final_below_profile_guard_active": 0.0,
                "pitch_raw_cmd_deg": pitch_cmd_deg,
            }
        elif self.phase == "FLARE":
            flare_start_m = max(self.config.flare_radio_altitude_m, 0.1)
            flare_end_m = clamp(self.config.flare_touchdown_radio_altitude_m, 0.0, flare_start_m - 0.1)
            flare_progress = clamp(
                (flare_start_m - max(state.radio_altitude_m, flare_end_m)) / max(flare_start_m - flare_end_m, 0.1),
                0.0,
                1.0,
            )
            target_vs_mps = (
                self.config.flare_initial_vs_mps
                + flare_progress * (self.config.flare_touchdown_vs_mps - self.config.flare_initial_vs_mps)
            )
            vertical_speed_error_mps = target_vs_mps - state.vertical_speed_mps
            pitch_cmd_deg = (
                self.config.flare_pitch_base_deg
                + self.config.flare_vs_gain * vertical_speed_error_mps
                - self.config.pitch_attitude_damping_gain * state.pitch_deg
                - self.config.pitch_rate_damping_gain * state.q_deg_s
            )
            pitch_cmd_deg = clamp(
                pitch_cmd_deg,
                -self.config.max_pitch_command_deg,
                self.config.flare_max_pitch_command_deg,
            )
            final_guard_active = False
            self.last_guidance = {
                "vertical_guidance_mode": "flare_vs_hold",
                "reference_altitude_m": reference_altitude_m,
                "geometric_altitude_error_m": geometric_altitude_error_m,
                "flare_progress": flare_progress,
                "flare_target_vs_mps": target_vs_mps,
                "flare_vs_error_mps": vertical_speed_error_mps,
                "final_below_profile_guard_active": 0.0,
                "pitch_raw_cmd_deg": pitch_cmd_deg,
            }
        else:
            speed_for_path_mps = (
                state.ground_speed_mps
                if math.isfinite(state.ground_speed_mps) and state.ground_speed_mps > 20.0
                else state.indicated_airspeed_mps
            )
            nominal_descent_mps = -speed_for_path_mps * math.tan(math.radians(self.config.glideslope_nominal_deg))
            ils_target_vs_mps = nominal_descent_mps - (
                self.config.glideslope_vs_error_gain_mps_per_dot * state.glideslope_deviation_dots
            )
            if geometric_profile_ready:
                geometric_target_vs_mps = nominal_profile_vs_mps + profile_vs_correction_mps
                ils_blend = clamp(self.config.geometric_profile_ils_blend, 0.0, 1.0)
                target_vs_mps = (ils_blend * ils_target_vs_mps) + ((1.0 - ils_blend) * geometric_target_vs_mps)
                vertical_guidance_mode = "glideslope_vs_hold_blended_geometry"
            else:
                target_vs_mps = ils_target_vs_mps
                vertical_guidance_mode = "glideslope_vs_hold"
            final_guard_active = self._final_below_profile_guard_active(state, geometric_altitude_error_m)
            if final_guard_active:
                target_vs_mps = max(target_vs_mps, self.config.final_below_profile_min_vs_mps)
                vertical_guidance_mode = f"{vertical_guidance_mode}_final_guard"
            pitch_cmd_deg = clamp(
                target_vs_mps,
                -self.config.max_glideslope_descent_mps,
                self.config.max_glideslope_climb_mps,
            )
            target_vs_mps = pitch_cmd_deg
            pitch_cmd_deg = (
                self.config.approach_pitch_base_deg
                + self.config.glideslope_vs_gain * (target_vs_mps - state.vertical_speed_mps)
                - self.config.pitch_attitude_damping_gain * state.pitch_deg
                - self.config.pitch_rate_damping_gain * state.q_deg_s
            )
            self.last_guidance = {
                "vertical_guidance_mode": vertical_guidance_mode,
                "reference_altitude_m": reference_altitude_m,
                "geometric_altitude_error_m": geometric_altitude_error_m,
                "glideslope_nominal_descent_mps": nominal_descent_mps,
                "glideslope_ils_target_vs_mps": ils_target_vs_mps,
                "glideslope_target_vs_mps": target_vs_mps,
                "glideslope_vs_error_mps": target_vs_mps - state.vertical_speed_mps,
                "final_below_profile_guard_active": float(final_guard_active),
                "glideslope_pitch_bias_deg": self.config.approach_pitch_base_deg,
                "glideslope_pitch_attitude_damping_deg": -self.config.pitch_attitude_damping_gain * state.pitch_deg,
                "glideslope_pitch_rate_damping_deg": -self.config.pitch_rate_damping_gain * state.q_deg_s,
                "pitch_raw_cmd_deg": pitch_cmd_deg,
            }

        intercept_angle = clamp(
            self.config.localizer_intercept_deg_per_dot * state.localizer_deviation_dots,
            -self.config.max_intercept_angle_deg,
            self.config.max_intercept_angle_deg,
        )
        target_heading_deg = (state.runway_heading_deg + intercept_angle) % 360.0
        target_heading_error_deg = angle_diff_deg(target_heading_deg, state.yaw_deg)
        roll_cmd_deg = clamp(
            self.config.roll_heading_gain * target_heading_error_deg,
            -self.config.max_roll_command_deg,
            self.config.max_roll_command_deg,
        )
        pitch_cmd_deg = clamp(
            pitch_cmd_deg,
            -self.config.max_pitch_command_deg,
            self.config.max_pitch_command_deg,
        )
        speed_feedback_mps = (
            state.indicated_airspeed_mps
            if math.isfinite(state.indicated_airspeed_mps) and state.indicated_airspeed_mps > 30.0
            else state.ground_speed_mps
        )
        speed_target_mps = self.config.speed_target_mps
        speed_error_mps = speed_target_mps - speed_feedback_mps
        throttle_cmd = clamp(
            self.config.speed_base_throttle + self.speed_pid.update(speed_error_mps, dt_s),
            self.config.throttle_min,
            self.config.throttle_max,
        )
        overspeed_mps = speed_feedback_mps - speed_target_mps
        altitude_priority = (
            self.phase == "INTERCEPT"
            and math.isfinite(altitude_error_m)
            and altitude_error_m > self.config.altitude_priority_error_m
            and (not math.isfinite(overspeed_mps) or overspeed_mps <= self.config.speedbrake_trigger_mps)
        )
        if altitude_priority:
            throttle_cmd = max(
                throttle_cmd,
                clamp(self.config.altitude_priority_min_throttle, self.config.throttle_min, self.config.throttle_max),
            )
        low_ias_guard_active = (
            self.phase == "INTERCEPT"
            and not valid_weight_on_wheels
            and self.config.low_ias_guard_mps > 0.0
            and math.isfinite(state.indicated_airspeed_mps)
            and state.indicated_airspeed_mps < self.config.low_ias_guard_mps
            and math.isfinite(state.ground_speed_mps)
            and state.ground_speed_mps >= self.config.low_ias_guard_min_groundspeed_mps
        )
        if low_ias_guard_active:
            throttle_cmd = max(
                throttle_cmd,
                clamp(self.config.low_ias_guard_min_throttle, self.config.throttle_min, self.config.throttle_max),
            )
            pitch_cmd_deg = max(pitch_cmd_deg, self.config.low_ias_guard_min_pitch_deg)
            self.last_guidance["low_ias_guard_active"] = 1.0
        else:
            self.last_guidance["low_ias_guard_active"] = 0.0
        if overspeed_mps > self.config.speedbrake_trigger_mps and not altitude_priority:
            speedbrake_ratio = clamp(
                (overspeed_mps - self.config.speedbrake_trigger_mps)
                / max(self.config.speedbrake_full_mps - self.config.speedbrake_trigger_mps, 0.1),
                0.0,
                1.0,
            )
            airbrake_cmd_mm = self.config.max_airbrake_cmd_mm * speedbrake_ratio
        else:
            airbrake_cmd_mm = 0.0

        if low_ias_guard_active:
            airbrake_cmd_mm = 0.0

        if bool(float(self.last_guidance.get("final_below_profile_guard_active", 0.0))):
            airbrake_cmd_mm = 0.0

        if self.phase == "FLARE":
            throttle_cmd = self.config.throttle_min
            airbrake_cmd_mm = 0.0
        elif self.phase == "ROLLOUT":
            throttle_cmd = 0.0
            airbrake_cmd_mm = self.config.rollout_airbrake_cmd_mm

        if not math.isfinite(state.glideslope_deviation_dots) and not geometric_profile_ready:
            pitch_cmd_deg = math.nan
        if not math.isfinite(state.localizer_deviation_dots):
            roll_cmd_deg = math.nan
        if not math.isfinite(speed_feedback_mps):
            throttle_cmd = math.nan
            airbrake_cmd_mm = math.nan

        return ControlCommand(
            control_valid_mask=(
                CONTROL_VALID_ELEVATOR
                | CONTROL_VALID_AILERON
                | CONTROL_VALID_THROTTLE_NORM
                | CONTROL_VALID_AIRBRAKE
            ),
            control_mode=1,
            elevator_cmd_g=pitch_cmd_deg,
            aileron_cmd_deg=roll_cmd_deg,
            throttle_left_norm=throttle_cmd,
            throttle_right_norm=throttle_cmd,
            airbrake_cmd_mm=airbrake_cmd_mm,
        )

    def next_packet(self, command: ControlCommand) -> bytes:
        self.sequence += 1
        return pack_packet(
            MSG_CONTROL_COMMAND,
            command.pack_payload(),
            self.sequence,
            self.config.source_id,
        )


def run_controller(config_path: str | Path) -> None:
    config = load_config(config_path)
    controller = TwoPidApproachController(config)

    state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    state_sock.bind((config.state_bind_ip, config.state_bind_port))
    state_sock.settimeout(1.0)

    command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (config.command_target_ip, config.command_target_port)
    last_print_time = 0.0
    print_interval_s = 1.0 / max(config.console_rate_hz, 0.1)

    print(
        f"Listening for SimulatorStatePacket on {config.state_bind_ip}:{config.state_bind_port}; "
        f"commands {'enabled' if config.send_commands else 'disabled'} -> {target[0]}:{target[1]}"
    )

    while True:
        try:
            packet, addr = state_sock.recvfrom(2048)
            message_type, sequence, _source_id, payload = unpack_packet(packet)
            if message_type != MSG_SIMULATOR_STATE:
                continue
            state = SimulatorState.from_payload(payload)
            command = controller.update(state)
            now = time.monotonic()
            if now - last_print_time >= print_interval_s:
                last_print_time = now
                print(
                    "seq={seq:06d} phase={phase} src={src} vdef={vdef:+.3f} hdef={hdef:+.3f} "
                    "pitch_cmd={pitch:+.3f} roll_cmd={roll:+.3f} thr={thr:.2f} airbr={airbr:.1f} "
                    "sbr_cmd={sbr:.2f} "
                    "vg={vg} fg={fg:.0f} lig={lig:.0f} ref={ref:.0f}m gerr={gerr:+.0f}m "
                    "ra={ra:.1f}m baro={baro:.1f}m ias={ias:.1f}m/s gs={gs:.1f}m/s vs={vs:+.1f}m/s "
                    "pitch={pitch_actual:+.1f} roll={roll_actual:+.1f} "
                    "hdg={hdg:.1f} hdg_err={hdg_err:+.1f} wow={wow} lat={lat:.5f} lon={lon:.5f} dist={dist:.1f}m".format(
                        seq=sequence,
                        phase=controller.phase,
                        src=f"{addr[0]}:{addr[1]}",
                        vdef=state.glideslope_deviation_dots,
                        hdef=state.localizer_deviation_dots,
                        pitch=command.elevator_cmd_g,
                        roll=command.aileron_cmd_deg,
                        thr=command.throttle_left_norm,
                        airbr=command.airbrake_cmd_mm,
                        sbr=command.airbrake_cmd_mm / 55.0 if math.isfinite(command.airbrake_cmd_mm) else math.nan,
                        vg=controller.last_guidance.get("vertical_guidance_mode", "-"),
                        fg=float(controller.last_guidance.get("final_below_profile_guard_active", 0.0)),
                        lig=float(controller.last_guidance.get("low_ias_guard_active", 0.0)),
                        ref=float(controller.last_guidance.get("reference_altitude_m", math.nan)),
                        gerr=float(controller.last_guidance.get("geometric_altitude_error_m", math.nan)),
                        ra=state.radio_altitude_m,
                        baro=state.baro_altitude_m,
                        ias=state.indicated_airspeed_mps,
                        gs=state.ground_speed_mps,
                        vs=state.vertical_speed_mps,
                        pitch_actual=state.pitch_deg,
                        roll_actual=state.roll_deg,
                        hdg=state.yaw_deg,
                        hdg_err=state.heading_error_deg,
                        wow=state.weight_on_wheels,
                        lat=state.latitude_deg,
                        lon=state.longitude_deg,
                        dist=state.distance_to_threshold_m,
                    )
                )
            if config.send_commands:
                command_sock.sendto(controller.next_packet(command), target)
        except KeyboardInterrupt:
            break
        except socket.timeout:
            print("waiting for X-Plane telemetry...")
        except Exception as exc:
            print(f"controller warning: {exc}")
