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
    CONTROL_VALID_RUDDER,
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
    abort_on_unstable_approach: bool
    unstable_approach_timeout_s: float
    unstable_approach_max_radio_altitude_m: float
    unstable_approach_min_radio_altitude_m: float
    unstable_approach_max_lateral_m: float
    unstable_approach_max_heading_error_deg: float
    unstable_approach_max_geometric_error_m: float
    guidance_loss_timeout_s: float
    lateral_heading_gain: float
    localizer_lateral_sign: float
    localizer_intercept_deg_per_dot: float
    max_intercept_angle_deg: float
    geometric_lateral_enabled: bool
    geometric_lateral_min_abs_hdef_dots: float
    geometric_lateral_min_abs_lateral_m: float
    geometric_lateral_lookahead_ratio: float
    geometric_lateral_lookahead_min_m: float
    geometric_lateral_lookahead_max_m: float
    geometric_lateral_sign: float
    geometric_lateral_max_correction_deg: float
    geometric_lateral_localizer_trim_deg_per_dot: float
    geometric_lateral_localizer_trim_max_deg: float
    final_lateral_aimpoint_bias_m: float
    large_offset_lateral_enabled: bool
    large_offset_lateral_capture_m: float
    large_offset_lateral_release_m: float
    large_offset_lateral_release_heading_error_deg: float
    large_offset_lateral_release_localizer_dots: float
    large_offset_lateral_lookahead_ratio: float
    large_offset_lateral_lookahead_min_m: float
    large_offset_lateral_lookahead_max_m: float
    large_offset_lateral_max_correction_deg: float
    large_offset_lateral_roll_scale: float
    large_offset_lateral_overshoot_scale: float
    roll_heading_gain: float
    rudder_control_enabled: bool
    rudder_heading_gain: float
    rudder_yaw_rate_damping_gain: float
    max_rudder_command_deg: float
    max_rudder_command_rate_deg_s: float
    max_pitch_command_deg: float
    max_pitch_command_rate_deg_s: float
    approach_pitch_base_deg: float
    glideslope_nominal_deg: float
    glideslope_vertical_sign: float
    glideslope_vs_error_gain_mps_per_dot: float
    glideslope_vs_error_gain_near_mps_per_dot: float
    glideslope_vs_error_gain_far_distance_m: float
    glideslope_vs_error_gain_near_distance_m: float
    glideslope_vs_error_negative_gain_scale: float
    glideslope_error_deadband_dots: float
    glideslope_vs_error_correction_limit_mps: float
    glideslope_vs_gain: float
    glideslope_vs_gain_high_rate_start_mps: float
    glideslope_vs_gain_high_rate_full_mps: float
    glideslope_vs_gain_high_rate_min_scale: float
    max_glideslope_climb_mps: float
    max_glideslope_descent_mps: float
    pitch_attitude_damping_gain: float
    pitch_rate_damping_gain: float
    max_roll_command_deg: float
    max_roll_command_rate_deg_s: float
    final_lateral_relax_distance_m: float
    final_lateral_relax_lateral_m: float
    final_lateral_relax_hdef_dots: float
    final_lateral_relax_heading_error_deg: float
    final_lateral_relax_min_scale: float
    final_lateral_relax_max_roll_deg: float
    final_lateral_relax_max_roll_rate_deg_s: float
    final_course_hold_enabled: bool
    final_course_hold_distance_m: float
    final_course_hold_lateral_m: float
    final_course_hold_hdef_dots: float
    final_course_hold_heading_error_deg: float
    final_course_hold_lateral_gain_deg_per_m: float
    final_course_hold_heading_error_gain: float
    final_course_hold_localizer_gain_deg_per_dot: float
    final_course_hold_max_correction_deg: float
    final_course_hold_blend_weight: float
    final_course_hold_shape_start_distance_m: float
    final_course_hold_shape_full_distance_m: float
    final_course_hold_near_lateral_gain_deg_per_m: float
    final_course_hold_near_heading_error_gain: float
    final_course_hold_near_localizer_gain_deg_per_dot: float
    final_course_hold_near_max_correction_deg: float
    final_course_hold_near_blend_weight: float
    final_course_hold_preserve_converging_geometry: bool
    final_axis_convergence_enabled: bool
    final_axis_convergence_distance_m: float
    final_axis_convergence_min_lateral_m: float
    final_axis_convergence_max_lateral_m: float
    final_axis_convergence_heading_error_deg: float
    final_axis_convergence_gain_deg_per_m: float
    final_axis_convergence_max_correction_deg: float
    final_axis_convergence_min_correction_lateral_m: float
    final_axis_convergence_min_correction_deg: float
    final_axis_convergence_blend_weight: float
    final_axis_convergence_shape_start_distance_m: float
    final_axis_convergence_shape_full_distance_m: float
    final_axis_convergence_near_gain_deg_per_m: float
    final_axis_convergence_near_max_correction_deg: float
    final_axis_convergence_near_min_correction_deg: float
    final_axis_convergence_near_blend_weight: float
    final_axis_convergence_closure_boost_enabled: bool
    final_axis_convergence_closure_boost_min_lateral_m: float
    final_axis_convergence_closure_boost_max_heading_error_deg: float
    final_axis_convergence_closure_boost_min_rate_mps: float
    final_axis_convergence_closure_boost_min_allowed_rate_mps: float
    final_axis_convergence_closure_boost_deg: float
    final_axis_convergence_closure_boost_near_deg: float
    final_axis_convergence_heading_gate_override_distance_m: float
    final_axis_convergence_heading_gate_override_min_lateral_m: float
    final_axis_convergence_heading_gate_override_max_heading_error_deg: float
    final_axis_convergence_latch_enabled: bool
    final_axis_convergence_latch_capture_lateral_m: float
    final_axis_convergence_latch_capture_heading_error_deg: float
    final_axis_convergence_latch_release_lateral_m: float
    final_axis_convergence_latch_release_heading_error_deg: float
    final_axis_convergence_latch_suppress_drift: bool
    final_axis_convergence_latch_crossing_enabled: bool
    final_axis_convergence_latch_crossing_min_lateral_m: float
    final_axis_convergence_latch_crossing_max_lateral_m: float
    final_axis_convergence_latch_crossing_max_heading_error_deg: float
    final_axis_convergence_latch_crossing_release_lateral_m: float
    final_axis_convergence_latch_crossing_release_heading_error_deg: float
    final_axis_convergence_latched_max_correction_deg: float
    final_axis_convergence_latched_min_correction_deg: float
    final_axis_convergence_latched_blend_weight: float
    final_axis_convergence_suppress_drift_enabled: bool
    final_axis_convergence_suppress_drift_max_lateral_m: float
    final_axis_convergence_suppress_drift_max_heading_error_deg: float
    final_axis_hold_enabled: bool
    final_axis_hold_intercept_enabled: bool
    final_axis_hold_distance_m: float
    final_axis_hold_min_lateral_m: float
    final_axis_hold_near_centerline_enabled: bool
    final_axis_hold_near_centerline_max_lateral_m: float
    final_axis_hold_near_centerline_min_divergence_rate_mps: float
    final_axis_hold_near_centerline_max_correction_deg: float
    final_axis_hold_near_centerline_min_correction_deg: float
    final_axis_hold_near_centerline_blend_weight: float
    final_axis_hold_cross_track_convergence_enabled: bool
    final_axis_hold_cross_track_max_distance_m: float
    final_axis_hold_cross_track_min_lateral_m: float
    final_axis_hold_cross_track_max_heading_error_deg: float
    final_axis_hold_cross_track_min_closure_rate_mps: float
    final_axis_hold_cross_track_min_intercept_deg: float
    final_axis_hold_cross_track_max_intercept_deg: float
    final_axis_hold_cross_track_blend_weight: float
    final_axis_hold_cross_track_heading_damping_scale: float
    final_axis_hold_parallel_crab_enabled: bool
    final_axis_hold_parallel_crab_max_distance_m: float
    final_axis_hold_parallel_crab_min_lateral_m: float
    final_axis_hold_parallel_crab_max_heading_error_deg: float
    final_axis_hold_parallel_crab_min_closure_rate_mps: float
    final_axis_hold_parallel_crab_min_intercept_deg: float
    final_axis_hold_parallel_crab_max_intercept_deg: float
    final_axis_hold_parallel_crab_lateral_gain_deg_per_m: float
    final_axis_hold_parallel_crab_blend_weight: float
    final_axis_hold_max_lateral_m: float
    final_axis_hold_max_heading_error_deg: float
    final_axis_hold_min_closure_rate_mps: float
    final_axis_hold_lateral_gain_deg_per_m: float
    final_axis_hold_crosswind_gain_deg_per_mps: float
    final_axis_hold_heading_damping_gain: float
    final_axis_hold_max_correction_deg: float
    final_axis_hold_min_correction_deg: float
    final_axis_hold_blend_weight: float
    final_axis_hold_preserve_stronger_existing: bool
    final_axis_hold_suppress_drift_enabled: bool
    drift_compensation_enabled: bool
    drift_compensation_intercept_enabled: bool
    drift_compensation_distance_m: float
    drift_compensation_min_abs_lateral_m: float
    drift_compensation_max_abs_lateral_m: float
    drift_compensation_max_abs_heading_error_deg: float
    drift_compensation_min_abs_crosswind_mps: float
    drift_compensation_lateral_gain_deg_per_m: float
    drift_compensation_shape_start_distance_m: float
    drift_compensation_shape_full_distance_m: float
    drift_compensation_near_lateral_gain_deg_per_m: float
    drift_compensation_crosswind_gain_deg_per_mps: float
    drift_compensation_wind_triangle_enabled: bool
    drift_compensation_wind_triangle_scale: float
    drift_compensation_max_correction_deg: float
    drift_compensation_blend_weight: float
    drift_compensation_preserve_stronger_intercept: bool
    drift_compensation_preserve_geometric_intercept: bool
    drift_compensation_preserve_geometric_min_abs_lateral_m: float
    drift_compensation_preserve_geometric_max_intercept_deg: float
    drift_compensation_final_axis_feedforward_enabled: bool
    drift_compensation_final_axis_feedforward_weight: float
    final_pitch_relax_distance_m: float
    final_pitch_relax_abs_error_m: float
    final_pitch_relax_min_cmd_deg: float
    final_pitch_relax_max_cmd_deg: float
    final_pitch_relax_max_rate_deg_s: float
    speed_target_mps: float
    speed_base_throttle: float
    throttle_min: float
    throttle_max: float
    engine_asymmetry_throttle_compensation_enabled: bool
    engine_asymmetry_weak_engine: str
    engine_asymmetry_weak_engine_command_scale: float
    altitude_priority_error_m: float
    altitude_priority_min_throttle: float
    low_ias_guard_mps: float
    low_ias_guard_min_groundspeed_mps: float
    low_ias_guard_min_throttle: float
    low_ias_guard_min_pitch_deg: float
    approach_low_ias_guard_min_distance_m: float
    speedbrake_trigger_mps: float
    speedbrake_full_mps: float
    max_airbrake_cmd_mm: float
    above_profile_energy_guard_distance_m: float
    above_profile_energy_guard_error_m: float
    above_profile_energy_guard_min_vs_mps: float
    above_profile_energy_guard_min_ias_mps: float
    above_profile_energy_guard_max_throttle: float
    above_profile_energy_guard_airbrake_cmd_mm: float
    above_profile_energy_guard_pitch_ceiling_deg: float
    above_profile_energy_guard_max_pitch_rate_deg_s: float
    above_profile_energy_guard_require_ils_alignment: bool
    above_profile_energy_guard_lead_time_s: float
    above_profile_energy_guard_lead_error_m: float
    above_profile_energy_guard_lead_min_vs_mps: float
    above_profile_energy_guard_trend_alpha: float
    above_profile_capture_distance_m: float
    above_profile_capture_error_m: float
    above_profile_capture_min_vs_mps: float
    above_profile_capture_min_ias_mps: float
    above_profile_capture_target_vs_mps: float
    above_profile_capture_max_descent_mps: float
    above_profile_capture_max_throttle: float
    above_profile_capture_airbrake_cmd_mm: float
    above_profile_capture_pitch_ceiling_deg: float
    above_profile_energy_guard_use_unbiased_error: bool
    above_profile_capture_use_unbiased_error: bool
    real_profile_vs_damper_distance_m: float
    real_profile_vs_damper_min_error_m: float
    real_profile_vs_damper_max_error_m: float
    real_profile_vs_damper_min_ias_mps: float
    real_profile_vs_damper_activate_vs_mps: float
    real_profile_vs_damper_target_vs_mps: float
    real_profile_vs_damper_pitch_ceiling_deg: float
    real_profile_vs_damper_max_throttle: float
    real_profile_vs_damper_airbrake_cmd_mm: float
    intercept_altitude_m: float
    intercept_follow_geometric_glideslope: bool
    intercept_vertical_damping_enabled: bool
    geometric_glideslope_enabled: bool
    runway_elevation_m: float
    threshold_crossing_height_m: float
    geometric_profile_altitude_bias_m: float
    geometric_profile_start_distance_m: float
    geometric_profile_vs_gain: float
    geometric_profile_vs_correction_limit_mps: float
    geometric_profile_ils_blend: float
    final_below_profile_guard_distance_m: float
    final_below_profile_guard_error_m: float
    final_below_profile_min_vs_mps: float
    final_above_profile_guard_distance_m: float
    final_above_profile_guard_error_m: float
    final_above_profile_target_vs_mps: float
    intercept_geometric_glideslope_arm_m: float
    intercept_require_geometric_glideslope: bool
    intercept_capture_offset_m: float
    intercept_capture_auto_offset_enabled: bool
    intercept_capture_auto_offset_limit_m: float
    intercept_capture_auto_offset_min_abs_m: float
    intercept_capture_above_profile_capture_enabled: bool
    intercept_capture_above_profile_pitch_bias_deg: float
    intercept_capture_high_path_recovery_enabled: bool
    intercept_capture_high_path_recovery_apply_in_approach: bool
    intercept_capture_high_path_recovery_release_error_m: float
    intercept_capture_high_path_recovery_demand_start_error_m: float
    intercept_capture_high_path_recovery_target_vs_gain_per_m: float
    intercept_capture_high_path_recovery_max_extra_descent_mps: float
    intercept_capture_high_path_recovery_pitch_gain_deg_per_m: float
    intercept_capture_high_path_recovery_max_pitch_assist_deg: float
    intercept_capture_high_path_recovery_oversink_limit_mps: float
    intercept_capture_high_path_recovery_nose_down_rate_deg_s: float
    intercept_capture_high_path_recovery_approach_blend_distance_m: float
    intercept_capture_start_distance_m: float
    intercept_capture_release_distance_m: float
    intercept_approach_vertical_blend_distance_m: float
    intercept_capture_max_descent_mps: float
    intercept_capture_sink_guard_descent_mps: float
    intercept_capture_sink_guard_release_descent_mps: float
    intercept_capture_sink_guard_min_pitch_deg: float
    intercept_capture_sink_guard_pitch_rate_deg_s: float
    intercept_capture_sink_guard_dynamic_enabled: bool
    intercept_capture_sink_guard_recovery_gain_deg_per_mps: float
    intercept_capture_sink_guard_recovery_max_pitch_deg: float
    intercept_capture_sink_guard_recovery_pitch_rate_damping_gain: float
    intercept_capture_vs_lead_enabled: bool
    intercept_capture_vs_lead_time_s: float
    intercept_capture_vs_lead_max_correction_mps: float
    intercept_capture_sink_guard_above_line_margin_m: float
    intercept_capture_sink_guard_require_geometric_line: bool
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
    flare_max_distance_to_threshold_m: float
    rollout_pitch_command_deg: float
    rollout_airbrake_cmd_mm: float
    wow_valid_radio_altitude_m: float
    rollout_max_distance_before_threshold_m: float
    glideslope: PidConfig
    localizer: PidConfig
    speed: PidConfig
    startup_command_arm_distance_m: float | None = None
    startup_command_arm_distance_tolerance_m: float = 0.0
    startup_command_arm_hold_s: float = 0.0
    # Keep the bridge observation-only while another component is applying a
    # per-frame spawn initializer. Once this expires, the normal bounded
    # startup stabilizer may command until the handoff gate is satisfied.
    startup_command_inhibit_s: float = 0.0
    startup_command_stabilize_enabled: bool = False
    startup_command_stabilize_pitch_deg: float = 4.5
    startup_command_stabilize_throttle_norm: float = 0.25
    startup_command_stabilize_dynamic_enabled: bool = False
    startup_command_stabilize_target_vs_mps: float = -2.0
    startup_command_stabilize_vs_gain_deg_per_mps: float = 0.35
    startup_command_stabilize_pitch_rate_damping_gain: float = 0.12
    startup_command_stabilize_max_abs_pitch_rate_deg_s: float = math.inf
    startup_command_stabilize_overshoot_damping_gain: float = 0.0
    startup_command_stabilize_min_pitch_deg: float = -2.0
    startup_command_stabilize_max_pitch_deg: float = 8.0
    # During a fast post-teleport sink the command is a *pitch target*, not a
    # direct elevator deflection.  An anchor below the current attitude would
    # therefore drive the nose down exactly when the airframe still needs to
    # arrest its descent.  This optional floor retains a small, bounded
    # nose-up lead relative to the observed pitch until the sink is recovered.
    startup_command_stabilize_sink_pitch_floor_enabled: bool = False
    startup_command_stabilize_sink_pitch_floor_threshold_mps: float = 0.5
    startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps: float = 0.0
    startup_command_stabilize_sink_pitch_lead_max_deg: float = 0.0
    startup_command_stabilize_target_ias_mps: float = 0.0
    startup_command_stabilize_speed_throttle_gain: float = 0.0
    startup_command_stabilize_min_throttle_norm: float = 0.0
    startup_command_stabilize_max_throttle_norm: float = 1.0
    # Optional readiness gate before handing a freshly teleported aircraft to
    # the cascade. Defaults preserve the frozen profiles' timed handoff.
    startup_command_stabilize_handoff_min_ias_mps: float = 0.0
    startup_command_stabilize_handoff_max_abs_vs_mps: float = math.inf
    startup_command_stabilize_handoff_max_abs_pitch_deg: float = math.inf
    startup_command_stabilize_handoff_stable_s: float = 0.0
    # When the spawn is already well above the physical glidepath, a positive
    # startup pitch target can delay the necessary descent after handoff. This
    # optional cap changes only the rate-limiter seed, never the live PID law.
    startup_command_stabilize_high_path_handoff_error_m: float = 0.0
    startup_command_stabilize_high_path_handoff_max_pitch_seed_deg: float = 0.0
    # Disabled by default so a frozen profile preserves its existing startup
    # behavior. Fault profiles can use this bounded outer heading hold while
    # the full lateral cascade is deliberately disarmed after teleport.
    startup_command_stabilize_heading_gain: float = 0.0
    startup_command_stabilize_max_roll_deg: float = 0.0


def angle_diff_deg(angle: float, reference: float) -> float:
    return (angle - reference + 180.0) % 360.0 - 180.0


def _pid_config(
    raw: dict,
    *,
    derivative_on_measurement_default: bool = False,
    integrator_leak_tau_s_default: float | None = None,
    tracking_tau_s_default: float | None = None,
) -> PidConfig:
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
        derivative_on_measurement=bool(
            raw.get("derivative_on_measurement", derivative_on_measurement_default)
        ),
        integrator_leak_tau_s=(
            integrator_leak_tau_s_default
            if "integrator_leak_tau_s" not in raw
            else None
            if raw["integrator_leak_tau_s"] is None
            else float(raw["integrator_leak_tau_s"])
        ),
        tracking_tau_s=(
            tracking_tau_s_default
            if "tracking_tau_s" not in raw
            else None
            if raw["tracking_tau_s"] is None
            else float(raw["tracking_tau_s"])
        ),
    )


def load_config(path: str | Path) -> ControllerConfig:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    udp = raw["udp"]
    pid = raw["pid"]
    raw_startup_arm_distance_m = raw.get("startup_command_arm_distance_m")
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
        abort_on_unstable_approach=bool(raw.get("abort_on_unstable_approach", True)),
        unstable_approach_timeout_s=float(raw.get("unstable_approach_timeout_s", 2.0)),
        unstable_approach_max_radio_altitude_m=float(
            raw.get("unstable_approach_max_radio_altitude_m", 300.0)
        ),
        unstable_approach_min_radio_altitude_m=float(
            raw.get("unstable_approach_min_radio_altitude_m", 60.0)
        ),
        unstable_approach_max_lateral_m=float(raw.get("unstable_approach_max_lateral_m", 15.0)),
        unstable_approach_max_heading_error_deg=float(
            raw.get("unstable_approach_max_heading_error_deg", 3.0)
        ),
        unstable_approach_max_geometric_error_m=float(
            raw.get("unstable_approach_max_geometric_error_m", 25.0)
        ),
        guidance_loss_timeout_s=float(raw.get("guidance_loss_timeout_s", 1.0)),
        lateral_heading_gain=float(raw.get("lateral_heading_gain", -0.35)),
        localizer_lateral_sign=float(raw.get("localizer_lateral_sign", 1.0)),
        localizer_intercept_deg_per_dot=float(raw.get("localizer_intercept_deg_per_dot", 8.0)),
        max_intercept_angle_deg=float(raw.get("max_intercept_angle_deg", 25.0)),
        geometric_lateral_enabled=bool(raw.get("geometric_lateral_enabled", False)),
        geometric_lateral_min_abs_hdef_dots=float(raw.get("geometric_lateral_min_abs_hdef_dots", 1.2)),
        geometric_lateral_min_abs_lateral_m=float(raw.get("geometric_lateral_min_abs_lateral_m", 450.0)),
        geometric_lateral_lookahead_ratio=float(raw.get("geometric_lateral_lookahead_ratio", 0.12)),
        geometric_lateral_lookahead_min_m=float(raw.get("geometric_lateral_lookahead_min_m", 1200.0)),
        geometric_lateral_lookahead_max_m=float(raw.get("geometric_lateral_lookahead_max_m", 4200.0)),
        geometric_lateral_sign=float(raw.get("geometric_lateral_sign", -1.0)),
        geometric_lateral_max_correction_deg=float(raw.get("geometric_lateral_max_correction_deg", math.nan)),
        geometric_lateral_localizer_trim_deg_per_dot=float(
            raw.get("geometric_lateral_localizer_trim_deg_per_dot", 0.0)
        ),
        geometric_lateral_localizer_trim_max_deg=float(raw.get("geometric_lateral_localizer_trim_max_deg", 0.0)),
        final_lateral_aimpoint_bias_m=float(raw.get("final_lateral_aimpoint_bias_m", 0.0)),
        large_offset_lateral_enabled=bool(raw.get("large_offset_lateral_enabled", False)),
        large_offset_lateral_capture_m=float(raw.get("large_offset_lateral_capture_m", 900.0)),
        large_offset_lateral_release_m=float(raw.get("large_offset_lateral_release_m", 180.0)),
        large_offset_lateral_release_heading_error_deg=float(
            raw.get("large_offset_lateral_release_heading_error_deg", 6.0)
        ),
        large_offset_lateral_release_localizer_dots=float(raw.get("large_offset_lateral_release_localizer_dots", 0.45)),
        large_offset_lateral_lookahead_ratio=float(raw.get("large_offset_lateral_lookahead_ratio", 0.18)),
        large_offset_lateral_lookahead_min_m=float(raw.get("large_offset_lateral_lookahead_min_m", 1800.0)),
        large_offset_lateral_lookahead_max_m=float(raw.get("large_offset_lateral_lookahead_max_m", 5200.0)),
        large_offset_lateral_max_correction_deg=float(raw.get("large_offset_lateral_max_correction_deg", 18.0)),
        large_offset_lateral_roll_scale=float(raw.get("large_offset_lateral_roll_scale", 0.8)),
        large_offset_lateral_overshoot_scale=float(raw.get("large_offset_lateral_overshoot_scale", 0.35)),
        roll_heading_gain=float(raw.get("roll_heading_gain", 0.55)),
        rudder_control_enabled=bool(raw.get("rudder_control_enabled", False)),
        rudder_heading_gain=float(raw.get("rudder_heading_gain", 0.12)),
        rudder_yaw_rate_damping_gain=float(raw.get("rudder_yaw_rate_damping_gain", 0.06)),
        max_rudder_command_deg=float(raw.get("max_rudder_command_deg", 4.0)),
        max_rudder_command_rate_deg_s=float(raw.get("max_rudder_command_rate_deg_s", 3.0)),
        max_pitch_command_deg=float(raw.get("max_pitch_command_deg", 8.0)),
        max_pitch_command_rate_deg_s=float(raw.get("max_pitch_command_rate_deg_s", math.inf)),
        approach_pitch_base_deg=float(raw.get("approach_pitch_base_deg", 0.0)),
        glideslope_nominal_deg=float(raw.get("glideslope_nominal_deg", 3.0)),
        glideslope_vertical_sign=float(raw.get("glideslope_vertical_sign", 1.0)),
        glideslope_vs_error_gain_mps_per_dot=float(raw.get("glideslope_vs_error_gain_mps_per_dot", 1.6)),
        glideslope_vs_error_gain_near_mps_per_dot=float(
            raw.get(
                "glideslope_vs_error_gain_near_mps_per_dot",
                raw.get("glideslope_vs_error_gain_mps_per_dot", 1.6),
            )
        ),
        glideslope_vs_error_gain_far_distance_m=float(
            raw.get("glideslope_vs_error_gain_far_distance_m", math.inf)
        ),
        glideslope_vs_error_gain_near_distance_m=float(
            raw.get("glideslope_vs_error_gain_near_distance_m", 0.0)
        ),
        glideslope_vs_error_negative_gain_scale=float(raw.get("glideslope_vs_error_negative_gain_scale", 1.0)),
        glideslope_error_deadband_dots=float(raw.get("glideslope_error_deadband_dots", 0.0)),
        glideslope_vs_error_correction_limit_mps=float(
            raw.get("glideslope_vs_error_correction_limit_mps", math.inf)
        ),
        glideslope_vs_gain=float(raw.get("glideslope_vs_gain", 0.75)),
        glideslope_vs_gain_high_rate_start_mps=float(
            raw.get("glideslope_vs_gain_high_rate_start_mps", math.inf)
        ),
        glideslope_vs_gain_high_rate_full_mps=float(
            raw.get("glideslope_vs_gain_high_rate_full_mps", math.inf)
        ),
        glideslope_vs_gain_high_rate_min_scale=float(
            raw.get("glideslope_vs_gain_high_rate_min_scale", 1.0)
        ),
        max_glideslope_climb_mps=float(raw.get("max_glideslope_climb_mps", 0.5)),
        max_glideslope_descent_mps=float(raw.get("max_glideslope_descent_mps", 6.0)),
        pitch_attitude_damping_gain=float(raw.get("pitch_attitude_damping_gain", 0.35)),
        pitch_rate_damping_gain=float(raw.get("pitch_rate_damping_gain", 0.12)),
        max_roll_command_deg=float(raw.get("max_roll_command_deg", 12.0)),
        max_roll_command_rate_deg_s=float(raw.get("max_roll_command_rate_deg_s", math.inf)),
        final_lateral_relax_distance_m=float(raw.get("final_lateral_relax_distance_m", 0.0)),
        final_lateral_relax_lateral_m=float(raw.get("final_lateral_relax_lateral_m", math.inf)),
        final_lateral_relax_hdef_dots=float(raw.get("final_lateral_relax_hdef_dots", math.inf)),
        final_lateral_relax_heading_error_deg=float(raw.get("final_lateral_relax_heading_error_deg", math.inf)),
        final_lateral_relax_min_scale=float(raw.get("final_lateral_relax_min_scale", 1.0)),
        final_lateral_relax_max_roll_deg=float(raw.get("final_lateral_relax_max_roll_deg", math.inf)),
        final_lateral_relax_max_roll_rate_deg_s=float(
            raw.get("final_lateral_relax_max_roll_rate_deg_s", math.inf)
        ),
        final_course_hold_enabled=bool(raw.get("final_course_hold_enabled", False)),
        final_course_hold_distance_m=float(raw.get("final_course_hold_distance_m", 0.0)),
        final_course_hold_lateral_m=float(raw.get("final_course_hold_lateral_m", math.inf)),
        final_course_hold_hdef_dots=float(raw.get("final_course_hold_hdef_dots", math.inf)),
        final_course_hold_heading_error_deg=float(raw.get("final_course_hold_heading_error_deg", math.inf)),
        final_course_hold_lateral_gain_deg_per_m=float(raw.get("final_course_hold_lateral_gain_deg_per_m", 0.0)),
        final_course_hold_heading_error_gain=float(raw.get("final_course_hold_heading_error_gain", 0.0)),
        final_course_hold_localizer_gain_deg_per_dot=float(
            raw.get("final_course_hold_localizer_gain_deg_per_dot", 0.0)
        ),
        final_course_hold_max_correction_deg=float(raw.get("final_course_hold_max_correction_deg", 0.0)),
        final_course_hold_blend_weight=float(raw.get("final_course_hold_blend_weight", 1.0)),
        final_course_hold_shape_start_distance_m=float(
            raw.get("final_course_hold_shape_start_distance_m", 0.0)
        ),
        final_course_hold_shape_full_distance_m=float(
            raw.get("final_course_hold_shape_full_distance_m", 0.0)
        ),
        final_course_hold_near_lateral_gain_deg_per_m=float(
            raw.get("final_course_hold_near_lateral_gain_deg_per_m", math.nan)
        ),
        final_course_hold_near_heading_error_gain=float(
            raw.get("final_course_hold_near_heading_error_gain", math.nan)
        ),
        final_course_hold_near_localizer_gain_deg_per_dot=float(
            raw.get("final_course_hold_near_localizer_gain_deg_per_dot", math.nan)
        ),
        final_course_hold_near_max_correction_deg=float(
            raw.get("final_course_hold_near_max_correction_deg", math.nan)
        ),
        final_course_hold_near_blend_weight=float(raw.get("final_course_hold_near_blend_weight", math.nan)),
        final_course_hold_preserve_converging_geometry=bool(
            raw.get("final_course_hold_preserve_converging_geometry", False)
        ),
        final_axis_convergence_enabled=bool(raw.get("final_axis_convergence_enabled", False)),
        final_axis_convergence_distance_m=float(raw.get("final_axis_convergence_distance_m", 0.0)),
        final_axis_convergence_min_lateral_m=float(raw.get("final_axis_convergence_min_lateral_m", 0.0)),
        final_axis_convergence_max_lateral_m=float(raw.get("final_axis_convergence_max_lateral_m", math.inf)),
        final_axis_convergence_heading_error_deg=float(
            raw.get("final_axis_convergence_heading_error_deg", math.inf)
        ),
        final_axis_convergence_gain_deg_per_m=float(raw.get("final_axis_convergence_gain_deg_per_m", 0.0)),
        final_axis_convergence_max_correction_deg=float(raw.get("final_axis_convergence_max_correction_deg", 0.0)),
        final_axis_convergence_min_correction_lateral_m=float(
            raw.get("final_axis_convergence_min_correction_lateral_m", math.inf)
        ),
        final_axis_convergence_min_correction_deg=float(
            raw.get("final_axis_convergence_min_correction_deg", 0.0)
        ),
        final_axis_convergence_blend_weight=float(raw.get("final_axis_convergence_blend_weight", 1.0)),
        final_axis_convergence_shape_start_distance_m=float(
            raw.get("final_axis_convergence_shape_start_distance_m", 0.0)
        ),
        final_axis_convergence_shape_full_distance_m=float(
            raw.get("final_axis_convergence_shape_full_distance_m", 0.0)
        ),
        final_axis_convergence_near_gain_deg_per_m=float(
            raw.get("final_axis_convergence_near_gain_deg_per_m", math.nan)
        ),
        final_axis_convergence_near_max_correction_deg=float(
            raw.get("final_axis_convergence_near_max_correction_deg", math.nan)
        ),
        final_axis_convergence_near_min_correction_deg=float(
            raw.get("final_axis_convergence_near_min_correction_deg", math.nan)
        ),
        final_axis_convergence_near_blend_weight=float(
            raw.get("final_axis_convergence_near_blend_weight", math.nan)
        ),
        final_axis_convergence_closure_boost_enabled=bool(
            raw.get("final_axis_convergence_closure_boost_enabled", False)
        ),
        final_axis_convergence_closure_boost_min_lateral_m=float(
            raw.get("final_axis_convergence_closure_boost_min_lateral_m", math.inf)
        ),
        final_axis_convergence_closure_boost_max_heading_error_deg=float(
            raw.get("final_axis_convergence_closure_boost_max_heading_error_deg", math.inf)
        ),
        final_axis_convergence_closure_boost_min_rate_mps=float(
            raw.get("final_axis_convergence_closure_boost_min_rate_mps", 0.0)
        ),
        final_axis_convergence_closure_boost_min_allowed_rate_mps=float(
            raw.get("final_axis_convergence_closure_boost_min_allowed_rate_mps", -math.inf)
        ),
        final_axis_convergence_closure_boost_deg=float(
            raw.get("final_axis_convergence_closure_boost_deg", 0.0)
        ),
        final_axis_convergence_closure_boost_near_deg=float(
            raw.get("final_axis_convergence_closure_boost_near_deg", math.nan)
        ),
        final_axis_convergence_heading_gate_override_distance_m=float(
            raw.get("final_axis_convergence_heading_gate_override_distance_m", 0.0)
        ),
        final_axis_convergence_heading_gate_override_min_lateral_m=float(
            raw.get("final_axis_convergence_heading_gate_override_min_lateral_m", math.inf)
        ),
        final_axis_convergence_heading_gate_override_max_heading_error_deg=float(
            raw.get("final_axis_convergence_heading_gate_override_max_heading_error_deg", math.inf)
        ),
        final_axis_convergence_latch_enabled=bool(raw.get("final_axis_convergence_latch_enabled", False)),
        final_axis_convergence_latch_capture_lateral_m=float(
            raw.get("final_axis_convergence_latch_capture_lateral_m", 0.0)
        ),
        final_axis_convergence_latch_capture_heading_error_deg=float(
            raw.get("final_axis_convergence_latch_capture_heading_error_deg", math.inf)
        ),
        final_axis_convergence_latch_release_lateral_m=float(
            raw.get("final_axis_convergence_latch_release_lateral_m", math.inf)
        ),
        final_axis_convergence_latch_release_heading_error_deg=float(
            raw.get("final_axis_convergence_latch_release_heading_error_deg", math.inf)
        ),
        final_axis_convergence_latch_suppress_drift=bool(
            raw.get("final_axis_convergence_latch_suppress_drift", True)
        ),
        final_axis_convergence_latch_crossing_enabled=bool(
            raw.get("final_axis_convergence_latch_crossing_enabled", False)
        ),
        final_axis_convergence_latch_crossing_min_lateral_m=float(
            raw.get("final_axis_convergence_latch_crossing_min_lateral_m", 0.0)
        ),
        final_axis_convergence_latch_crossing_max_lateral_m=float(
            raw.get("final_axis_convergence_latch_crossing_max_lateral_m", math.inf)
        ),
        final_axis_convergence_latch_crossing_max_heading_error_deg=float(
            raw.get("final_axis_convergence_latch_crossing_max_heading_error_deg", math.inf)
        ),
        final_axis_convergence_latch_crossing_release_lateral_m=float(
            raw.get("final_axis_convergence_latch_crossing_release_lateral_m", math.nan)
        ),
        final_axis_convergence_latch_crossing_release_heading_error_deg=float(
            raw.get("final_axis_convergence_latch_crossing_release_heading_error_deg", math.nan)
        ),
        final_axis_convergence_latched_max_correction_deg=float(
            raw.get("final_axis_convergence_latched_max_correction_deg", math.nan)
        ),
        final_axis_convergence_latched_min_correction_deg=float(
            raw.get("final_axis_convergence_latched_min_correction_deg", math.nan)
        ),
        final_axis_convergence_latched_blend_weight=float(
            raw.get("final_axis_convergence_latched_blend_weight", math.nan)
        ),
        final_axis_convergence_suppress_drift_enabled=bool(
            raw.get("final_axis_convergence_suppress_drift_enabled", False)
        ),
        final_axis_convergence_suppress_drift_max_lateral_m=float(
            raw.get("final_axis_convergence_suppress_drift_max_lateral_m", math.inf)
        ),
        final_axis_convergence_suppress_drift_max_heading_error_deg=float(
            raw.get("final_axis_convergence_suppress_drift_max_heading_error_deg", math.inf)
        ),
        final_axis_hold_enabled=bool(raw.get("final_axis_hold_enabled", False)),
        final_axis_hold_intercept_enabled=bool(
            raw.get("final_axis_hold_intercept_enabled", False)
        ),
        final_axis_hold_distance_m=float(raw.get("final_axis_hold_distance_m", 0.0)),
        final_axis_hold_min_lateral_m=float(raw.get("final_axis_hold_min_lateral_m", 0.0)),
        final_axis_hold_near_centerline_enabled=bool(
            raw.get("final_axis_hold_near_centerline_enabled", False)
        ),
        final_axis_hold_near_centerline_max_lateral_m=float(
            raw.get("final_axis_hold_near_centerline_max_lateral_m", 0.0)
        ),
        final_axis_hold_near_centerline_min_divergence_rate_mps=float(
            raw.get("final_axis_hold_near_centerline_min_divergence_rate_mps", 0.15)
        ),
        final_axis_hold_near_centerline_max_correction_deg=float(
            raw.get("final_axis_hold_near_centerline_max_correction_deg", math.nan)
        ),
        final_axis_hold_near_centerline_min_correction_deg=float(
            raw.get("final_axis_hold_near_centerline_min_correction_deg", math.nan)
        ),
        final_axis_hold_near_centerline_blend_weight=float(
            raw.get("final_axis_hold_near_centerline_blend_weight", math.nan)
        ),
        final_axis_hold_cross_track_convergence_enabled=bool(
            raw.get("final_axis_hold_cross_track_convergence_enabled", False)
        ),
        final_axis_hold_cross_track_max_distance_m=float(
            raw.get("final_axis_hold_cross_track_max_distance_m", math.inf)
        ),
        final_axis_hold_cross_track_min_lateral_m=float(
            raw.get("final_axis_hold_cross_track_min_lateral_m", math.inf)
        ),
        final_axis_hold_cross_track_max_heading_error_deg=float(
            raw.get("final_axis_hold_cross_track_max_heading_error_deg", math.inf)
        ),
        final_axis_hold_cross_track_min_closure_rate_mps=float(
            raw.get("final_axis_hold_cross_track_min_closure_rate_mps", math.inf)
        ),
        final_axis_hold_cross_track_min_intercept_deg=float(
            raw.get("final_axis_hold_cross_track_min_intercept_deg", 0.0)
        ),
        final_axis_hold_cross_track_max_intercept_deg=float(
            raw.get("final_axis_hold_cross_track_max_intercept_deg", math.inf)
        ),
        final_axis_hold_cross_track_blend_weight=float(
            raw.get("final_axis_hold_cross_track_blend_weight", math.nan)
        ),
        final_axis_hold_cross_track_heading_damping_scale=float(
            raw.get("final_axis_hold_cross_track_heading_damping_scale", 1.0)
        ),
        final_axis_hold_parallel_crab_enabled=bool(
            raw.get("final_axis_hold_parallel_crab_enabled", False)
        ),
        final_axis_hold_parallel_crab_max_distance_m=float(
            raw.get("final_axis_hold_parallel_crab_max_distance_m", math.inf)
        ),
        final_axis_hold_parallel_crab_min_lateral_m=float(
            raw.get("final_axis_hold_parallel_crab_min_lateral_m", math.inf)
        ),
        final_axis_hold_parallel_crab_max_heading_error_deg=float(
            raw.get("final_axis_hold_parallel_crab_max_heading_error_deg", math.inf)
        ),
        final_axis_hold_parallel_crab_min_closure_rate_mps=float(
            raw.get("final_axis_hold_parallel_crab_min_closure_rate_mps", math.inf)
        ),
        final_axis_hold_parallel_crab_min_intercept_deg=float(
            raw.get("final_axis_hold_parallel_crab_min_intercept_deg", 0.0)
        ),
        final_axis_hold_parallel_crab_max_intercept_deg=float(
            raw.get("final_axis_hold_parallel_crab_max_intercept_deg", math.inf)
        ),
        final_axis_hold_parallel_crab_lateral_gain_deg_per_m=float(
            raw.get("final_axis_hold_parallel_crab_lateral_gain_deg_per_m", 0.0)
        ),
        final_axis_hold_parallel_crab_blend_weight=float(
            raw.get("final_axis_hold_parallel_crab_blend_weight", math.nan)
        ),
        final_axis_hold_max_lateral_m=float(raw.get("final_axis_hold_max_lateral_m", math.inf)),
        final_axis_hold_max_heading_error_deg=float(raw.get("final_axis_hold_max_heading_error_deg", math.inf)),
        final_axis_hold_min_closure_rate_mps=float(raw.get("final_axis_hold_min_closure_rate_mps", math.inf)),
        final_axis_hold_lateral_gain_deg_per_m=float(raw.get("final_axis_hold_lateral_gain_deg_per_m", 0.0)),
        final_axis_hold_crosswind_gain_deg_per_mps=float(raw.get("final_axis_hold_crosswind_gain_deg_per_mps", 0.0)),
        final_axis_hold_heading_damping_gain=float(raw.get("final_axis_hold_heading_damping_gain", 0.0)),
        final_axis_hold_max_correction_deg=float(raw.get("final_axis_hold_max_correction_deg", 0.0)),
        final_axis_hold_min_correction_deg=float(raw.get("final_axis_hold_min_correction_deg", 0.0)),
        final_axis_hold_blend_weight=float(raw.get("final_axis_hold_blend_weight", 1.0)),
        final_axis_hold_preserve_stronger_existing=bool(
            raw.get("final_axis_hold_preserve_stronger_existing", True)
        ),
        final_axis_hold_suppress_drift_enabled=bool(
            raw.get("final_axis_hold_suppress_drift_enabled", False)
        ),
        drift_compensation_enabled=bool(raw.get("drift_compensation_enabled", False)),
        drift_compensation_intercept_enabled=bool(raw.get("drift_compensation_intercept_enabled", False)),
        drift_compensation_distance_m=float(raw.get("drift_compensation_distance_m", 0.0)),
        drift_compensation_min_abs_lateral_m=float(raw.get("drift_compensation_min_abs_lateral_m", 0.0)),
        drift_compensation_max_abs_lateral_m=float(raw.get("drift_compensation_max_abs_lateral_m", math.inf)),
        drift_compensation_max_abs_heading_error_deg=float(
            raw.get("drift_compensation_max_abs_heading_error_deg", math.inf)
        ),
        drift_compensation_min_abs_crosswind_mps=float(raw.get("drift_compensation_min_abs_crosswind_mps", 0.0)),
        drift_compensation_lateral_gain_deg_per_m=float(raw.get("drift_compensation_lateral_gain_deg_per_m", 0.0)),
        drift_compensation_shape_start_distance_m=float(
            raw.get("drift_compensation_shape_start_distance_m", 0.0)
        ),
        drift_compensation_shape_full_distance_m=float(
            raw.get("drift_compensation_shape_full_distance_m", 0.0)
        ),
        drift_compensation_near_lateral_gain_deg_per_m=float(
            raw.get("drift_compensation_near_lateral_gain_deg_per_m", math.nan)
        ),
        drift_compensation_crosswind_gain_deg_per_mps=float(
            raw.get("drift_compensation_crosswind_gain_deg_per_mps", 0.0)
        ),
        drift_compensation_wind_triangle_enabled=bool(
            raw.get("drift_compensation_wind_triangle_enabled", False)
        ),
        drift_compensation_wind_triangle_scale=float(
            raw.get("drift_compensation_wind_triangle_scale", 1.0)
        ),
        drift_compensation_max_correction_deg=float(raw.get("drift_compensation_max_correction_deg", 0.0)),
        drift_compensation_blend_weight=float(raw.get("drift_compensation_blend_weight", 1.0)),
        drift_compensation_preserve_stronger_intercept=bool(
            raw.get("drift_compensation_preserve_stronger_intercept", True)
        ),
        drift_compensation_preserve_geometric_intercept=bool(
            raw.get("drift_compensation_preserve_geometric_intercept", False)
        ),
        drift_compensation_preserve_geometric_min_abs_lateral_m=float(
            raw.get("drift_compensation_preserve_geometric_min_abs_lateral_m", math.inf)
        ),
        drift_compensation_preserve_geometric_max_intercept_deg=float(
            raw.get("drift_compensation_preserve_geometric_max_intercept_deg", math.nan)
        ),
        drift_compensation_final_axis_feedforward_enabled=bool(
            raw.get("drift_compensation_final_axis_feedforward_enabled", False)
        ),
        drift_compensation_final_axis_feedforward_weight=float(
            raw.get("drift_compensation_final_axis_feedforward_weight", 1.0)
        ),
        final_pitch_relax_distance_m=float(raw.get("final_pitch_relax_distance_m", 0.0)),
        final_pitch_relax_abs_error_m=float(raw.get("final_pitch_relax_abs_error_m", math.inf)),
        final_pitch_relax_min_cmd_deg=float(raw.get("final_pitch_relax_min_cmd_deg", -math.inf)),
        final_pitch_relax_max_cmd_deg=float(raw.get("final_pitch_relax_max_cmd_deg", math.inf)),
        final_pitch_relax_max_rate_deg_s=float(raw.get("final_pitch_relax_max_rate_deg_s", math.inf)),
        speed_target_mps=float(raw.get("speed_target_mps", 72.0)),
        speed_base_throttle=float(raw.get("speed_base_throttle", 0.28)),
        throttle_min=float(raw.get("throttle_min", 0.02)),
        throttle_max=float(raw.get("throttle_max", 0.85)),
        engine_asymmetry_throttle_compensation_enabled=bool(
            raw.get("engine_asymmetry_throttle_compensation_enabled", False)
        ),
        engine_asymmetry_weak_engine=str(raw.get("engine_asymmetry_weak_engine", "")),
        engine_asymmetry_weak_engine_command_scale=float(
            raw.get("engine_asymmetry_weak_engine_command_scale", 1.0)
        ),
        altitude_priority_error_m=float(raw.get("altitude_priority_error_m", 40.0)),
        altitude_priority_min_throttle=float(raw.get("altitude_priority_min_throttle", 0.28)),
        low_ias_guard_mps=float(raw.get("low_ias_guard_mps", 0.0)),
        low_ias_guard_min_groundspeed_mps=float(raw.get("low_ias_guard_min_groundspeed_mps", 45.0)),
        low_ias_guard_min_throttle=float(raw.get("low_ias_guard_min_throttle", 0.32)),
        low_ias_guard_min_pitch_deg=float(raw.get("low_ias_guard_min_pitch_deg", 1.5)),
        approach_low_ias_guard_min_distance_m=float(raw.get("approach_low_ias_guard_min_distance_m", math.inf)),
        speedbrake_trigger_mps=float(raw.get("speedbrake_trigger_mps", 6.0)),
        speedbrake_full_mps=float(raw.get("speedbrake_full_mps", 20.0)),
        max_airbrake_cmd_mm=float(raw.get("max_airbrake_cmd_mm", 38.0)),
        above_profile_energy_guard_distance_m=float(raw.get("above_profile_energy_guard_distance_m", 0.0)),
        above_profile_energy_guard_error_m=float(raw.get("above_profile_energy_guard_error_m", 20.0)),
        above_profile_energy_guard_min_vs_mps=float(raw.get("above_profile_energy_guard_min_vs_mps", 0.0)),
        above_profile_energy_guard_min_ias_mps=float(raw.get("above_profile_energy_guard_min_ias_mps", 0.0)),
        above_profile_energy_guard_max_throttle=float(raw.get("above_profile_energy_guard_max_throttle", math.inf)),
        above_profile_energy_guard_airbrake_cmd_mm=float(raw.get("above_profile_energy_guard_airbrake_cmd_mm", 0.0)),
        above_profile_energy_guard_pitch_ceiling_deg=float(
            raw.get("above_profile_energy_guard_pitch_ceiling_deg", math.inf)
        ),
        above_profile_energy_guard_max_pitch_rate_deg_s=float(
            raw.get("above_profile_energy_guard_max_pitch_rate_deg_s", math.inf)
        ),
        above_profile_energy_guard_require_ils_alignment=bool(
            raw.get("above_profile_energy_guard_require_ils_alignment", False)
        ),
        above_profile_energy_guard_lead_time_s=float(raw.get("above_profile_energy_guard_lead_time_s", 0.0)),
        above_profile_energy_guard_lead_error_m=float(raw.get("above_profile_energy_guard_lead_error_m", 0.0)),
        above_profile_energy_guard_lead_min_vs_mps=float(
            raw.get("above_profile_energy_guard_lead_min_vs_mps", 0.0)
        ),
        above_profile_energy_guard_trend_alpha=float(raw.get("above_profile_energy_guard_trend_alpha", 1.0)),
        above_profile_capture_distance_m=float(raw.get("above_profile_capture_distance_m", 0.0)),
        above_profile_capture_error_m=float(raw.get("above_profile_capture_error_m", 20.0)),
        above_profile_capture_min_vs_mps=float(raw.get("above_profile_capture_min_vs_mps", -1.0)),
        above_profile_capture_min_ias_mps=float(raw.get("above_profile_capture_min_ias_mps", 0.0)),
        above_profile_capture_target_vs_mps=float(raw.get("above_profile_capture_target_vs_mps", -5.0)),
        above_profile_capture_max_descent_mps=float(raw.get("above_profile_capture_max_descent_mps", 7.0)),
        above_profile_capture_max_throttle=float(raw.get("above_profile_capture_max_throttle", math.inf)),
        above_profile_capture_airbrake_cmd_mm=float(raw.get("above_profile_capture_airbrake_cmd_mm", 0.0)),
        above_profile_capture_pitch_ceiling_deg=float(raw.get("above_profile_capture_pitch_ceiling_deg", math.inf)),
        above_profile_energy_guard_use_unbiased_error=bool(
            raw.get("above_profile_energy_guard_use_unbiased_error", False)
        ),
        above_profile_capture_use_unbiased_error=bool(raw.get("above_profile_capture_use_unbiased_error", False)),
        real_profile_vs_damper_distance_m=float(raw.get("real_profile_vs_damper_distance_m", 0.0)),
        real_profile_vs_damper_min_error_m=float(raw.get("real_profile_vs_damper_min_error_m", -math.inf)),
        real_profile_vs_damper_max_error_m=float(raw.get("real_profile_vs_damper_max_error_m", math.inf)),
        real_profile_vs_damper_min_ias_mps=float(raw.get("real_profile_vs_damper_min_ias_mps", 0.0)),
        real_profile_vs_damper_activate_vs_mps=float(raw.get("real_profile_vs_damper_activate_vs_mps", math.inf)),
        real_profile_vs_damper_target_vs_mps=float(raw.get("real_profile_vs_damper_target_vs_mps", -3.0)),
        real_profile_vs_damper_pitch_ceiling_deg=float(raw.get("real_profile_vs_damper_pitch_ceiling_deg", math.inf)),
        real_profile_vs_damper_max_throttle=float(raw.get("real_profile_vs_damper_max_throttle", math.inf)),
        real_profile_vs_damper_airbrake_cmd_mm=float(raw.get("real_profile_vs_damper_airbrake_cmd_mm", 0.0)),
        intercept_altitude_m=float(raw.get("intercept_altitude_m", 1372.0)),
        intercept_follow_geometric_glideslope=bool(raw.get("intercept_follow_geometric_glideslope", True)),
        intercept_vertical_damping_enabled=bool(raw.get("intercept_vertical_damping_enabled", False)),
        geometric_glideslope_enabled=bool(raw.get("geometric_glideslope_enabled", False)),
        runway_elevation_m=float(raw.get("runway_elevation_m", 630.0 * 0.3048)),
        threshold_crossing_height_m=float(raw.get("threshold_crossing_height_m", 50.0 * 0.3048)),
        geometric_profile_altitude_bias_m=float(raw.get("geometric_profile_altitude_bias_m", 0.0)),
        geometric_profile_start_distance_m=float(raw.get("geometric_profile_start_distance_m", math.inf)),
        geometric_profile_vs_gain=float(raw.get("geometric_profile_vs_gain", 0.012)),
        geometric_profile_vs_correction_limit_mps=float(
            raw.get("geometric_profile_vs_correction_limit_mps", 3.0)
        ),
        geometric_profile_ils_blend=float(raw.get("geometric_profile_ils_blend", 1.0)),
        final_below_profile_guard_distance_m=float(raw.get("final_below_profile_guard_distance_m", 0.0)),
        final_below_profile_guard_error_m=float(raw.get("final_below_profile_guard_error_m", 15.0)),
        final_below_profile_min_vs_mps=float(raw.get("final_below_profile_min_vs_mps", 0.5)),
        final_above_profile_guard_distance_m=float(raw.get("final_above_profile_guard_distance_m", 0.0)),
        final_above_profile_guard_error_m=float(raw.get("final_above_profile_guard_error_m", 30.0)),
        final_above_profile_target_vs_mps=float(raw.get("final_above_profile_target_vs_mps", -5.0)),
        intercept_geometric_glideslope_arm_m=float(raw.get("intercept_geometric_glideslope_arm_m", math.inf)),
        intercept_require_geometric_glideslope=bool(raw.get("intercept_require_geometric_glideslope", False)),
        intercept_capture_offset_m=float(raw.get("intercept_capture_offset_m", 0.0)),
        intercept_capture_auto_offset_enabled=bool(
            raw.get("intercept_capture_auto_offset_enabled", False)
        ),
        intercept_capture_auto_offset_limit_m=float(
            raw.get("intercept_capture_auto_offset_limit_m", 0.0)
        ),
        intercept_capture_auto_offset_min_abs_m=float(
            raw.get("intercept_capture_auto_offset_min_abs_m", 0.0)
        ),
        intercept_capture_above_profile_capture_enabled=bool(
            raw.get("intercept_capture_above_profile_capture_enabled", False)
        ),
        intercept_capture_above_profile_pitch_bias_deg=float(
            raw.get("intercept_capture_above_profile_pitch_bias_deg", 0.0)
        ),
        intercept_capture_high_path_recovery_enabled=bool(
            raw.get("intercept_capture_high_path_recovery_enabled", False)
        ),
        intercept_capture_high_path_recovery_apply_in_approach=bool(
            raw.get("intercept_capture_high_path_recovery_apply_in_approach", False)
        ),
        intercept_capture_high_path_recovery_release_error_m=float(
            raw.get("intercept_capture_high_path_recovery_release_error_m", 0.0)
        ),
        intercept_capture_high_path_recovery_demand_start_error_m=float(
            raw.get(
                "intercept_capture_high_path_recovery_demand_start_error_m",
                raw.get("intercept_capture_high_path_recovery_release_error_m", 0.0),
            )
        ),
        intercept_capture_high_path_recovery_target_vs_gain_per_m=float(
            raw.get("intercept_capture_high_path_recovery_target_vs_gain_per_m", 0.0)
        ),
        intercept_capture_high_path_recovery_max_extra_descent_mps=float(
            raw.get("intercept_capture_high_path_recovery_max_extra_descent_mps", 0.0)
        ),
        intercept_capture_high_path_recovery_pitch_gain_deg_per_m=float(
            raw.get("intercept_capture_high_path_recovery_pitch_gain_deg_per_m", 0.0)
        ),
        intercept_capture_high_path_recovery_max_pitch_assist_deg=float(
            raw.get("intercept_capture_high_path_recovery_max_pitch_assist_deg", 0.0)
        ),
        intercept_capture_high_path_recovery_oversink_limit_mps=float(
            raw.get("intercept_capture_high_path_recovery_oversink_limit_mps", 0.0)
        ),
        intercept_capture_high_path_recovery_nose_down_rate_deg_s=float(
            raw.get("intercept_capture_high_path_recovery_nose_down_rate_deg_s", 0.0)
        ),
        intercept_capture_high_path_recovery_approach_blend_distance_m=float(
            raw.get("intercept_capture_high_path_recovery_approach_blend_distance_m", 0.0)
        ),
        intercept_capture_start_distance_m=float(raw.get("intercept_capture_start_distance_m", 0.0)),
        intercept_capture_release_distance_m=float(raw.get("intercept_capture_release_distance_m", 0.0)),
        intercept_approach_vertical_blend_distance_m=float(
            raw.get("intercept_approach_vertical_blend_distance_m", 0.0)
        ),
        intercept_capture_max_descent_mps=float(raw.get("intercept_capture_max_descent_mps", math.inf)),
        intercept_capture_sink_guard_descent_mps=float(
            raw.get("intercept_capture_sink_guard_descent_mps", math.inf)
        ),
        intercept_capture_sink_guard_release_descent_mps=float(
            raw.get(
                "intercept_capture_sink_guard_release_descent_mps",
                raw.get("intercept_capture_sink_guard_descent_mps", math.inf),
            )
        ),
        intercept_capture_sink_guard_min_pitch_deg=float(
            raw.get("intercept_capture_sink_guard_min_pitch_deg", -math.inf)
        ),
        intercept_capture_sink_guard_pitch_rate_deg_s=float(
            raw.get("intercept_capture_sink_guard_pitch_rate_deg_s", 0.0)
        ),
        intercept_capture_sink_guard_dynamic_enabled=bool(
            raw.get("intercept_capture_sink_guard_dynamic_enabled", False)
        ),
        intercept_capture_sink_guard_recovery_gain_deg_per_mps=float(
            raw.get("intercept_capture_sink_guard_recovery_gain_deg_per_mps", 0.0)
        ),
        intercept_capture_sink_guard_recovery_max_pitch_deg=float(
            raw.get("intercept_capture_sink_guard_recovery_max_pitch_deg", 0.0)
        ),
        intercept_capture_sink_guard_recovery_pitch_rate_damping_gain=float(
            raw.get("intercept_capture_sink_guard_recovery_pitch_rate_damping_gain", 0.0)
        ),
        intercept_capture_vs_lead_enabled=bool(raw.get("intercept_capture_vs_lead_enabled", False)),
        intercept_capture_vs_lead_time_s=float(raw.get("intercept_capture_vs_lead_time_s", 0.0)),
        intercept_capture_vs_lead_max_correction_mps=float(
            raw.get("intercept_capture_vs_lead_max_correction_mps", 0.0)
        ),
        intercept_capture_sink_guard_above_line_margin_m=float(
            raw.get("intercept_capture_sink_guard_above_line_margin_m", 0.0)
        ),
        intercept_capture_sink_guard_require_geometric_line=bool(
            raw.get("intercept_capture_sink_guard_require_geometric_line", False)
        ),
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
        flare_max_distance_to_threshold_m=float(raw.get("flare_max_distance_to_threshold_m", math.inf)),
        rollout_pitch_command_deg=float(raw.get("rollout_pitch_command_deg", -1.0)),
        rollout_airbrake_cmd_mm=float(raw.get("rollout_airbrake_cmd_mm", 55.0)),
        wow_valid_radio_altitude_m=float(raw.get("wow_valid_radio_altitude_m", 25.0)),
        rollout_max_distance_before_threshold_m=float(raw.get("rollout_max_distance_before_threshold_m", math.inf)),
        glideslope=_pid_config(pid["glideslope"]),
        localizer=_pid_config(pid["localizer"]),
        speed=_pid_config(
            pid["speed"],
            derivative_on_measurement_default=True,
            integrator_leak_tau_s_default=45.0,
            tracking_tau_s_default=2.0,
        ),
        startup_command_arm_distance_m=(
            None if raw_startup_arm_distance_m is None else float(raw_startup_arm_distance_m)
        ),
        startup_command_arm_distance_tolerance_m=float(
            raw.get("startup_command_arm_distance_tolerance_m", 0.0)
        ),
        startup_command_arm_hold_s=float(raw.get("startup_command_arm_hold_s", 0.0)),
        startup_command_inhibit_s=float(raw.get("startup_command_inhibit_s", 0.0)),
        startup_command_stabilize_enabled=bool(
            raw.get("startup_command_stabilize_enabled", False)
        ),
        startup_command_stabilize_pitch_deg=float(
            raw.get("startup_command_stabilize_pitch_deg", 4.5)
        ),
        startup_command_stabilize_throttle_norm=float(
            raw.get("startup_command_stabilize_throttle_norm", 0.25)
        ),
        startup_command_stabilize_dynamic_enabled=bool(
            raw.get("startup_command_stabilize_dynamic_enabled", False)
        ),
        startup_command_stabilize_target_vs_mps=float(
            raw.get("startup_command_stabilize_target_vs_mps", -2.0)
        ),
        startup_command_stabilize_vs_gain_deg_per_mps=float(
            raw.get("startup_command_stabilize_vs_gain_deg_per_mps", 0.35)
        ),
        startup_command_stabilize_pitch_rate_damping_gain=float(
            raw.get("startup_command_stabilize_pitch_rate_damping_gain", 0.12)
        ),
        startup_command_stabilize_max_abs_pitch_rate_deg_s=float(
            raw.get("startup_command_stabilize_max_abs_pitch_rate_deg_s", math.inf)
        ),
        startup_command_stabilize_overshoot_damping_gain=float(
            raw.get("startup_command_stabilize_overshoot_damping_gain", 0.0)
        ),
        startup_command_stabilize_min_pitch_deg=float(
            raw.get("startup_command_stabilize_min_pitch_deg", -2.0)
        ),
        startup_command_stabilize_max_pitch_deg=float(
            raw.get("startup_command_stabilize_max_pitch_deg", 8.0)
        ),
        startup_command_stabilize_sink_pitch_floor_enabled=bool(
            raw.get("startup_command_stabilize_sink_pitch_floor_enabled", False)
        ),
        startup_command_stabilize_sink_pitch_floor_threshold_mps=float(
            raw.get("startup_command_stabilize_sink_pitch_floor_threshold_mps", 0.5)
        ),
        startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps=float(
            raw.get("startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps", 0.0)
        ),
        startup_command_stabilize_sink_pitch_lead_max_deg=float(
            raw.get("startup_command_stabilize_sink_pitch_lead_max_deg", 0.0)
        ),
        startup_command_stabilize_target_ias_mps=float(
            raw.get("startup_command_stabilize_target_ias_mps", 0.0)
        ),
        startup_command_stabilize_speed_throttle_gain=float(
            raw.get("startup_command_stabilize_speed_throttle_gain", 0.0)
        ),
        startup_command_stabilize_min_throttle_norm=float(
            raw.get("startup_command_stabilize_min_throttle_norm", 0.0)
        ),
        startup_command_stabilize_max_throttle_norm=float(
            raw.get("startup_command_stabilize_max_throttle_norm", 1.0)
        ),
        startup_command_stabilize_handoff_min_ias_mps=float(
            raw.get("startup_command_stabilize_handoff_min_ias_mps", 0.0)
        ),
        startup_command_stabilize_handoff_max_abs_vs_mps=float(
            raw.get("startup_command_stabilize_handoff_max_abs_vs_mps", math.inf)
        ),
        startup_command_stabilize_handoff_max_abs_pitch_deg=float(
            raw.get("startup_command_stabilize_handoff_max_abs_pitch_deg", math.inf)
        ),
        startup_command_stabilize_handoff_stable_s=float(
            raw.get("startup_command_stabilize_handoff_stable_s", 0.0)
        ),
        startup_command_stabilize_high_path_handoff_error_m=float(
            raw.get("startup_command_stabilize_high_path_handoff_error_m", 0.0)
        ),
        startup_command_stabilize_high_path_handoff_max_pitch_seed_deg=float(
            raw.get("startup_command_stabilize_high_path_handoff_max_pitch_seed_deg", 0.0)
        ),
        startup_command_stabilize_heading_gain=float(
            raw.get("startup_command_stabilize_heading_gain", 0.0)
        ),
        startup_command_stabilize_max_roll_deg=float(
            raw.get("startup_command_stabilize_max_roll_deg", 0.0)
        ),
    )

def engine_asymmetry_throttle_pair(
    throttle_norm: float,
    config: ControllerConfig,
    *,
    active: bool,
) -> tuple[float, float, bool, str]:
    """Return a bounded pre-fault throttle pair for a known weak engine.

    The bridge applies the simulated engine degradation after receiving this
    command.  Raising the command to the known weak engine therefore restores
    equal effective thrust without changing the speed PID's common demand.
    Unknown or unsafe configuration disables the compensation fail-closed.
    """
    if not math.isfinite(throttle_norm):
        return math.nan, math.nan, False, "nonfinite_throttle"
    common = clamp(throttle_norm, 0.0, 1.0)
    if not active or not config.engine_asymmetry_throttle_compensation_enabled:
        return common, common, False, "disabled"
    weak_engine = config.engine_asymmetry_weak_engine.strip().lower()
    scale = config.engine_asymmetry_weak_engine_command_scale
    if weak_engine not in {"left", "right"}:
        return common, common, False, "invalid_weak_engine"
    if not math.isfinite(scale) or not 0.5 <= scale <= 1.0:
        return common, common, False, "invalid_command_scale"
    if scale >= 0.999999:
        return common, common, False, "unity_command_scale"
    weak_command = clamp(common / scale, 0.0, 1.0)
    if weak_engine == "left":
        return weak_command, common, True, "left"
    return common, weak_command, True, "right"


class CascadedApproachController:
    """Live cascaded approach controller.

    Vertical and lateral guidance are explicit cascades.  Only the speed loop
    uses the generic PID primitive; the legacy glideslope/localizer PID blocks
    remain loadable in old profiles for compatibility but are not executable
    control loops.
    """

    def __init__(self, config: ControllerConfig) -> None:
        self.config = config
        self.speed_pid = PID(config.speed)
        # The XPPython bridge rejects replayed per-source UDP sequences.  A
        # fresh controller process must therefore start after the previous
        # process's last packet without requiring an in-simulator script reload.
        self.sequence = (time.monotonic_ns() // 1_000_000) & 0xFFFFFFFF
        self._last_time = time.monotonic()
        self._last_sim_time_s: float | None = None
        self.phase = "INTERCEPT"
        self._unsafe_approach_elapsed_s = 0.0
        self._guidance_loss_elapsed_s = 0.0
        self._abort_reason: str | None = None
        self.last_guidance: dict[str, float | str] = {}
        self._last_pitch_cmd_deg: float | None = None
        self._last_roll_cmd_deg: float | None = None
        self._last_rudder_cmd_deg: float | None = None
        self._last_energy_error_m: float | None = None
        self._filtered_energy_error_m: float | None = None
        self._energy_error_rate_mps: float = math.nan
        self._intercept_capture_sink_guard_latched = False
        self._intercept_capture_previous_vertical_speed_mps: float | None = None
        self._intercept_high_path_recovery_latched = False
        self._approach_high_path_recovery_entry_distance_m: float | None = None
        self._intercept_capture_auto_offset_m: float | None = None
        self._intercept_capture_auto_start_distance_m: float | None = None
        self._large_offset_latched = False
        self._large_offset_initial_sign = 0.0
        self._final_axis_centerline_latched = False
        self._final_axis_centerline_latch_reason = "off"
        self._last_lateral_deviation_m: float | None = None
        self._last_lateral_abs_m: float | None = None
        self._last_lateral_time_s: float | None = None
        self._last_distance_to_threshold_m: float | None = None

    def _reset_for_teleport(self) -> None:
        """Discard dynamic controller state when X-Plane starts a new episode."""
        self.phase = "INTERCEPT"
        self.speed_pid.reset()
        self._unsafe_approach_elapsed_s = 0.0
        self._guidance_loss_elapsed_s = 0.0
        self._abort_reason = None
        self._last_pitch_cmd_deg = None
        self._last_roll_cmd_deg = None
        self._last_rudder_cmd_deg = None
        self._last_energy_error_m = None
        self._filtered_energy_error_m = None
        self._energy_error_rate_mps = math.nan
        self._intercept_capture_sink_guard_latched = False
        self._intercept_capture_previous_vertical_speed_mps = None
        self._intercept_high_path_recovery_latched = False
        self._approach_high_path_recovery_entry_distance_m = None
        self._intercept_capture_auto_offset_m = None
        self._intercept_capture_auto_start_distance_m = None
        self._large_offset_latched = False
        self._large_offset_initial_sign = 0.0
        self._final_axis_centerline_latched = False
        self._final_axis_centerline_latch_reason = "teleport_reset"
        self._last_lateral_deviation_m = None
        self._last_lateral_abs_m = None
        self._last_lateral_time_s = None

    def prime_startup_handoff(self, command: ControlCommand, state: SimulatorState | None = None) -> None:
        """Seed command-rate limiters from the final STARTUP_STABILIZE output.

        A high-path spawn may need a descent immediately after handoff.  In
        that case a positive startup target is not carried through the pitch
        slew limiter; this prevents a bounded recovery assist from becoming a
        short, unintended climb command in the approach cascade.
        """
        if math.isfinite(command.elevator_cmd_g):
            pitch_seed_deg = command.elevator_cmd_g
            high_path_threshold_m = max(
                self.config.startup_command_stabilize_high_path_handoff_error_m,
                0.0,
            )
            if state is not None and high_path_threshold_m > 0.0:
                geometric_ready, _reference_m, geometric_error_m, _nominal_vs_mps, _correction_mps = (
                    self._geometric_profile(state)
                )
                if (
                    geometric_ready
                    and math.isfinite(geometric_error_m)
                    and geometric_error_m <= -high_path_threshold_m
                ):
                    high_path_seed_ceiling_deg = clamp(
                        self.config.startup_command_stabilize_high_path_handoff_max_pitch_seed_deg,
                        -self.config.max_pitch_command_deg,
                        self.config.max_pitch_command_deg,
                    )
                    pitch_seed_deg = min(pitch_seed_deg, high_path_seed_ceiling_deg)
            self._last_pitch_cmd_deg = clamp(
                pitch_seed_deg,
                -self.config.max_pitch_command_deg,
                self.config.max_pitch_command_deg,
            )
        if math.isfinite(command.aileron_cmd_deg):
            self._last_roll_cmd_deg = clamp(
                command.aileron_cmd_deg,
                -self.config.max_roll_command_deg,
                self.config.max_roll_command_deg,
            )

    @staticmethod
    def _slew_limit(current: float, previous: float | None, max_rate: float, dt_s: float) -> float:
        if previous is None or not math.isfinite(max_rate):
            return current
        max_delta = max(max_rate, 0.0) * max(dt_s, 0.0)
        return clamp(current, previous - max_delta, previous + max_delta)

    def _glideslope_vs_error_correction_mps(self, state: SimulatorState) -> tuple[float, float, float]:
        raw_error_dots = state.glideslope_deviation_dots
        if not math.isfinite(raw_error_dots):
            return math.nan, math.nan, math.nan

        signed_error_dots = self.config.glideslope_vertical_sign * raw_error_dots
        deadband_dots = max(self.config.glideslope_error_deadband_dots, 0.0)
        shaped_error_dots = math.copysign(max(abs(signed_error_dots) - deadband_dots, 0.0), signed_error_dots)
        active_gain = self.config.glideslope_vs_error_gain_mps_per_dot
        far_distance_m = self.config.glideslope_vs_error_gain_far_distance_m
        near_distance_m = self.config.glideslope_vs_error_gain_near_distance_m
        if (
            math.isfinite(state.distance_to_threshold_m)
            and math.isfinite(far_distance_m)
            and far_distance_m > near_distance_m
            and far_distance_m > 0.0
        ):
            near_blend = clamp(
                (far_distance_m - state.distance_to_threshold_m) / (far_distance_m - near_distance_m),
                0.0,
                1.0,
            )
            active_gain += near_blend * (
                self.config.glideslope_vs_error_gain_near_mps_per_dot - active_gain
            )
        if shaped_error_dots < 0.0:
            active_gain *= max(self.config.glideslope_vs_error_negative_gain_scale, 0.0)

        correction_limit_mps = max(self.config.glideslope_vs_error_correction_limit_mps, 0.0)
        correction_mps = active_gain * shaped_error_dots
        if math.isfinite(correction_limit_mps):
            correction_mps = clamp(correction_mps, -correction_limit_mps, correction_limit_mps)
        return correction_mps, active_gain, shaped_error_dots

    def _effective_glideslope_vs_gain(self, state: SimulatorState) -> float:
        """Reduce vertical-speed feedback only outside the calibrated rate envelope."""
        nominal_gain = self.config.glideslope_vs_gain
        start_mps = self.config.glideslope_vs_gain_high_rate_start_mps
        full_mps = self.config.glideslope_vs_gain_high_rate_full_mps
        if (
            not math.isfinite(state.vertical_speed_mps)
            or not math.isfinite(start_mps)
            or not math.isfinite(full_mps)
            or start_mps < 0.0
            or full_mps <= start_mps
            or abs(state.vertical_speed_mps) <= start_mps
        ):
            return nominal_gain

        progress = clamp(
            (abs(state.vertical_speed_mps) - start_mps) / (full_mps - start_mps),
            0.0,
            1.0,
        )
        smooth_progress = progress * progress * (3.0 - 2.0 * progress)
        min_scale = clamp(self.config.glideslope_vs_gain_high_rate_min_scale, 0.0, 1.0)
        return nominal_gain * (1.0 - smooth_progress * (1.0 - min_scale))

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
            + self.config.geometric_profile_altitude_bias_m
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

    def _intercept_capture_profile(
        self,
        state: SimulatorState,
        geometric_profile_ready: bool,
        reference_altitude_m: float,
        nominal_descent_mps: float,
    ) -> tuple[bool, float, float, float, float, float]:
        """Return a smooth line from an above-path spawn to the nominal glidepath."""
        start_distance_m = self.config.intercept_capture_start_distance_m
        release_distance_m = self.config.intercept_capture_release_distance_m
        initial_offset_m = self.config.intercept_capture_offset_m
        if self._intercept_capture_auto_offset_m is not None:
            initial_offset_m = self._intercept_capture_auto_offset_m
            start_distance_m = self._intercept_capture_auto_start_distance_m or start_distance_m
        if (
            not geometric_profile_ready
            or not math.isfinite(state.distance_to_threshold_m)
            or abs(initial_offset_m) <= 1e-6
            or start_distance_m <= release_distance_m
            # The capture line has reached the nominal glidepath.  Continuing
            # to apply its extra descent below the release point leaves a
            # hidden vertical bias in the final segment.
            or state.distance_to_threshold_m <= release_distance_m
        ):
            return False, math.nan, math.nan, math.nan, math.nan, math.nan

        span_m = start_distance_m - release_distance_m
        progress = clamp((start_distance_m - state.distance_to_threshold_m) / span_m, 0.0, 1.0)
        offset_m = initial_offset_m * (1.0 - progress)
        speed_for_profile_mps = (
            state.ground_speed_mps
            if math.isfinite(state.ground_speed_mps) and state.ground_speed_mps > 20.0
            else state.indicated_airspeed_mps
        )
        extra_descent_mps = (
            initial_offset_m * speed_for_profile_mps / span_m
            if math.isfinite(speed_for_profile_mps)
            else 0.0
        )
        capture_reference_m = reference_altitude_m + offset_m
        capture_error_m = capture_reference_m - state.baro_altitude_m
        capture_vs_correction_mps = clamp(
            self.config.geometric_profile_vs_gain * capture_error_m,
            -self.config.geometric_profile_vs_correction_limit_mps,
            self.config.geometric_profile_vs_correction_limit_mps,
        )
        target_vs_mps = nominal_descent_mps - extra_descent_mps + capture_vs_correction_mps
        if math.isfinite(self.config.intercept_capture_max_descent_mps):
            target_vs_mps = max(target_vs_mps, -abs(self.config.intercept_capture_max_descent_mps))
        return (
            True,
            capture_reference_m,
            capture_error_m,
            target_vs_mps,
            offset_m,
            extra_descent_mps,
        )

    def _intercept_approach_vertical_blend(
        self,
        state: SimulatorState,
        geometric_profile_ready: bool,
        nominal_profile_vs_mps: float,
        profile_vs_correction_mps: float,
    ) -> tuple[bool, float, float, float]:
        """Blend the capture-line pitch law into the final vertical law before handoff."""
        blend_distance_m = self.config.intercept_approach_vertical_blend_distance_m
        release_distance_m = self.config.intercept_capture_release_distance_m
        if (
            blend_distance_m <= 0.0
            or release_distance_m < 0.0
            or not math.isfinite(state.distance_to_threshold_m)
            or not math.isfinite(state.vertical_speed_mps)
            or not math.isfinite(state.pitch_deg)
            or not math.isfinite(state.q_deg_s)
        ):
            return False, 0.0, math.nan, math.nan

        start_distance_m = release_distance_m + blend_distance_m
        progress = clamp(
            (start_distance_m - state.distance_to_threshold_m) / blend_distance_m,
            0.0,
            1.0,
        )
        if progress <= 0.0:
            return False, 0.0, math.nan, math.nan

        # Smoothstep keeps the command and its first derivative continuous at
        # both ends of the pre-handoff window.
        weight = progress * progress * (3.0 - 2.0 * progress)
        speed_for_path_mps = (
            state.ground_speed_mps
            if math.isfinite(state.ground_speed_mps) and state.ground_speed_mps > 20.0
            else state.indicated_airspeed_mps
        )
        if not math.isfinite(speed_for_path_mps) or speed_for_path_mps <= 0.0:
            return False, 0.0, math.nan, math.nan
        nominal_descent_mps = -speed_for_path_mps * math.tan(
            math.radians(self.config.glideslope_nominal_deg)
        )
        gs_error_correction_mps, _, _ = self._glideslope_vs_error_correction_mps(state)
        if math.isfinite(gs_error_correction_mps):
            ils_target_vs_mps = nominal_descent_mps - gs_error_correction_mps
        else:
            ils_target_vs_mps = math.nan
        if geometric_profile_ready and math.isfinite(ils_target_vs_mps):
            geometric_target_vs_mps = nominal_profile_vs_mps + profile_vs_correction_mps
            ils_blend = clamp(self.config.geometric_profile_ils_blend, 0.0, 1.0)
            target_vs_mps = (
                ils_blend * ils_target_vs_mps
                + (1.0 - ils_blend) * geometric_target_vs_mps
            )
        elif geometric_profile_ready:
            # Keep using the known geometric path until the receiver exposes
            # a usable GS deviation. This avoids injecting NaN or a blind ILS
            # target into the pre-handoff law.
            target_vs_mps = nominal_profile_vs_mps + profile_vs_correction_mps
        else:
            target_vs_mps = ils_target_vs_mps
        if not math.isfinite(target_vs_mps):
            return False, 0.0, math.nan, math.nan
        target_vs_mps = clamp(
            target_vs_mps,
            -self.config.max_glideslope_descent_mps,
            self.config.max_glideslope_climb_mps,
        )
        pitch_cmd_deg = (
            self.config.approach_pitch_base_deg
            + self.config.glideslope_vs_gain * (target_vs_mps - state.vertical_speed_mps)
            - self.config.pitch_attitude_damping_gain * state.pitch_deg
            - self.config.pitch_rate_damping_gain * state.q_deg_s
        )
        return True, weight, target_vs_mps, clamp(
            pitch_cmd_deg,
            -self.config.max_pitch_command_deg,
            self.config.max_pitch_command_deg,
        )

    def _arm_auto_intercept_capture(
        self,
        state: SimulatorState,
        geometric_profile_ready: bool,
        geometric_altitude_error_m: float,
    ) -> None:
        """Latch a bounded capture line from the observed spawn state to the glidepath."""
        if (
            self._intercept_capture_auto_offset_m is not None
            or self.phase != "INTERCEPT"
            or not self.config.intercept_capture_auto_offset_enabled
            or abs(self.config.intercept_capture_offset_m) > 1e-6
            or not geometric_profile_ready
            or not math.isfinite(geometric_altitude_error_m)
            or not math.isfinite(state.distance_to_threshold_m)
        ):
            return
        release_distance_m = self.config.intercept_capture_release_distance_m
        if state.distance_to_threshold_m <= release_distance_m:
            return
        offset_limit_m = max(self.config.intercept_capture_auto_offset_limit_m, 0.0)
        if offset_limit_m <= 0.0:
            return
        # geometric_altitude_error_m is reference minus actual altitude. A
        # positive capture offset therefore reproduces the current above-path
        # spawn altitude at the start of the constructed line.
        initial_offset_m = clamp(-geometric_altitude_error_m, -offset_limit_m, offset_limit_m)
        if abs(initial_offset_m) < max(self.config.intercept_capture_auto_offset_min_abs_m, 0.0):
            return
        self._intercept_capture_auto_offset_m = initial_offset_m
        self._intercept_capture_auto_start_distance_m = state.distance_to_threshold_m

    def _final_below_profile_guard_active(self, state: SimulatorState, altitude_error_m: float) -> bool:
        return (
            self.config.geometric_glideslope_enabled
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_below_profile_guard_distance_m
            and math.isfinite(altitude_error_m)
            and altitude_error_m >= self.config.final_below_profile_guard_error_m
        )

    def _final_above_profile_guard_active(self, state: SimulatorState, altitude_error_m: float) -> bool:
        return (
            self.config.geometric_glideslope_enabled
            and self.config.final_above_profile_guard_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_above_profile_guard_distance_m
            and math.isfinite(altitude_error_m)
            and altitude_error_m <= -self.config.final_above_profile_guard_error_m
        )

    def _energy_trend(self, altitude_error_m: float, dt_s: float) -> tuple[float, float, float]:
        if not math.isfinite(altitude_error_m):
            self._last_energy_error_m = None
            self._filtered_energy_error_m = None
            self._energy_error_rate_mps = math.nan
            return math.nan, math.nan, math.nan

        alpha = clamp(self.config.above_profile_energy_guard_trend_alpha, 0.0, 1.0)
        previous_filtered = self._filtered_energy_error_m
        if previous_filtered is None or not math.isfinite(previous_filtered):
            filtered = altitude_error_m
            rate_mps = math.nan
        else:
            filtered = previous_filtered + alpha * (altitude_error_m - previous_filtered)
            rate_mps = (filtered - previous_filtered) / max(dt_s, self.config.min_dt_s, 1e-3)
        self._last_energy_error_m = altitude_error_m
        self._filtered_energy_error_m = filtered
        self._energy_error_rate_mps = rate_mps

        lead_time_s = max(self.config.above_profile_energy_guard_lead_time_s, 0.0)
        projected = filtered + (rate_mps * lead_time_s if math.isfinite(rate_mps) else 0.0)
        return filtered, rate_mps, projected

    def _above_profile_energy_guard_active(
        self,
        state: SimulatorState,
        altitude_error_m: float,
        projected_altitude_error_m: float,
    ) -> tuple[bool, str]:
        common_ready = (
            self.config.geometric_glideslope_enabled
            and self.config.above_profile_energy_guard_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.above_profile_energy_guard_distance_m
            and math.isfinite(altitude_error_m)
            and math.isfinite(state.vertical_speed_mps)
            and math.isfinite(state.indicated_airspeed_mps)
            and state.indicated_airspeed_mps >= self.config.above_profile_energy_guard_min_ias_mps
        )
        if not common_ready:
            return False, "off"

        if self.config.above_profile_energy_guard_require_ils_alignment:
            ils_error_dots = (
                self.config.glideslope_vertical_sign * state.glideslope_deviation_dots
            )
            ils_deadband_dots = max(self.config.glideslope_error_deadband_dots, 0.0)
            if math.isfinite(ils_error_dots) and ils_error_dots < -ils_deadband_dots:
                return False, "ils_conflict"

        instant_active = (
            altitude_error_m <= -self.config.above_profile_energy_guard_error_m
            and state.vertical_speed_mps >= self.config.above_profile_energy_guard_min_vs_mps
        )
        if instant_active:
            return True, "instant"

        lead_error_m = self.config.above_profile_energy_guard_lead_error_m
        lead_active = (
            self.config.above_profile_energy_guard_lead_time_s > 0.0
            and lead_error_m > 0.0
            and math.isfinite(projected_altitude_error_m)
            and projected_altitude_error_m <= -lead_error_m
            and state.vertical_speed_mps >= self.config.above_profile_energy_guard_lead_min_vs_mps
        )
        if lead_active:
            return True, "trend_lead"
        return False, "off"

    def _above_profile_capture_active(self, state: SimulatorState, altitude_error_m: float) -> bool:
        return (
            self.config.geometric_glideslope_enabled
            and self.config.above_profile_capture_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.above_profile_capture_distance_m
            and math.isfinite(altitude_error_m)
            and altitude_error_m <= -self.config.above_profile_capture_error_m
            and math.isfinite(state.vertical_speed_mps)
            and state.vertical_speed_mps >= self.config.above_profile_capture_min_vs_mps
            and state.vertical_speed_mps > -self.config.above_profile_capture_max_descent_mps
            and math.isfinite(state.indicated_airspeed_mps)
            and state.indicated_airspeed_mps >= self.config.above_profile_capture_min_ias_mps
        )

    def _apply_above_profile_capture_target(self, target_vs_mps: float) -> float:
        min_descent_mps = -abs(self.config.above_profile_capture_max_descent_mps)
        target_descent_mps = -abs(self.config.above_profile_capture_target_vs_mps)
        if min_descent_mps > target_descent_mps:
            min_descent_mps, target_descent_mps = target_descent_mps, min_descent_mps
        return clamp(target_vs_mps, min_descent_mps, target_descent_mps)

    def _approach_high_path_recovery_blend_scale(self, state: SimulatorState) -> float:
        """Ramp a retained recovery director in after the phase handoff.

        The temporary INTERCEPT capture line can already demand descent when
        APPROACH starts.  Applying the additional recovery director at full
        authority on the same tick produces a discontinuity in the vertical
        command.  The schedule is opt-in and defaults to the historic
        immediate behaviour.
        """
        blend_distance_m = max(
            0.0,
            self.config.intercept_capture_high_path_recovery_approach_blend_distance_m,
        )
        if (
            self.phase != "APPROACH"
            or blend_distance_m <= 0.0
            or not math.isfinite(state.distance_to_threshold_m)
        ):
            return 1.0
        if self._approach_high_path_recovery_entry_distance_m is None:
            self._approach_high_path_recovery_entry_distance_m = state.distance_to_threshold_m
        travelled_m = max(
            0.0,
            self._approach_high_path_recovery_entry_distance_m - state.distance_to_threshold_m,
        )
        return clamp(travelled_m / blend_distance_m, 0.0, 1.0)

    def _intercept_high_path_recovery(
        self,
        state: SimulatorState,
        altitude_error_m: float,
    ) -> tuple[bool, float, float, bool, float]:
        """Return a latched, fading high-path recovery demand for INTERCEPT.

        Unlike the legacy capture flag, a recovery already descending toward the
        path is not dropped solely because its vertical speed becomes large.
        The latch releases only after the geometric height error itself has
        returned inside a smaller, explicitly configured band.
        """
        config = self.config
        enabled = (
            config.intercept_capture_high_path_recovery_enabled
            and config.geometric_glideslope_enabled
            and config.above_profile_capture_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= config.above_profile_capture_distance_m
            and math.isfinite(altitude_error_m)
            and math.isfinite(state.indicated_airspeed_mps)
            and state.indicated_airspeed_mps >= config.above_profile_capture_min_ias_mps
        )
        latch_release_error_m = max(0.0, config.intercept_capture_high_path_recovery_release_error_m)
        if self._intercept_high_path_recovery_latched:
            self._intercept_high_path_recovery_latched = (
                enabled and altitude_error_m <= -latch_release_error_m
            )
        elif enabled and self._above_profile_capture_active(state, altitude_error_m):
            self._intercept_high_path_recovery_latched = True

        if not self._intercept_high_path_recovery_latched:
            return False, 0.0, 0.0, False, 0.0

        approach_blend_scale = self._approach_high_path_recovery_blend_scale(state)

        oversink_limit_mps = max(
            0.0,
            config.intercept_capture_high_path_recovery_oversink_limit_mps,
        )
        oversink_limited = (
            oversink_limit_mps > 0.0
            and math.isfinite(state.vertical_speed_mps)
            and state.vertical_speed_mps <= -oversink_limit_mps
        )
        if oversink_limited:
            # Preserve the height-error latch, but do not demand more descent
            # while the aircraft is already descending faster than its safe
            # configured recovery rate.
            return True, 0.0, 0.0, True, approach_blend_scale

        # Latch hysteresis and demand onset are independent.  Keeping the
        # legacy fallback above makes existing profiles bit-for-bit equivalent,
        # while a new profile can retain the latch through a zero-demand band.
        demand_start_error_m = max(
            latch_release_error_m,
            config.intercept_capture_high_path_recovery_demand_start_error_m,
        )
        excess_m = max(0.0, -altitude_error_m - demand_start_error_m)
        extra_descent_mps = clamp(
            config.intercept_capture_high_path_recovery_target_vs_gain_per_m * excess_m,
            0.0,
            max(0.0, config.intercept_capture_high_path_recovery_max_extra_descent_mps),
        )
        pitch_assist_deg = -clamp(
            config.intercept_capture_high_path_recovery_pitch_gain_deg_per_m * excess_m,
            0.0,
            max(0.0, config.intercept_capture_high_path_recovery_max_pitch_assist_deg),
        )
        return (
            True,
            extra_descent_mps * approach_blend_scale,
            pitch_assist_deg * approach_blend_scale,
            False,
            approach_blend_scale,
        )

    def _real_profile_vs_damper_active(self, state: SimulatorState, unbiased_altitude_error_m: float) -> bool:
        return (
            self.config.geometric_glideslope_enabled
            and self.config.real_profile_vs_damper_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.real_profile_vs_damper_distance_m
            and math.isfinite(unbiased_altitude_error_m)
            and self.config.real_profile_vs_damper_min_error_m
            <= unbiased_altitude_error_m
            <= self.config.real_profile_vs_damper_max_error_m
            and math.isfinite(state.vertical_speed_mps)
            and state.vertical_speed_mps >= self.config.real_profile_vs_damper_activate_vs_mps
            and math.isfinite(state.indicated_airspeed_mps)
            and state.indicated_airspeed_mps >= self.config.real_profile_vs_damper_min_ias_mps
        )

    def _final_lateral_relax_active(self, state: SimulatorState) -> tuple[bool, float, str]:
        if (
            self.config.final_lateral_relax_distance_m <= 0.0
            or not math.isfinite(state.distance_to_threshold_m)
            or state.distance_to_threshold_m > self.config.final_lateral_relax_distance_m
            or self.phase not in {"INTERCEPT", "APPROACH", "FLARE"}
        ):
            return False, 1.0, "off"

        checks = [
            (
                "lateral",
                state.lateral_deviation_m,
                self.config.final_lateral_relax_lateral_m,
            ),
            (
                "hdef",
                state.localizer_deviation_dots,
                self.config.final_lateral_relax_hdef_dots,
            ),
            (
                "heading",
                state.heading_error_deg,
                self.config.final_lateral_relax_heading_error_deg,
            ),
        ]
        for name, value, limit in checks:
            if math.isfinite(limit) and (not math.isfinite(value) or abs(value) > limit):
                return False, 1.0, f"{name}_outside_gate"

        progress = 1.0 - clamp(
            state.distance_to_threshold_m / max(self.config.final_lateral_relax_distance_m, 1.0),
            0.0,
            1.0,
        )
        min_scale = clamp(self.config.final_lateral_relax_min_scale, 0.0, 1.0)
        scale = 1.0 - progress * (1.0 - min_scale)
        return True, scale, "active"

    def _final_pitch_relax_active(self, state: SimulatorState, geometric_altitude_error_m: float) -> bool:
        return (
            self.config.final_pitch_relax_distance_m > 0.0
            and self.phase in {"INTERCEPT", "APPROACH", "FLARE"}
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_pitch_relax_distance_m
            and math.isfinite(geometric_altitude_error_m)
            and abs(geometric_altitude_error_m) <= self.config.final_pitch_relax_abs_error_m
        )

    def update(self, state: SimulatorState) -> ControlCommand:
        now = time.monotonic()
        wall_dt_s = now - self._last_time
        self._last_time = now
        sim_dt_s = (
            state.sim_time_s - self._last_sim_time_s
            if math.isfinite(state.sim_time_s) and self._last_sim_time_s is not None
            else math.nan
        )
        if math.isfinite(state.sim_time_s):
            self._last_sim_time_s = state.sim_time_s

        # The batch runner intentionally starts the bridge before requesting a
        # spawn, so it can keep command ownership. A physically impossible
        # distance jump during one bridge tick is therefore a new aircraft
        # state, not a manoeuvre within the current approach. Carrying phase,
        # slew, or speed-PID memory over that boundary can send a stale
        # nose-down command immediately after the teleport.
        current_distance_m = state.distance_to_threshold_m
        if (
            math.isfinite(current_distance_m)
            and self._last_distance_to_threshold_m is not None
            and math.isfinite(sim_dt_s)
            and 0.0 < sim_dt_s <= 0.5
            and abs(current_distance_m - self._last_distance_to_threshold_m) >= 5000.0
        ):
            self._reset_for_teleport()
        if math.isfinite(current_distance_m):
            self._last_distance_to_threshold_m = current_distance_m
        if math.isfinite(sim_dt_s) and sim_dt_s > 0.0:
            dt_s = clamp(sim_dt_s, self.config.min_dt_s, self.config.max_dt_s)
            control_dt_source = "sim_time"
        else:
            dt_s = clamp(wall_dt_s, self.config.min_dt_s, self.config.max_dt_s)
            control_dt_source = "wall_time_fallback"
        lateral_closure_rate_mps = math.nan
        current_lateral_abs_m = (
            abs(state.lateral_deviation_m) if math.isfinite(state.lateral_deviation_m) else math.nan
        )
        if (
            math.isfinite(current_lateral_abs_m)
            and math.isfinite(state.sim_time_s)
            and self._last_lateral_abs_m is not None
            and self._last_lateral_time_s is not None
        ):
            lateral_dt_s = state.sim_time_s - self._last_lateral_time_s
            if math.isfinite(lateral_dt_s) and lateral_dt_s > 1e-3:
                lateral_closure_rate_mps = (self._last_lateral_abs_m - current_lateral_abs_m) / lateral_dt_s

        valid_weight_on_wheels = bool(state.weight_on_wheels) and (
            not math.isfinite(state.radio_altitude_m)
            or state.radio_altitude_m <= self.config.wow_valid_radio_altitude_m
        )
        rollout_distance_ready = (
            not math.isfinite(state.distance_to_threshold_m)
            or state.distance_to_threshold_m <= self.config.rollout_max_distance_before_threshold_m
        )

        if valid_weight_on_wheels and rollout_distance_ready:
            self.phase = "ROLLOUT"
        elif (
            self.phase == "ROLLOUT"
            and math.isfinite(state.radio_altitude_m)
            and state.radio_altitude_m > max(self.config.flare_radio_altitude_m * 2.0, 80.0)
        ):
            self.phase = "INTERCEPT"
            self.speed_pid.reset()

        (
            geometric_profile_ready,
            reference_altitude_m,
            geometric_altitude_error_m,
            nominal_profile_vs_mps,
            profile_vs_correction_mps,
        ) = self._geometric_profile(state)
        unbiased_geometric_altitude_error_m = (
            geometric_altitude_error_m - self.config.geometric_profile_altitude_bias_m
            if math.isfinite(geometric_altitude_error_m)
            else math.nan
        )
        above_profile_energy_guard_error_m = (
            unbiased_geometric_altitude_error_m
            if self.config.above_profile_energy_guard_use_unbiased_error
            else geometric_altitude_error_m
        )
        above_profile_capture_error_m = (
            unbiased_geometric_altitude_error_m
            if self.config.above_profile_capture_use_unbiased_error
            else geometric_altitude_error_m
        )
        real_profile_vs_damper_active = (
            self.phase in {"INTERCEPT", "APPROACH"}
            and self._real_profile_vs_damper_active(
                state,
                unbiased_geometric_altitude_error_m,
            )
        )
        (
            energy_filtered_error_m,
            energy_error_rate_mps,
            energy_projected_error_m,
        ) = self._energy_trend(above_profile_energy_guard_error_m, dt_s)

        localizer_signal_valid = math.isfinite(state.localizer_deviation_dots)
        heading_capture_ok = math.isfinite(state.heading_error_deg) and abs(
            state.heading_error_deg
        ) <= self.config.intercept_heading_arm_deg
        lateral_capture_ok = (
            not math.isfinite(self.config.intercept_lateral_arm_m)
            or not math.isfinite(state.lateral_deviation_m)
            or abs(state.lateral_deviation_m) <= self.config.intercept_lateral_arm_m
        )
        distance_capture_ok = (
            not math.isfinite(self.config.intercept_max_distance_m)
            or not math.isfinite(state.distance_to_threshold_m)
            or state.distance_to_threshold_m <= self.config.intercept_max_distance_m
        )
        localizer_signal_captured = (
            localizer_signal_valid
            and abs(state.localizer_deviation_dots) <= self.config.intercept_localizer_arm_dots
            and heading_capture_ok
            and lateral_capture_ok
            and distance_capture_ok
        )
        geometric_lateral_capture_arm_m = self.config.intercept_lateral_arm_m
        if not math.isfinite(geometric_lateral_capture_arm_m):
            if self.config.large_offset_lateral_enabled and math.isfinite(self.config.large_offset_lateral_release_m):
                geometric_lateral_capture_arm_m = self.config.large_offset_lateral_release_m
            elif self.config.geometric_lateral_enabled and math.isfinite(self.config.geometric_lateral_min_abs_lateral_m):
                geometric_lateral_capture_arm_m = self.config.geometric_lateral_min_abs_lateral_m
        geometric_lateral_captured = (
            not localizer_signal_valid
            and self.config.geometric_lateral_enabled
            and heading_capture_ok
            and math.isfinite(state.lateral_deviation_m)
            and math.isfinite(geometric_lateral_capture_arm_m)
            and abs(state.lateral_deviation_m) <= geometric_lateral_capture_arm_m
            and distance_capture_ok
        )
        localizer_captured = localizer_signal_captured or geometric_lateral_captured
        geometric_glideslope_ready = (
            geometric_profile_ready
            and math.isfinite(geometric_altitude_error_m)
            and abs(geometric_altitude_error_m) <= self.config.intercept_geometric_glideslope_arm_m
        )
        self._arm_auto_intercept_capture(
            state,
            geometric_profile_ready,
            geometric_altitude_error_m,
        )
        ils_glideslope_ready = (
            math.isfinite(state.glideslope_deviation_dots)
            and abs(state.glideslope_deviation_dots) <= self.config.intercept_glideslope_arm_dots
        )
        glideslope_ready = (
            geometric_glideslope_ready
            if self.config.intercept_require_geometric_glideslope
            else ils_glideslope_ready or geometric_glideslope_ready
        )
        active_intercept_capture_offset_m = (
            self._intercept_capture_auto_offset_m
            if self._intercept_capture_auto_offset_m is not None
            else self.config.intercept_capture_offset_m
        )
        active_intercept_capture_start_distance_m = (
            self._intercept_capture_auto_start_distance_m
            if self._intercept_capture_auto_start_distance_m is not None
            else self.config.intercept_capture_start_distance_m
        )
        intercept_capture_release_required = (
            abs(active_intercept_capture_offset_m) > 1e-6
            and active_intercept_capture_start_distance_m
            and active_intercept_capture_start_distance_m
            > self.config.intercept_capture_release_distance_m
        )
        intercept_capture_release_ready = (
            not intercept_capture_release_required
            or (
                math.isfinite(state.distance_to_threshold_m)
                and state.distance_to_threshold_m <= self.config.intercept_capture_release_distance_m
            )
        )
        if (
            self.phase == "INTERCEPT"
            and localizer_captured
            and glideslope_ready
            and intercept_capture_release_ready
        ):
            self.phase = "APPROACH"

        vertical_guidance_available = math.isfinite(state.glideslope_deviation_dots) or geometric_profile_ready
        lateral_guidance_available = math.isfinite(state.localizer_deviation_dots) or (
            math.isfinite(state.lateral_deviation_m) and math.isfinite(state.heading_error_deg)
        )
        if self.phase == "APPROACH" and (not vertical_guidance_available or not lateral_guidance_available):
            self._guidance_loss_elapsed_s += dt_s
        else:
            self._guidance_loss_elapsed_s = 0.0

        inside_unstable_gate = (
            self.phase == "APPROACH"
            and self.config.abort_on_unstable_approach
            and math.isfinite(state.radio_altitude_m)
            and self.config.unstable_approach_min_radio_altitude_m
            <= state.radio_altitude_m
            <= self.config.unstable_approach_max_radio_altitude_m
        )
        unstable_reasons: list[str] = []
        if inside_unstable_gate:
            if (
                math.isfinite(state.lateral_deviation_m)
                and abs(state.lateral_deviation_m) > self.config.unstable_approach_max_lateral_m
            ):
                unstable_reasons.append("lateral_deviation")
            if (
                math.isfinite(state.heading_error_deg)
                and abs(state.heading_error_deg) > self.config.unstable_approach_max_heading_error_deg
            ):
                unstable_reasons.append("heading_error")
            if (
                math.isfinite(unbiased_geometric_altitude_error_m)
                and abs(unbiased_geometric_altitude_error_m)
                > self.config.unstable_approach_max_geometric_error_m
            ):
                unstable_reasons.append("glidepath_error")
        if unstable_reasons:
            self._unsafe_approach_elapsed_s += dt_s
        else:
            self._unsafe_approach_elapsed_s = 0.0

        if (
            self.phase == "APPROACH"
            and self._guidance_loss_elapsed_s >= max(self.config.guidance_loss_timeout_s, 0.0)
        ):
            self.phase = "ABORT"
            self._abort_reason = "guidance_loss"
        elif (
            self.phase == "APPROACH"
            and unstable_reasons
            and self._unsafe_approach_elapsed_s >= max(self.config.unstable_approach_timeout_s, 0.0)
        ):
            self.phase = "ABORT"
            self._abort_reason = "unstable_" + "+".join(unstable_reasons)

        if self.phase == "ABORT":
            self.speed_pid.reset()
            self.last_guidance = {
                "vertical_guidance_mode": "abort_neutralize",
                "abort_reason": self._abort_reason or "unknown",
                "guidance_loss_elapsed_s": self._guidance_loss_elapsed_s,
                "unstable_approach_elapsed_s": self._unsafe_approach_elapsed_s,
                "control_dt_s": dt_s,
                "control_dt_source": control_dt_source,
            }
            # The XPPython bridge rejects an empty mask.  Send a finite,
            # attitude-neutral command so the bridge clears any prior yoke
            # deflection and trim before the collector terminates this run.
            return ControlCommand(
                control_valid_mask=(
                    CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON | CONTROL_VALID_AIRBRAKE
                ),
                control_mode=0,
                elevator_cmd_g=clamp(state.pitch_deg, -15.0, 15.0),
                aileron_cmd_deg=clamp(state.roll_deg, -30.0, 30.0),
                airbrake_cmd_mm=0.0,
            )

        if (
            self.config.flare_enabled
            and self.phase == "APPROACH"
            and math.isfinite(state.radio_altitude_m)
            and state.radio_altitude_m <= self.config.flare_radio_altitude_m
            and (
                not math.isfinite(state.distance_to_threshold_m)
                or state.distance_to_threshold_m <= self.config.flare_max_distance_to_threshold_m
            )
        ):
            self.phase = "FLARE"

        keep_high_path_recovery_latch = (
            self.phase == "APPROACH"
            and self.config.intercept_capture_high_path_recovery_apply_in_approach
        )
        if self.phase != "INTERCEPT":
            self._intercept_capture_sink_guard_latched = False
            if not keep_high_path_recovery_latch:
                self._intercept_high_path_recovery_latched = False

        (
            intercept_capture_active,
            intercept_capture_reference_m,
            intercept_capture_error_m,
            intercept_capture_target_vs_mps,
            intercept_capture_offset_m,
            intercept_capture_extra_descent_mps,
        ) = self._intercept_capture_profile(
            state,
            geometric_profile_ready,
            reference_altitude_m,
            nominal_profile_vs_mps,
        )
        intercept_geometry_active = (
            self.phase == "INTERCEPT"
            and geometric_profile_ready
            and self.config.intercept_follow_geometric_glideslope
        )
        if not (self.phase == "INTERCEPT" and intercept_capture_active):
            self._intercept_capture_previous_vertical_speed_mps = None
        altitude_error_m = (
            intercept_capture_error_m
            if intercept_capture_active
            else (
                geometric_altitude_error_m
                if intercept_geometry_active
                else self.config.intercept_altitude_m - state.baro_altitude_m
            )
        )
        if self.phase == "INTERCEPT":
            if intercept_capture_active:
                # The temporary capture line owns the nominal handoff, but a
                # bounded high-path recovery may still be needed when the
                # aircraft later climbs above the geometric glidepath.
                legacy_above_capture_active = (
                    not self.config.intercept_capture_high_path_recovery_enabled
                    and self.config.intercept_capture_above_profile_capture_enabled
                    and self._above_profile_capture_active(state, above_profile_capture_error_m)
                )
                (
                    high_path_recovery_active,
                    high_path_recovery_extra_descent_mps,
                    high_path_recovery_pitch_assist_deg,
                    high_path_recovery_oversink_limited,
                    high_path_recovery_approach_blend_scale,
                ) = self._intercept_high_path_recovery(state, above_profile_capture_error_m)
                above_capture_active = legacy_above_capture_active or high_path_recovery_active
                if legacy_above_capture_active:
                    intercept_capture_target_vs_mps = self._apply_above_profile_capture_target(
                        intercept_capture_target_vs_mps
                    )
                elif high_path_recovery_active:
                    intercept_capture_target_vs_mps = max(
                        -abs(self.config.above_profile_capture_max_descent_mps),
                        intercept_capture_target_vs_mps - high_path_recovery_extra_descent_mps,
                    )
                # X-Plane's pitch-to-vertical-speed response has a measurable
                # multi-packet lag during this merge. Predict only additional
                # sink caused by a currently accelerating descent, then bound
                # that correction before it reaches the existing VS feedback.
                # It is off by default and intentionally has no effect on the
                # normal geometric glideslope or any lateral/energy channel.
                intercept_capture_vertical_accel_mps2 = math.nan
                intercept_capture_vs_lead_correction_mps = 0.0
                intercept_capture_predicted_vs_mps = state.vertical_speed_mps
                previous_vertical_speed_mps = self._intercept_capture_previous_vertical_speed_mps
                if (
                    self.config.intercept_capture_vs_lead_enabled
                    and math.isfinite(state.vertical_speed_mps)
                    and previous_vertical_speed_mps is not None
                    and math.isfinite(previous_vertical_speed_mps)
                    and dt_s > 1e-3
                ):
                    intercept_capture_vertical_accel_mps2 = clamp(
                        (state.vertical_speed_mps - previous_vertical_speed_mps) / dt_s,
                        -10.0,
                        10.0,
                    )
                    intercept_capture_vs_lead_correction_mps = clamp(
                        max(0.0, -intercept_capture_vertical_accel_mps2)
                        * max(0.0, self.config.intercept_capture_vs_lead_time_s),
                        0.0,
                        max(0.0, self.config.intercept_capture_vs_lead_max_correction_mps),
                    )
                    intercept_capture_predicted_vs_mps = (
                        state.vertical_speed_mps - intercept_capture_vs_lead_correction_mps
                    )
                self._intercept_capture_previous_vertical_speed_mps = state.vertical_speed_mps
                vertical_speed_error_mps = (
                    intercept_capture_target_vs_mps - intercept_capture_predicted_vs_mps
                )
                intercept_vertical_damping_deg = (
                    -self.config.pitch_attitude_damping_gain * state.pitch_deg
                    - self.config.pitch_rate_damping_gain * state.q_deg_s
                    if self.config.intercept_vertical_damping_enabled
                    else 0.0
                )
                pitch_cmd_deg = clamp(
                    self.config.altitude_hold_kp * intercept_capture_error_m
                    + self.config.altitude_hold_vs_gain * vertical_speed_error_mps,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                pitch_cmd_deg = clamp(
                    pitch_cmd_deg + intercept_vertical_damping_deg,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                intercept_high_path_pitch_bias_deg = (
                    self.config.intercept_capture_above_profile_pitch_bias_deg
                    if legacy_above_capture_active
                    else 0.0
                )
                pitch_cmd_deg = clamp(
                    pitch_cmd_deg + intercept_high_path_pitch_bias_deg + high_path_recovery_pitch_assist_deg,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                (
                    intercept_approach_vertical_blend_active,
                    intercept_approach_vertical_blend_weight,
                    intercept_approach_vertical_blend_target_vs_mps,
                    intercept_approach_vertical_blend_pitch_cmd_deg,
                ) = self._intercept_approach_vertical_blend(
                    state,
                    geometric_profile_ready,
                    nominal_profile_vs_mps,
                    profile_vs_correction_mps,
                )
                if intercept_approach_vertical_blend_active:
                    pitch_cmd_deg += intercept_approach_vertical_blend_weight * (
                        intercept_approach_vertical_blend_pitch_cmd_deg - pitch_cmd_deg
                    )
                # A fast descent only needs arresting once the aircraft is at
                # or below the temporary capture line.  Above that line the
                # descent is how an initially high spawn merges onto the
                # glidepath; forcing nose-up there made the aircraft balloon.
                capture_line_protection_needed = (
                    math.isfinite(intercept_capture_error_m)
                    and intercept_capture_error_m
                    >= -max(0.0, self.config.intercept_capture_sink_guard_above_line_margin_m)
                )
                # The temporary auto-capture line can sit above the physical
                # glidepath. An opt-in route may keep the sink guard from
                # fighting that intentional high-path merge.
                geometric_line_protection_needed = (
                    not self.config.intercept_capture_sink_guard_require_geometric_line
                    or (
                        math.isfinite(geometric_altitude_error_m)
                        and geometric_altitude_error_m
                        >= -max(0.0, self.config.intercept_capture_sink_guard_above_line_margin_m)
                    )
                )
                capture_line_protection_needed = (
                    capture_line_protection_needed and geometric_line_protection_needed
                )
                intercept_capture_sink_guard_armed = (
                    capture_line_protection_needed
                    and
                    math.isfinite(self.config.intercept_capture_sink_guard_descent_mps)
                    and self.config.intercept_capture_sink_guard_descent_mps > 0.0
                    and math.isfinite(state.vertical_speed_mps)
                    and state.vertical_speed_mps <= -self.config.intercept_capture_sink_guard_descent_mps
                )
                release_descent_mps = clamp(
                    self.config.intercept_capture_sink_guard_release_descent_mps,
                    0.0,
                    self.config.intercept_capture_sink_guard_descent_mps,
                )
                if self._intercept_capture_sink_guard_latched:
                    self._intercept_capture_sink_guard_latched = (
                        capture_line_protection_needed
                        and math.isfinite(state.vertical_speed_mps)
                        and state.vertical_speed_mps <= -release_descent_mps
                    )
                elif intercept_capture_sink_guard_armed:
                    self._intercept_capture_sink_guard_latched = True
                intercept_capture_sink_guard_active = self._intercept_capture_sink_guard_latched
                intercept_capture_sink_guard_recovery_vs_error_mps = 0.0
                intercept_capture_sink_guard_pitch_floor_deg = 0.0
                if intercept_capture_sink_guard_active:
                    if self.config.intercept_capture_sink_guard_dynamic_enabled:
                        # Arrest only the excess sink. As the measured vertical
                        # speed recovers toward the release threshold, this
                        # floor naturally fades instead of holding a fixed
                        # nose-up command through aircraft inertia.
                        intercept_capture_sink_guard_recovery_vs_error_mps = max(
                            0.0,
                            -release_descent_mps - state.vertical_speed_mps,
                        )
                        intercept_capture_sink_guard_pitch_floor_deg = clamp(
                            self.config.intercept_capture_sink_guard_recovery_gain_deg_per_mps
                            * intercept_capture_sink_guard_recovery_vs_error_mps
                            - self.config.intercept_capture_sink_guard_recovery_pitch_rate_damping_gain
                            * state.q_deg_s,
                            0.0,
                            max(0.0, self.config.intercept_capture_sink_guard_recovery_max_pitch_deg),
                        )
                    else:
                        intercept_capture_sink_guard_pitch_floor_deg = (
                            self.config.intercept_capture_sink_guard_min_pitch_deg
                        )
                    pitch_cmd_deg = max(pitch_cmd_deg, intercept_capture_sink_guard_pitch_floor_deg)
                self.last_guidance = {
                    "vertical_guidance_mode": "intercept_capture_profile",
                    "reference_altitude_m": intercept_capture_reference_m,
                    "geometric_altitude_error_m": geometric_altitude_error_m,
                    "intercept_capture_error_m": intercept_capture_error_m,
                    "intercept_capture_offset_m": intercept_capture_offset_m,
                    "intercept_capture_offset_source": (
                        "auto_spawn"
                        if self._intercept_capture_auto_offset_m is not None
                        else "profile"
                    ),
                    "intercept_capture_extra_descent_mps": intercept_capture_extra_descent_mps,
                    "geometric_nominal_vs_mps": nominal_profile_vs_mps,
                    "geometric_target_vs_mps": intercept_capture_target_vs_mps,
                    "geometric_vs_error_mps": vertical_speed_error_mps,
                    "intercept_capture_vs_lead_enabled": float(
                        self.config.intercept_capture_vs_lead_enabled
                    ),
                    "intercept_capture_vertical_accel_mps2": intercept_capture_vertical_accel_mps2,
                    "intercept_capture_predicted_vs_mps": intercept_capture_predicted_vs_mps,
                    "intercept_capture_vs_lead_correction_mps": (
                        intercept_capture_vs_lead_correction_mps
                    ),
                    "intercept_vertical_damping_deg": intercept_vertical_damping_deg,
                    "intercept_capture_sink_guard_active": float(intercept_capture_sink_guard_active),
                    "intercept_capture_sink_guard_protection_needed": float(capture_line_protection_needed),
                    "intercept_capture_sink_guard_geometric_line_required": float(
                        self.config.intercept_capture_sink_guard_require_geometric_line
                    ),
                    "intercept_capture_sink_guard_geometric_line_protection_needed": float(
                        geometric_line_protection_needed
                    ),
                    "intercept_capture_sink_guard_above_line_margin_m": (
                        self.config.intercept_capture_sink_guard_above_line_margin_m
                    ),
                    "intercept_capture_sink_guard_release_descent_mps": release_descent_mps,
                    "intercept_capture_sink_guard_dynamic_enabled": float(
                        self.config.intercept_capture_sink_guard_dynamic_enabled
                    ),
                    "intercept_capture_sink_guard_recovery_vs_error_mps": (
                        intercept_capture_sink_guard_recovery_vs_error_mps
                    ),
                    "intercept_capture_sink_guard_pitch_floor_deg": (
                        intercept_capture_sink_guard_pitch_floor_deg
                    ),
                    "final_below_profile_guard_active": 0.0,
                    "final_above_profile_guard_active": 0.0,
                    "above_profile_capture_active": float(above_capture_active),
                    "above_profile_capture_error_m": above_profile_capture_error_m,
                    "above_profile_capture_target_vs_mps": (
                        intercept_capture_target_vs_mps if above_capture_active else math.nan
                    ),
                    "intercept_high_path_pitch_bias_deg": intercept_high_path_pitch_bias_deg,
                    "intercept_high_path_recovery_active": float(high_path_recovery_active),
                    "intercept_high_path_recovery_extra_descent_mps": high_path_recovery_extra_descent_mps,
                    "intercept_high_path_recovery_pitch_assist_deg": high_path_recovery_pitch_assist_deg,
                    "intercept_high_path_recovery_oversink_limited": float(
                        high_path_recovery_oversink_limited
                    ),
                    "intercept_high_path_recovery_approach_blend_scale": high_path_recovery_approach_blend_scale,
                    "intercept_approach_vertical_blend_active": float(
                        intercept_approach_vertical_blend_active
                    ),
                    "intercept_approach_vertical_blend_weight": intercept_approach_vertical_blend_weight,
                    "intercept_approach_vertical_blend_target_vs_mps": (
                        intercept_approach_vertical_blend_target_vs_mps
                    ),
                    "intercept_approach_vertical_blend_pitch_cmd_deg": (
                        intercept_approach_vertical_blend_pitch_cmd_deg
                    ),
                    "real_profile_vs_damper_active": 0.0,
                    "pitch_raw_cmd_deg": pitch_cmd_deg,
                }
            elif intercept_geometry_active:
                self._intercept_capture_sink_guard_latched = False
                target_vs_mps = nominal_profile_vs_mps + profile_vs_correction_mps
                # Bound the nominal geometric request before applying the
                # explicit anti-sink guards below.  Those guards deliberately
                # retain authority to command a small climb when below path.
                target_vs_mps = clamp(
                    target_vs_mps,
                    -self.config.max_glideslope_descent_mps,
                    self.config.max_glideslope_climb_mps,
                )
                final_guard_active = self._final_below_profile_guard_active(state, geometric_altitude_error_m)
                if final_guard_active:
                    target_vs_mps = max(target_vs_mps, self.config.final_below_profile_min_vs_mps)
                above_guard_active = self._final_above_profile_guard_active(state, geometric_altitude_error_m)
                if above_guard_active:
                    target_vs_mps = min(target_vs_mps, self.config.final_above_profile_target_vs_mps)
                legacy_above_capture_active = (
                    not self.config.intercept_capture_high_path_recovery_enabled
                    and self._above_profile_capture_active(state, above_profile_capture_error_m)
                )
                (
                    high_path_recovery_active,
                    high_path_recovery_extra_descent_mps,
                    high_path_recovery_pitch_assist_deg,
                    high_path_recovery_oversink_limited,
                    high_path_recovery_approach_blend_scale,
                ) = self._intercept_high_path_recovery(state, above_profile_capture_error_m)
                above_capture_active = legacy_above_capture_active or high_path_recovery_active
                if legacy_above_capture_active:
                    target_vs_mps = self._apply_above_profile_capture_target(target_vs_mps)
                elif high_path_recovery_active:
                    target_vs_mps = max(
                        -abs(self.config.above_profile_capture_max_descent_mps),
                        target_vs_mps - high_path_recovery_extra_descent_mps,
                    )
                if real_profile_vs_damper_active:
                    target_vs_mps = min(target_vs_mps, self.config.real_profile_vs_damper_target_vs_mps)
                vertical_speed_error_mps = target_vs_mps - state.vertical_speed_mps
                intercept_vertical_damping_deg = (
                    -self.config.pitch_attitude_damping_gain * state.pitch_deg
                    - self.config.pitch_rate_damping_gain * state.q_deg_s
                    if self.config.intercept_vertical_damping_enabled
                    else 0.0
                )
                pitch_cmd_deg = clamp(
                    self.config.altitude_hold_kp * geometric_altitude_error_m
                    + self.config.altitude_hold_vs_gain * vertical_speed_error_mps
                    + intercept_vertical_damping_deg,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                intercept_high_path_pitch_bias_deg = (
                    self.config.intercept_capture_above_profile_pitch_bias_deg
                    if legacy_above_capture_active
                    else 0.0
                )
                pitch_cmd_deg = clamp(
                    pitch_cmd_deg + intercept_high_path_pitch_bias_deg + high_path_recovery_pitch_assist_deg,
                    -self.config.max_pitch_command_deg,
                    self.config.max_pitch_command_deg,
                )
                (
                    intercept_approach_vertical_blend_active,
                    intercept_approach_vertical_blend_weight,
                    intercept_approach_vertical_blend_target_vs_mps,
                    intercept_approach_vertical_blend_pitch_cmd_deg,
                ) = self._intercept_approach_vertical_blend(
                    state,
                    geometric_profile_ready,
                    nominal_profile_vs_mps,
                    profile_vs_correction_mps,
                )
                if intercept_approach_vertical_blend_active:
                    pitch_cmd_deg += intercept_approach_vertical_blend_weight * (
                        intercept_approach_vertical_blend_pitch_cmd_deg - pitch_cmd_deg
                    )
                self.last_guidance = {
                    "vertical_guidance_mode": "intercept_geometric_glideslope",
                    "reference_altitude_m": reference_altitude_m,
                    "geometric_altitude_error_m": geometric_altitude_error_m,
                    "geometric_nominal_vs_mps": nominal_profile_vs_mps,
                    "geometric_target_vs_mps": target_vs_mps,
                    "geometric_vs_error_mps": vertical_speed_error_mps,
                    "intercept_vertical_damping_deg": intercept_vertical_damping_deg,
                    "final_below_profile_guard_active": float(final_guard_active),
                    "final_above_profile_guard_active": float(above_guard_active),
                    "above_profile_capture_active": float(above_capture_active),
                    "above_profile_capture_error_m": above_profile_capture_error_m,
                    "above_profile_capture_target_vs_mps": target_vs_mps if above_capture_active else math.nan,
                    "intercept_high_path_pitch_bias_deg": intercept_high_path_pitch_bias_deg,
                    "intercept_high_path_recovery_active": float(high_path_recovery_active),
                    "intercept_high_path_recovery_extra_descent_mps": high_path_recovery_extra_descent_mps,
                    "intercept_high_path_recovery_pitch_assist_deg": high_path_recovery_pitch_assist_deg,
                    "intercept_high_path_recovery_oversink_limited": float(
                        high_path_recovery_oversink_limited
                    ),
                    "intercept_high_path_recovery_approach_blend_scale": high_path_recovery_approach_blend_scale,
                    "intercept_approach_vertical_blend_active": float(
                        intercept_approach_vertical_blend_active
                    ),
                    "intercept_approach_vertical_blend_weight": intercept_approach_vertical_blend_weight,
                    "intercept_approach_vertical_blend_target_vs_mps": (
                        intercept_approach_vertical_blend_target_vs_mps
                    ),
                    "intercept_approach_vertical_blend_pitch_cmd_deg": (
                        intercept_approach_vertical_blend_pitch_cmd_deg
                    ),
                    "real_profile_vs_damper_active": float(real_profile_vs_damper_active),
                    "real_profile_vs_damper_error_m": unbiased_geometric_altitude_error_m,
                    "real_profile_vs_damper_target_vs_mps": (
                        self.config.real_profile_vs_damper_target_vs_mps
                        if real_profile_vs_damper_active
                        else math.nan
                    ),
                    "pitch_raw_cmd_deg": pitch_cmd_deg,
                }
            else:
                self._intercept_capture_sink_guard_latched = False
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
            gs_error_correction_mps, gs_error_gain, gs_shaped_error_dots = (
                self._glideslope_vs_error_correction_mps(state)
            )
            ils_target_vs_mps = nominal_descent_mps - gs_error_correction_mps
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
            above_guard_active = self._final_above_profile_guard_active(state, geometric_altitude_error_m)
            if above_guard_active:
                target_vs_mps = min(target_vs_mps, self.config.final_above_profile_target_vs_mps)
                vertical_guidance_mode = f"{vertical_guidance_mode}_final_above_guard"
            approach_high_path_recovery_enabled = (
                self.config.intercept_capture_high_path_recovery_enabled
                and self.config.intercept_capture_high_path_recovery_apply_in_approach
            )
            legacy_above_capture_active = (
                not approach_high_path_recovery_enabled
                # The legacy capture law is opt-in.  Disabling the newer
                # recovery director must not silently turn on a different
                # descent controller during final approach.
                and self.config.intercept_capture_above_profile_capture_enabled
                and self._above_profile_capture_active(state, above_profile_capture_error_m)
            )
            if approach_high_path_recovery_enabled:
                (
                    high_path_recovery_active,
                    high_path_recovery_extra_descent_mps,
                    high_path_recovery_pitch_assist_deg,
                    high_path_recovery_oversink_limited,
                    high_path_recovery_approach_blend_scale,
                ) = self._intercept_high_path_recovery(state, above_profile_capture_error_m)
            else:
                high_path_recovery_active = False
                high_path_recovery_extra_descent_mps = 0.0
                high_path_recovery_pitch_assist_deg = 0.0
                high_path_recovery_oversink_limited = False
                high_path_recovery_approach_blend_scale = 0.0
            above_capture_active = legacy_above_capture_active or high_path_recovery_active
            if legacy_above_capture_active:
                target_vs_mps = self._apply_above_profile_capture_target(target_vs_mps)
                vertical_guidance_mode = f"{vertical_guidance_mode}_above_profile_capture"
            elif high_path_recovery_active:
                target_vs_mps = max(
                    -abs(self.config.above_profile_capture_max_descent_mps),
                    target_vs_mps - high_path_recovery_extra_descent_mps,
                )
                vertical_guidance_mode = f"{vertical_guidance_mode}_high_path_recovery"
            if real_profile_vs_damper_active:
                target_vs_mps = min(target_vs_mps, self.config.real_profile_vs_damper_target_vs_mps)
                vertical_guidance_mode = f"{vertical_guidance_mode}_real_profile_vs_damper"
            pitch_cmd_deg = clamp(
                target_vs_mps,
                -self.config.max_glideslope_descent_mps,
                self.config.max_glideslope_climb_mps,
            )
            target_vs_mps = pitch_cmd_deg
            effective_glideslope_vs_gain = self._effective_glideslope_vs_gain(state)
            pitch_cmd_deg = (
                self.config.approach_pitch_base_deg
                + effective_glideslope_vs_gain * (target_vs_mps - state.vertical_speed_mps)
                - self.config.pitch_attitude_damping_gain * state.pitch_deg
                - self.config.pitch_rate_damping_gain * state.q_deg_s
                + high_path_recovery_pitch_assist_deg
            )
            self.last_guidance = {
                "vertical_guidance_mode": vertical_guidance_mode,
                "reference_altitude_m": reference_altitude_m,
                "geometric_altitude_error_m": geometric_altitude_error_m,
                "glideslope_nominal_descent_mps": nominal_descent_mps,
                "glideslope_ils_target_vs_mps": ils_target_vs_mps,
                "glideslope_raw_error_dots": state.glideslope_deviation_dots,
                "glideslope_vertical_sign": self.config.glideslope_vertical_sign,
                "glideslope_shaped_error_dots": gs_shaped_error_dots,
                "glideslope_vs_error_gain_active": gs_error_gain,
                "glideslope_vs_error_correction_mps": gs_error_correction_mps,
                "glideslope_vs_gain_effective": effective_glideslope_vs_gain,
                "glideslope_vs_error_deadband_dots": self.config.glideslope_error_deadband_dots,
                "glideslope_target_vs_mps": target_vs_mps,
                "glideslope_vs_error_mps": target_vs_mps - state.vertical_speed_mps,
                "final_below_profile_guard_active": float(final_guard_active),
                "final_above_profile_guard_active": float(above_guard_active),
                "above_profile_capture_active": float(above_capture_active),
                "above_profile_capture_error_m": above_profile_capture_error_m,
                "above_profile_capture_target_vs_mps": target_vs_mps if above_capture_active else math.nan,
                "intercept_high_path_recovery_active": float(high_path_recovery_active),
                "intercept_high_path_recovery_extra_descent_mps": high_path_recovery_extra_descent_mps,
                "intercept_high_path_recovery_pitch_assist_deg": high_path_recovery_pitch_assist_deg,
                "intercept_high_path_recovery_oversink_limited": float(
                    high_path_recovery_oversink_limited
                ),
                "intercept_high_path_recovery_approach_blend_scale": high_path_recovery_approach_blend_scale,
                "real_profile_vs_damper_active": float(real_profile_vs_damper_active),
                "real_profile_vs_damper_error_m": unbiased_geometric_altitude_error_m,
                "real_profile_vs_damper_target_vs_mps": (
                    self.config.real_profile_vs_damper_target_vs_mps
                    if real_profile_vs_damper_active
                    else math.nan
                ),
                "glideslope_pitch_bias_deg": self.config.approach_pitch_base_deg,
                "glideslope_pitch_attitude_damping_deg": -self.config.pitch_attitude_damping_gain * state.pitch_deg,
                "glideslope_pitch_rate_damping_deg": -self.config.pitch_rate_damping_gain * state.q_deg_s,
                "pitch_raw_cmd_deg": pitch_cmd_deg,
            }

        localizer_valid = math.isfinite(state.localizer_deviation_dots)
        if localizer_valid:
            localizer_intercept_angle_deg = clamp(
                self.config.localizer_lateral_sign
                * self.config.localizer_intercept_deg_per_dot
                * state.localizer_deviation_dots,
                -self.config.max_intercept_angle_deg,
                self.config.max_intercept_angle_deg,
            )
            intercept_angle = localizer_intercept_angle_deg
            lateral_guidance_source = "localizer"
        else:
            localizer_intercept_angle_deg = math.nan
            intercept_angle = 0.0
            lateral_guidance_source = "runway_heading_fallback"
        geometric_lateral_intercept_angle_deg = math.nan
        geometric_lateral_trim_deg = 0.0
        geometric_lateral_lookahead_m = math.nan
        final_course_hold_active = False
        final_course_hold_reason = "disabled"
        final_course_hold_lateral_correction_deg = 0.0
        final_course_hold_heading_correction_deg = 0.0
        final_course_hold_localizer_correction_deg = 0.0
        final_course_hold_intercept_angle_deg = math.nan
        final_course_hold_raw_intercept_angle_deg = math.nan
        final_course_hold_pre_intercept_angle_deg = math.nan
        final_course_hold_blend_weight = math.nan
        final_course_hold_shape_factor = 0.0
        final_course_hold_preserved_geometry = False
        final_axis_convergence_active = False
        final_axis_convergence_reason = "disabled"
        final_axis_convergence_pre_source = lateral_guidance_source
        final_axis_convergence_pre_intercept_angle_deg = math.nan
        final_axis_convergence_lateral_correction_deg = 0.0
        final_axis_convergence_intercept_angle_deg = math.nan
        final_axis_convergence_blend_weight = math.nan
        final_axis_convergence_shape_factor = 0.0
        final_axis_convergence_min_correction_deg = 0.0
        final_axis_convergence_min_correction_applied = False
        final_axis_convergence_closure_boost_deg = 0.0
        final_axis_convergence_closure_boost_applied = False
        final_axis_convergence_closure_boost_blocked_reason = ""
        final_axis_convergence_heading_gate_overridden = False
        final_axis_convergence_centerline_latched = False
        final_axis_convergence_centerline_latch_reason = "off"
        final_axis_convergence_crossing_latch_applied = False
        final_axis_convergence_latched_constraints_applied = False
        drift_compensation_active = False
        drift_compensation_reason = "disabled"
        drift_compensation_lateral_correction_deg = 0.0
        drift_compensation_lateral_gain_deg_per_m = self.config.drift_compensation_lateral_gain_deg_per_m
        drift_compensation_crosswind_correction_deg = 0.0
        drift_compensation_wind_triangle_crab_deg = math.nan
        drift_compensation_raw_intercept_angle_deg = math.nan
        drift_compensation_intercept_angle_deg = math.nan
        drift_compensation_blend_weight = math.nan
        drift_compensation_geometric_candidate_deg = math.nan
        drift_compensation_preserved_geometric = False
        drift_compensation_suppressed_by_latch = False
        final_axis_hold_active = False
        final_axis_hold_reason = "disabled"
        final_axis_hold_raw_intercept_angle_deg = math.nan
        final_axis_hold_intercept_angle_deg = math.nan
        final_axis_hold_lateral_correction_deg = 0.0
        final_axis_hold_crosswind_correction_deg = 0.0
        final_axis_hold_heading_damping_deg = 0.0
        final_axis_hold_blend_weight = math.nan
        final_axis_hold_min_correction_applied = False
        final_axis_hold_near_centerline_active = False
        final_axis_hold_cross_track_convergence_active = False
        final_axis_hold_cross_track_convergence_reason = "disabled"
        final_axis_hold_cross_track_convergence_required_deg = math.nan
        final_axis_hold_cross_track_convergence_heading_damping_scale = 1.0
        final_axis_hold_parallel_crab_active = False
        final_axis_hold_parallel_crab_reason = "disabled"
        final_axis_hold_parallel_crab_required_deg = math.nan
        final_axis_hold_preserved_stronger_existing = False
        large_offset_lateral_active = False
        large_offset_lateral_overshoot_active = False
        large_offset_lateral_scale = 1.0
        large_offset_lateral_lookahead_m = math.nan
        lateral_sign = (
            math.copysign(1.0, state.lateral_deviation_m)
            if math.isfinite(state.lateral_deviation_m) and abs(state.lateral_deviation_m) > 1e-6
            else 0.0
        )
        final_lateral_aimpoint_bias_m = (
            self.config.final_lateral_aimpoint_bias_m
            if math.isfinite(self.config.final_lateral_aimpoint_bias_m)
            else 0.0
        )
        final_lateral_error_m = math.nan
        if math.isfinite(state.lateral_deviation_m):
            final_lateral_error_m = state.lateral_deviation_m - final_lateral_aimpoint_bias_m
        localizer_abs = abs(state.localizer_deviation_dots) if math.isfinite(state.localizer_deviation_dots) else math.nan
        large_offset_ready = (
            self.config.large_offset_lateral_enabled
            and self.phase in {"INTERCEPT", "APPROACH"}
            and math.isfinite(state.lateral_deviation_m)
            and math.isfinite(state.distance_to_threshold_m)
            and lateral_sign != 0.0
        )
        if large_offset_ready:
            if abs(state.lateral_deviation_m) >= self.config.large_offset_lateral_capture_m:
                if not self._large_offset_latched:
                    self._large_offset_initial_sign = lateral_sign
                self._large_offset_latched = True
            release_ready = (
                abs(state.lateral_deviation_m) <= self.config.large_offset_lateral_release_m
                and abs(state.heading_error_deg) <= self.config.large_offset_lateral_release_heading_error_deg
                and math.isfinite(localizer_abs)
                and localizer_abs <= self.config.large_offset_lateral_release_localizer_dots
            )
            if release_ready:
                self._large_offset_latched = False
                self._large_offset_initial_sign = 0.0
            large_offset_lateral_active = self._large_offset_latched
            large_offset_lateral_overshoot_active = (
                large_offset_lateral_active
                and self._large_offset_initial_sign != 0.0
                and lateral_sign != 0.0
                and lateral_sign != self._large_offset_initial_sign
            )
            if large_offset_lateral_overshoot_active:
                configured_scale = clamp(self.config.large_offset_lateral_overshoot_scale, 0.05, 1.0)
                release_m = (
                    self.config.large_offset_lateral_release_m
                    if math.isfinite(self.config.large_offset_lateral_release_m)
                    else 0.0
                )
                damping_window_m = max(4.0 * release_m, release_m + 1.0, 1.0)
                residual_ratio = clamp(abs(state.lateral_deviation_m) / damping_window_m, 0.0, 1.0)
                large_offset_lateral_scale = configured_scale + (1.0 - configured_scale) * residual_ratio
        else:
            self._large_offset_latched = False
            self._large_offset_initial_sign = 0.0
        geometric_lateral_active = (
            large_offset_lateral_active
            or (
                self.config.geometric_lateral_enabled
                and math.isfinite(state.lateral_deviation_m)
                and math.isfinite(state.distance_to_threshold_m)
                and (
                    abs(state.lateral_deviation_m) >= self.config.geometric_lateral_min_abs_lateral_m
                    or (
                        math.isfinite(localizer_abs)
                        and localizer_abs >= self.config.geometric_lateral_min_abs_hdef_dots
                    )
                )
            )
        )
        if geometric_lateral_active:
            lookahead_ratio = self.config.geometric_lateral_lookahead_ratio
            lookahead_min_m = self.config.geometric_lateral_lookahead_min_m
            lookahead_max_m = self.config.geometric_lateral_lookahead_max_m
            if large_offset_lateral_active:
                lookahead_ratio = self.config.large_offset_lateral_lookahead_ratio
                lookahead_min_m = self.config.large_offset_lateral_lookahead_min_m
                lookahead_max_m = self.config.large_offset_lateral_lookahead_max_m
            raw_lookahead_m = state.distance_to_threshold_m * lookahead_ratio
            geometric_lateral_lookahead_m = clamp(
                raw_lookahead_m,
                lookahead_min_m,
                lookahead_max_m,
            )
            if large_offset_lateral_active:
                large_offset_lateral_lookahead_m = geometric_lateral_lookahead_m
            max_geometric_correction_deg = (
                self.config.max_intercept_angle_deg
                if not math.isfinite(self.config.geometric_lateral_max_correction_deg)
                else self.config.geometric_lateral_max_correction_deg
            )
            if large_offset_lateral_active:
                max_geometric_correction_deg = min(
                    max_geometric_correction_deg,
                    self.config.large_offset_lateral_max_correction_deg,
                )
            geometric_lateral_intercept_angle_deg = clamp(
                self.config.geometric_lateral_sign
                * math.degrees(math.atan2(state.lateral_deviation_m, max(geometric_lateral_lookahead_m, 1.0))),
                -max_geometric_correction_deg,
                max_geometric_correction_deg,
            )
            geometric_lateral_intercept_angle_deg *= large_offset_lateral_scale
            if math.isfinite(state.localizer_deviation_dots):
                geometric_lateral_trim_deg = clamp(
                    self.config.geometric_lateral_localizer_trim_deg_per_dot
                    * state.localizer_deviation_dots,
                    -self.config.geometric_lateral_localizer_trim_max_deg,
                    self.config.geometric_lateral_localizer_trim_max_deg,
                )
            intercept_angle = clamp(
                geometric_lateral_intercept_angle_deg + geometric_lateral_trim_deg,
                -self.config.max_intercept_angle_deg,
                self.config.max_intercept_angle_deg,
            )
            if large_offset_lateral_active:
                lateral_guidance_source = (
                    "large_offset_overshoot_damp"
                    if large_offset_lateral_overshoot_active
                    else "large_offset_capture"
                )
            else:
                lateral_guidance_source = "geometry"
        heading_error_for_course_hold_deg = (
            state.heading_error_deg
            if math.isfinite(state.heading_error_deg)
            else angle_diff_deg(state.yaw_deg, state.runway_heading_deg)
        )
        final_course_hold_ready = (
            self.config.final_course_hold_enabled
            and self.phase in {"APPROACH", "FLARE"}
            and self.config.final_course_hold_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_course_hold_distance_m
            and math.isfinite(heading_error_for_course_hold_deg)
        )
        if final_course_hold_ready:
            final_course_hold_reason = "active"
            if (
                math.isfinite(final_lateral_error_m)
                and abs(final_lateral_error_m) > self.config.final_course_hold_lateral_m
            ):
                final_course_hold_reason = "lateral_gate"
            elif math.isfinite(localizer_abs) and localizer_abs > self.config.final_course_hold_hdef_dots:
                final_course_hold_reason = "localizer_gate"
            elif abs(heading_error_for_course_hold_deg) > self.config.final_course_hold_heading_error_deg:
                final_course_hold_reason = "heading_gate"
            if final_course_hold_reason == "active":
                final_course_hold_pre_intercept_angle_deg = intercept_angle
                shape_start_m = self.config.final_course_hold_shape_start_distance_m
                shape_full_m = self.config.final_course_hold_shape_full_distance_m
                if (
                    math.isfinite(shape_start_m)
                    and math.isfinite(shape_full_m)
                    and shape_start_m > shape_full_m
                    and shape_start_m > 0.0
                    and math.isfinite(state.distance_to_threshold_m)
                    and state.distance_to_threshold_m <= shape_start_m
                ):
                    final_course_hold_shape_factor = clamp(
                        (shape_start_m - state.distance_to_threshold_m) / (shape_start_m - shape_full_m),
                        0.0,
                        1.0,
                    )

                lateral_gain_deg_per_m = self.config.final_course_hold_lateral_gain_deg_per_m
                if math.isfinite(self.config.final_course_hold_near_lateral_gain_deg_per_m):
                    lateral_gain_deg_per_m += final_course_hold_shape_factor * (
                        self.config.final_course_hold_near_lateral_gain_deg_per_m - lateral_gain_deg_per_m
                    )
                heading_error_gain = self.config.final_course_hold_heading_error_gain
                if math.isfinite(self.config.final_course_hold_near_heading_error_gain):
                    heading_error_gain += final_course_hold_shape_factor * (
                        self.config.final_course_hold_near_heading_error_gain - heading_error_gain
                    )
                localizer_gain_deg_per_dot = self.config.final_course_hold_localizer_gain_deg_per_dot
                if math.isfinite(self.config.final_course_hold_near_localizer_gain_deg_per_dot):
                    localizer_gain_deg_per_dot += final_course_hold_shape_factor * (
                        self.config.final_course_hold_near_localizer_gain_deg_per_dot - localizer_gain_deg_per_dot
                    )
                max_final_course_correction_deg = self.config.final_course_hold_max_correction_deg
                if math.isfinite(self.config.final_course_hold_near_max_correction_deg):
                    max_final_course_correction_deg += final_course_hold_shape_factor * (
                        self.config.final_course_hold_near_max_correction_deg - max_final_course_correction_deg
                    )
                if max_final_course_correction_deg <= 0.0 or not math.isfinite(max_final_course_correction_deg):
                    max_final_course_correction_deg = self.config.max_intercept_angle_deg
                max_final_course_correction_deg = min(
                    max_final_course_correction_deg,
                    self.config.max_intercept_angle_deg,
                )
                if math.isfinite(final_lateral_error_m):
                    final_course_hold_lateral_correction_deg = (
                        self.config.geometric_lateral_sign
                        * lateral_gain_deg_per_m
                        * final_lateral_error_m
                    )
                final_course_hold_heading_correction_deg = (
                    -heading_error_gain * heading_error_for_course_hold_deg
                )
                if math.isfinite(state.localizer_deviation_dots):
                    final_course_hold_localizer_correction_deg = (
                        localizer_gain_deg_per_dot * state.localizer_deviation_dots
                    )
                final_course_hold_intercept_angle_deg = clamp(
                    final_course_hold_lateral_correction_deg
                    + final_course_hold_heading_correction_deg
                    + final_course_hold_localizer_correction_deg,
                    -max_final_course_correction_deg,
                    max_final_course_correction_deg,
                )
                final_course_hold_raw_intercept_angle_deg = final_course_hold_intercept_angle_deg
                final_course_hold_blend_weight = self.config.final_course_hold_blend_weight
                if math.isfinite(self.config.final_course_hold_near_blend_weight):
                    final_course_hold_blend_weight += final_course_hold_shape_factor * (
                        self.config.final_course_hold_near_blend_weight - final_course_hold_blend_weight
                    )
                final_course_hold_blend_weight = clamp(final_course_hold_blend_weight, 0.0, 1.0)
                if final_course_hold_blend_weight < 1.0 and math.isfinite(intercept_angle):
                    final_course_hold_intercept_angle_deg = clamp(
                        (1.0 - final_course_hold_blend_weight) * intercept_angle
                        + final_course_hold_blend_weight * final_course_hold_intercept_angle_deg,
                        -max_final_course_correction_deg,
                        max_final_course_correction_deg,
                    )
                same_direction_as_geometry = (
                    geometric_lateral_active
                    and math.isfinite(intercept_angle)
                    and math.isfinite(final_course_hold_intercept_angle_deg)
                    and intercept_angle * final_course_hold_intercept_angle_deg > 0.0
                )
                if (
                    self.config.final_course_hold_preserve_converging_geometry
                    and same_direction_as_geometry
                    and abs(intercept_angle) > abs(final_course_hold_intercept_angle_deg)
                ):
                    final_course_hold_intercept_angle_deg = intercept_angle
                    final_course_hold_preserved_geometry = True
                intercept_angle = final_course_hold_intercept_angle_deg
                lateral_guidance_source = "final_course_hold"
                final_course_hold_active = True
        elif self.config.final_course_hold_enabled:
            final_course_hold_reason = "not_ready"
        final_axis_convergence_ready = (
            self.config.final_axis_convergence_enabled
            # Lateral capture must not wait for vertical GS capture. A LOC
            # residual near the runway can otherwise keep the phase in
            # INTERCEPT indefinitely and starve this bounded final director.
            and self.phase in {"INTERCEPT", "APPROACH", "FLARE"}
            and self.config.final_axis_convergence_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_axis_convergence_distance_m
            and math.isfinite(final_lateral_error_m)
            and math.isfinite(heading_error_for_course_hold_deg)
        )
        if final_axis_convergence_ready:
            final_axis_convergence_reason = "active"
            abs_lateral_m = abs(final_lateral_error_m)
            previous_lateral_m = (
                self._last_lateral_deviation_m - final_lateral_aimpoint_bias_m
                if self._last_lateral_deviation_m is not None
                and math.isfinite(self._last_lateral_deviation_m)
                else self._last_lateral_deviation_m
            )
            latch_capture_ready = (
                self.config.final_axis_convergence_latch_enabled
                and self.config.final_axis_convergence_latch_capture_lateral_m > 0.0
                and abs_lateral_m <= self.config.final_axis_convergence_latch_capture_lateral_m
                and abs(heading_error_for_course_hold_deg)
                <= self.config.final_axis_convergence_latch_capture_heading_error_deg
            )
            crossing_latch_ready = (
                self.config.final_axis_convergence_latch_enabled
                and self.config.final_axis_convergence_latch_crossing_enabled
                and previous_lateral_m is not None
                and math.isfinite(previous_lateral_m)
                and math.isfinite(final_lateral_error_m)
                and previous_lateral_m != 0.0
                and final_lateral_error_m != 0.0
                and previous_lateral_m * final_lateral_error_m < 0.0
                and abs_lateral_m >= self.config.final_axis_convergence_latch_crossing_min_lateral_m
                and abs_lateral_m <= self.config.final_axis_convergence_latch_crossing_max_lateral_m
                and abs(previous_lateral_m) <= self.config.final_axis_convergence_latch_crossing_max_lateral_m
                and abs(heading_error_for_course_hold_deg)
                <= self.config.final_axis_convergence_latch_crossing_max_heading_error_deg
            )
            if latch_capture_ready:
                self._final_axis_centerline_latched = True
                self._final_axis_centerline_latch_reason = "capture"
            elif crossing_latch_ready:
                self._final_axis_centerline_latched = True
                self._final_axis_centerline_latch_reason = "crossing"
                final_axis_convergence_crossing_latch_applied = True
            elif (
                self._final_axis_centerline_latched
                and (
                    abs_lateral_m
                    > (
                        self.config.final_axis_convergence_latch_crossing_release_lateral_m
                        if (
                            self._final_axis_centerline_latch_reason == "crossing"
                            and math.isfinite(
                                self.config.final_axis_convergence_latch_crossing_release_lateral_m
                            )
                        )
                        else self.config.final_axis_convergence_latch_release_lateral_m
                    )
                    or abs(heading_error_for_course_hold_deg)
                    > (
                        self.config.final_axis_convergence_latch_crossing_release_heading_error_deg
                        if (
                            self._final_axis_centerline_latch_reason == "crossing"
                            and math.isfinite(
                                self.config.final_axis_convergence_latch_crossing_release_heading_error_deg
                            )
                        )
                        else self.config.final_axis_convergence_latch_release_heading_error_deg
                    )
                )
            ):
                self._final_axis_centerline_latched = False
                self._final_axis_centerline_latch_reason = "off"
            final_axis_convergence_centerline_latched = self._final_axis_centerline_latched
            final_axis_convergence_centerline_latch_reason = (
                self._final_axis_centerline_latch_reason
                if final_axis_convergence_centerline_latched
                else "off"
            )
            if large_offset_lateral_active:
                final_axis_convergence_reason = "large_offset_active"
            elif (
                abs_lateral_m < self.config.final_axis_convergence_min_lateral_m
                and not final_axis_convergence_centerline_latched
            ):
                final_axis_convergence_reason = "small_lateral_gate"
            elif abs_lateral_m > self.config.final_axis_convergence_max_lateral_m:
                final_axis_convergence_reason = "lateral_gate"
            elif abs(heading_error_for_course_hold_deg) > self.config.final_axis_convergence_heading_error_deg:
                heading_gate_override_ready = (
                    self.config.final_axis_convergence_heading_gate_override_distance_m > 0.0
                    and state.distance_to_threshold_m
                    <= self.config.final_axis_convergence_heading_gate_override_distance_m
                    and abs_lateral_m
                    >= self.config.final_axis_convergence_heading_gate_override_min_lateral_m
                    and abs(heading_error_for_course_hold_deg)
                    <= self.config.final_axis_convergence_heading_gate_override_max_heading_error_deg
                )
                if heading_gate_override_ready:
                    final_axis_convergence_heading_gate_overridden = True
                else:
                    final_axis_convergence_reason = "heading_gate"
            if final_axis_convergence_reason == "active":
                final_axis_convergence_pre_source = lateral_guidance_source
                final_axis_convergence_pre_intercept_angle_deg = intercept_angle
                axis_shape_start_m = self.config.final_axis_convergence_shape_start_distance_m
                axis_shape_full_m = self.config.final_axis_convergence_shape_full_distance_m
                if (
                    math.isfinite(axis_shape_start_m)
                    and math.isfinite(axis_shape_full_m)
                    and axis_shape_start_m > axis_shape_full_m
                    and axis_shape_start_m > 0.0
                ):
                    final_axis_convergence_shape_factor = clamp(
                        (axis_shape_start_m - state.distance_to_threshold_m)
                        / (axis_shape_start_m - axis_shape_full_m),
                        0.0,
                        1.0,
                    )

                axis_gain_deg_per_m = self.config.final_axis_convergence_gain_deg_per_m
                if math.isfinite(self.config.final_axis_convergence_near_gain_deg_per_m):
                    axis_gain_deg_per_m += final_axis_convergence_shape_factor * (
                        self.config.final_axis_convergence_near_gain_deg_per_m - axis_gain_deg_per_m
                    )
                max_axis_correction_deg = self.config.final_axis_convergence_max_correction_deg
                if math.isfinite(self.config.final_axis_convergence_near_max_correction_deg):
                    max_axis_correction_deg += final_axis_convergence_shape_factor * (
                        self.config.final_axis_convergence_near_max_correction_deg - max_axis_correction_deg
                    )
                if max_axis_correction_deg <= 0.0 or not math.isfinite(max_axis_correction_deg):
                    max_axis_correction_deg = self.config.max_intercept_angle_deg
                max_axis_correction_deg = min(max_axis_correction_deg, self.config.max_intercept_angle_deg)
                if (
                    final_axis_convergence_centerline_latched
                    and self.config.final_axis_convergence_latched_max_correction_deg > 0.0
                    and math.isfinite(self.config.final_axis_convergence_latched_max_correction_deg)
                ):
                    max_axis_correction_deg = min(
                        max_axis_correction_deg,
                        self.config.final_axis_convergence_latched_max_correction_deg,
                    )
                    final_axis_convergence_latched_constraints_applied = True
                min_axis_correction_deg = self.config.final_axis_convergence_min_correction_deg
                if math.isfinite(self.config.final_axis_convergence_near_min_correction_deg):
                    min_axis_correction_deg += final_axis_convergence_shape_factor * (
                        self.config.final_axis_convergence_near_min_correction_deg - min_axis_correction_deg
                    )
                if (
                    final_axis_convergence_centerline_latched
                    and math.isfinite(self.config.final_axis_convergence_latched_min_correction_deg)
                ):
                    min_axis_correction_deg = min(
                        min_axis_correction_deg,
                        max(self.config.final_axis_convergence_latched_min_correction_deg, 0.0),
                    )
                    final_axis_convergence_latched_constraints_applied = True
                if min_axis_correction_deg <= 0.0 or not math.isfinite(min_axis_correction_deg):
                    min_axis_correction_deg = 0.0
                min_axis_correction_deg = min(min_axis_correction_deg, max_axis_correction_deg)
                final_axis_convergence_min_correction_deg = min_axis_correction_deg
                final_axis_convergence_lateral_correction_deg = (
                    self.config.geometric_lateral_sign
                    * axis_gain_deg_per_m
                    * final_lateral_error_m
                )
                final_axis_convergence_intercept_angle_deg = clamp(
                    final_axis_convergence_lateral_correction_deg,
                    -max_axis_correction_deg,
                    max_axis_correction_deg,
                )
                final_axis_convergence_blend_weight = self.config.final_axis_convergence_blend_weight
                if math.isfinite(self.config.final_axis_convergence_near_blend_weight):
                    final_axis_convergence_blend_weight += final_axis_convergence_shape_factor * (
                        self.config.final_axis_convergence_near_blend_weight
                        - final_axis_convergence_blend_weight
                    )
                if (
                    final_axis_convergence_centerline_latched
                    and math.isfinite(self.config.final_axis_convergence_latched_blend_weight)
                ):
                    final_axis_convergence_blend_weight = min(
                        final_axis_convergence_blend_weight,
                        self.config.final_axis_convergence_latched_blend_weight,
                    )
                    final_axis_convergence_latched_constraints_applied = True
                final_axis_convergence_blend_weight = clamp(final_axis_convergence_blend_weight, 0.0, 1.0)
                if math.isfinite(intercept_angle):
                    final_axis_convergence_intercept_angle_deg = clamp(
                        (1.0 - final_axis_convergence_blend_weight) * intercept_angle
                        + final_axis_convergence_blend_weight
                        * final_axis_convergence_intercept_angle_deg,
                        -self.config.max_intercept_angle_deg,
                        self.config.max_intercept_angle_deg,
                    )
                if (
                    min_axis_correction_deg > 0.0
                    and abs_lateral_m >= self.config.final_axis_convergence_min_correction_lateral_m
                    and math.isfinite(final_axis_convergence_lateral_correction_deg)
                    and final_axis_convergence_lateral_correction_deg != 0.0
                    and abs(final_axis_convergence_intercept_angle_deg) < min_axis_correction_deg
                ):
                    final_axis_convergence_intercept_angle_deg = math.copysign(
                        min_axis_correction_deg,
                        final_axis_convergence_lateral_correction_deg,
                    )
                    final_axis_convergence_min_correction_applied = True
                closure_boost_deg = self.config.final_axis_convergence_closure_boost_deg
                if math.isfinite(self.config.final_axis_convergence_closure_boost_near_deg):
                    closure_boost_deg += final_axis_convergence_shape_factor * (
                        self.config.final_axis_convergence_closure_boost_near_deg - closure_boost_deg
                    )
                closure_boost_ready = (
                    self.config.final_axis_convergence_closure_boost_enabled
                    and closure_boost_deg > 0.0
                    and abs_lateral_m >= self.config.final_axis_convergence_closure_boost_min_lateral_m
                    and abs(heading_error_for_course_hold_deg)
                    <= self.config.final_axis_convergence_closure_boost_max_heading_error_deg
                    and math.isfinite(lateral_closure_rate_mps)
                    and lateral_closure_rate_mps
                    >= self.config.final_axis_convergence_closure_boost_min_allowed_rate_mps
                    and lateral_closure_rate_mps
                    <= self.config.final_axis_convergence_closure_boost_min_rate_mps
                    and math.isfinite(final_axis_convergence_lateral_correction_deg)
                    and final_axis_convergence_lateral_correction_deg != 0.0
                )
                if (
                    self.config.final_axis_convergence_closure_boost_enabled
                    and closure_boost_deg > 0.0
                    and math.isfinite(lateral_closure_rate_mps)
                    and lateral_closure_rate_mps
                    < self.config.final_axis_convergence_closure_boost_min_allowed_rate_mps
                ):
                    final_axis_convergence_closure_boost_blocked_reason = "diverging_lateral_error"
                if closure_boost_ready:
                    boosted_abs_intercept_deg = min(
                        max_axis_correction_deg,
                        max(abs(final_axis_convergence_intercept_angle_deg), min_axis_correction_deg)
                        + closure_boost_deg,
                    )
                    if boosted_abs_intercept_deg > abs(final_axis_convergence_intercept_angle_deg):
                        final_axis_convergence_intercept_angle_deg = math.copysign(
                            boosted_abs_intercept_deg,
                            final_axis_convergence_lateral_correction_deg,
                        )
                        final_axis_convergence_closure_boost_deg = closure_boost_deg
                        final_axis_convergence_closure_boost_applied = True
                intercept_angle = final_axis_convergence_intercept_angle_deg
                lateral_guidance_source = "final_axis_convergence"
                final_axis_convergence_active = True
        elif self.config.final_axis_convergence_enabled:
            final_axis_convergence_reason = "not_ready"
            self._final_axis_centerline_latched = False
            self._final_axis_centerline_latch_reason = "off"
        else:
            self._final_axis_centerline_latched = False
            self._final_axis_centerline_latch_reason = "off"
        drift_compensation_ready = (
            self.config.drift_compensation_enabled
            and (
                self.phase in {"APPROACH", "FLARE"}
                or (self.phase == "INTERCEPT" and self.config.drift_compensation_intercept_enabled)
            )
            and self.config.drift_compensation_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.drift_compensation_distance_m
            and math.isfinite(state.lateral_deviation_m)
            and math.isfinite(heading_error_for_course_hold_deg)
        )
        if (
            drift_compensation_ready
            and final_axis_convergence_centerline_latched
            and self.config.final_axis_convergence_latch_suppress_drift
        ):
            drift_compensation_ready = False
            drift_compensation_suppressed_by_latch = True
            drift_compensation_reason = "centerline_latch"
        final_axis_priority_suppresses_drift = (
            drift_compensation_ready
            and self.config.final_axis_convergence_suppress_drift_enabled
            and final_axis_convergence_active
            and math.isfinite(state.lateral_deviation_m)
            and abs(state.lateral_deviation_m)
            <= self.config.final_axis_convergence_suppress_drift_max_lateral_m
            and math.isfinite(heading_error_for_course_hold_deg)
            and abs(heading_error_for_course_hold_deg)
            <= self.config.final_axis_convergence_suppress_drift_max_heading_error_deg
        )
        if final_axis_priority_suppresses_drift:
            drift_compensation_ready = False
            drift_compensation_suppressed_by_latch = True
            drift_compensation_reason = "final_axis_priority"
        final_axis_hold_ready = (
            self.config.final_axis_hold_enabled
            and (
                self.phase in {"APPROACH", "FLARE"}
                or (
                    self.phase == "INTERCEPT"
                    and self.config.final_axis_hold_intercept_enabled
                )
            )
            and self.config.final_axis_hold_distance_m > 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m <= self.config.final_axis_hold_distance_m
            and math.isfinite(final_lateral_error_m)
            and math.isfinite(heading_error_for_course_hold_deg)
        )
        final_axis_hold_priority_suppresses_drift = False
        if (
            drift_compensation_ready
            and self.config.final_axis_hold_suppress_drift_enabled
            and final_axis_hold_ready
        ):
            abs_lateral_m = abs(final_lateral_error_m)
            closure_rate_gate_enabled = math.isfinite(self.config.final_axis_hold_min_closure_rate_mps)
            final_axis_hold_near_centerline_priority = (
                self.config.final_axis_hold_near_centerline_enabled
                and self.config.final_axis_hold_near_centerline_max_lateral_m > 0.0
                and abs_lateral_m < self.config.final_axis_hold_min_lateral_m
                and abs_lateral_m <= self.config.final_axis_hold_near_centerline_max_lateral_m
                and abs(heading_error_for_course_hold_deg)
                <= self.config.final_axis_hold_max_heading_error_deg
                and math.isfinite(lateral_closure_rate_mps)
                and lateral_closure_rate_mps
                < -max(self.config.final_axis_hold_near_centerline_min_divergence_rate_mps, 0.0)
            )
            final_axis_hold_window_priority = (
                abs_lateral_m >= self.config.final_axis_hold_min_lateral_m
                and abs_lateral_m <= self.config.final_axis_hold_max_lateral_m
                and abs(heading_error_for_course_hold_deg)
                <= self.config.final_axis_hold_max_heading_error_deg
                and (
                    not closure_rate_gate_enabled
                    or not math.isfinite(lateral_closure_rate_mps)
                    or lateral_closure_rate_mps <= self.config.final_axis_hold_min_closure_rate_mps
                )
            )
            final_axis_hold_priority_suppresses_drift = (
                final_axis_hold_near_centerline_priority or final_axis_hold_window_priority
            )
        if final_axis_hold_priority_suppresses_drift:
            drift_compensation_ready = False
            drift_compensation_suppressed_by_latch = True
            drift_compensation_reason = "final_axis_hold_priority"
        if drift_compensation_ready:
            drift_compensation_reason = "active"
            abs_lateral_m = abs(state.lateral_deviation_m)
            abs_crosswind_mps = abs(state.crosswind_mps) if math.isfinite(state.crosswind_mps) else math.nan
            if abs_lateral_m < self.config.drift_compensation_min_abs_lateral_m:
                drift_compensation_reason = "small_lateral_gate"
            elif abs_lateral_m > self.config.drift_compensation_max_abs_lateral_m:
                drift_compensation_reason = "lateral_gate"
            elif abs(heading_error_for_course_hold_deg) > self.config.drift_compensation_max_abs_heading_error_deg:
                drift_compensation_reason = "heading_gate"
            elif (
                self.config.drift_compensation_min_abs_crosswind_mps > 0.0
                and (
                    not math.isfinite(abs_crosswind_mps)
                    or abs_crosswind_mps < self.config.drift_compensation_min_abs_crosswind_mps
                )
            ):
                drift_compensation_reason = "crosswind_gate"
            if drift_compensation_reason == "active":
                drift_shape_start_m = self.config.drift_compensation_shape_start_distance_m
                drift_shape_full_m = self.config.drift_compensation_shape_full_distance_m
                if (
                    math.isfinite(self.config.drift_compensation_near_lateral_gain_deg_per_m)
                    and math.isfinite(drift_shape_start_m)
                    and math.isfinite(drift_shape_full_m)
                    and drift_shape_start_m > drift_shape_full_m
                    and drift_shape_start_m > 0.0
                ):
                    drift_shape_factor = clamp(
                        (drift_shape_start_m - state.distance_to_threshold_m)
                        / (drift_shape_start_m - drift_shape_full_m),
                        0.0,
                        1.0,
                    )
                    drift_compensation_lateral_gain_deg_per_m += drift_shape_factor * (
                        self.config.drift_compensation_near_lateral_gain_deg_per_m
                        - drift_compensation_lateral_gain_deg_per_m
                    )
                drift_compensation_lateral_correction_deg = (
                    self.config.geometric_lateral_sign
                    * drift_compensation_lateral_gain_deg_per_m
                    * state.lateral_deviation_m
                )
                if self.config.drift_compensation_wind_triangle_enabled:
                    drift_airspeed_mps = state.indicated_airspeed_mps
                    if not math.isfinite(drift_airspeed_mps) or drift_airspeed_mps <= 1.0:
                        drift_airspeed_mps = state.ground_speed_mps
                    if math.isfinite(drift_airspeed_mps) and abs(drift_airspeed_mps) > 1.0:
                        drift_compensation_wind_triangle_crab_deg = math.degrees(
                            math.asin(
                                clamp(
                                    (state.crosswind_mps if math.isfinite(state.crosswind_mps) else 0.0)
                                    / abs(drift_airspeed_mps),
                                    -0.95,
                                    0.95,
                                )
                            )
                        )
                        drift_compensation_crosswind_correction_deg = (
                            self.config.drift_compensation_wind_triangle_scale
                            * drift_compensation_wind_triangle_crab_deg
                        )
                else:
                    drift_compensation_crosswind_correction_deg = (
                        self.config.drift_compensation_crosswind_gain_deg_per_mps
                        * (state.crosswind_mps if math.isfinite(state.crosswind_mps) else 0.0)
                    )
                max_drift_correction_deg = self.config.drift_compensation_max_correction_deg
                if max_drift_correction_deg <= 0.0 or not math.isfinite(max_drift_correction_deg):
                    max_drift_correction_deg = self.config.max_intercept_angle_deg
                max_drift_correction_deg = min(max_drift_correction_deg, self.config.max_intercept_angle_deg)
                drift_compensation_raw_intercept_angle_deg = clamp(
                    drift_compensation_lateral_correction_deg + drift_compensation_crosswind_correction_deg,
                    -max_drift_correction_deg,
                    max_drift_correction_deg,
                )
                drift_compensation_blend_weight = clamp(
                    self.config.drift_compensation_blend_weight,
                    0.0,
                    1.0,
                )
                final_axis_feedforward = (
                    self.config.drift_compensation_final_axis_feedforward_enabled
                    and final_axis_convergence_active
                    and math.isfinite(intercept_angle)
                )
                if final_axis_feedforward:
                    feedforward_weight = clamp(
                        self.config.drift_compensation_final_axis_feedforward_weight,
                        0.0,
                        1.0,
                    )
                    drift_compensation_intercept_angle_deg = clamp(
                        intercept_angle
                        + feedforward_weight * drift_compensation_raw_intercept_angle_deg,
                        -self.config.max_intercept_angle_deg,
                        self.config.max_intercept_angle_deg,
                    )
                    intercept_angle = drift_compensation_intercept_angle_deg
                    # Keep final-axis guidance as the owner; wind is a bounded
                    # heading feed-forward rather than an alternate controller.
                    drift_compensation_reason = "final_axis_feedforward"
                    drift_compensation_active = True
                else:
                    drift_compensation_intercept_angle_deg = drift_compensation_raw_intercept_angle_deg
                    if math.isfinite(intercept_angle):
                        drift_compensation_intercept_angle_deg = clamp(
                            (1.0 - drift_compensation_blend_weight) * intercept_angle
                            + drift_compensation_blend_weight * drift_compensation_raw_intercept_angle_deg,
                            -self.config.max_intercept_angle_deg,
                            self.config.max_intercept_angle_deg,
                        )
                    same_direction_as_existing = (
                        math.isfinite(intercept_angle)
                        and math.isfinite(drift_compensation_intercept_angle_deg)
                        and intercept_angle * drift_compensation_intercept_angle_deg > 0.0
                    )
                    if (
                        self.config.drift_compensation_preserve_stronger_intercept
                        and same_direction_as_existing
                        and abs(intercept_angle) > abs(drift_compensation_intercept_angle_deg)
                    ):
                        drift_compensation_intercept_angle_deg = intercept_angle
                    same_direction_as_geometric = (
                        math.isfinite(geometric_lateral_intercept_angle_deg)
                        and math.isfinite(drift_compensation_intercept_angle_deg)
                        and geometric_lateral_intercept_angle_deg * drift_compensation_intercept_angle_deg > 0.0
                    )
                    if (
                        self.config.drift_compensation_preserve_geometric_intercept
                        and same_direction_as_geometric
                        and abs_lateral_m >= self.config.drift_compensation_preserve_geometric_min_abs_lateral_m
                    ):
                        max_geometric_intercept_deg = self.config.drift_compensation_preserve_geometric_max_intercept_deg
                        if max_geometric_intercept_deg <= 0.0 or not math.isfinite(max_geometric_intercept_deg):
                            max_geometric_intercept_deg = self.config.max_intercept_angle_deg
                        max_geometric_intercept_deg = min(max_geometric_intercept_deg, self.config.max_intercept_angle_deg)
                        drift_compensation_geometric_candidate_deg = clamp(
                            geometric_lateral_intercept_angle_deg,
                            -max_geometric_intercept_deg,
                            max_geometric_intercept_deg,
                        )
                        if abs(drift_compensation_geometric_candidate_deg) > abs(drift_compensation_intercept_angle_deg):
                            drift_compensation_intercept_angle_deg = drift_compensation_geometric_candidate_deg
                            drift_compensation_preserved_geometric = True
                    intercept_angle = drift_compensation_intercept_angle_deg
                    lateral_guidance_source = "drift_compensation"
                    drift_compensation_active = True
        elif self.config.drift_compensation_enabled and not drift_compensation_suppressed_by_latch:
            drift_compensation_reason = "not_ready"
        if final_axis_hold_ready:
            final_axis_hold_reason = "active"
            abs_lateral_m = abs(final_lateral_error_m)
            closure_rate_gate_enabled = math.isfinite(self.config.final_axis_hold_min_closure_rate_mps)
            near_centerline_max_lateral_m = self.config.final_axis_hold_near_centerline_max_lateral_m
            near_centerline_min_divergence_rate_mps = max(
                self.config.final_axis_hold_near_centerline_min_divergence_rate_mps,
                0.0,
            )
            final_axis_hold_near_centerline_active = (
                self.config.final_axis_hold_near_centerline_enabled
                and near_centerline_max_lateral_m > 0.0
                and abs_lateral_m < self.config.final_axis_hold_min_lateral_m
                and abs_lateral_m <= near_centerline_max_lateral_m
                and abs(heading_error_for_course_hold_deg)
                <= self.config.final_axis_hold_max_heading_error_deg
                and math.isfinite(lateral_closure_rate_mps)
                and lateral_closure_rate_mps < -near_centerline_min_divergence_rate_mps
            )
            if (
                abs_lateral_m < self.config.final_axis_hold_min_lateral_m
                and not final_axis_hold_near_centerline_active
            ):
                final_axis_hold_reason = "small_lateral_gate"
            elif abs_lateral_m > self.config.final_axis_hold_max_lateral_m:
                final_axis_hold_reason = "lateral_gate"
            elif abs(heading_error_for_course_hold_deg) > self.config.final_axis_hold_max_heading_error_deg:
                final_axis_hold_reason = "heading_gate"
            elif (
                closure_rate_gate_enabled
                and math.isfinite(lateral_closure_rate_mps)
                and lateral_closure_rate_mps > self.config.final_axis_hold_min_closure_rate_mps
            ):
                final_axis_hold_reason = "closing_fast_gate"
            if final_axis_hold_near_centerline_active:
                final_axis_hold_reason = "near_centerline_antidrift"
            if final_axis_hold_reason in {"active", "near_centerline_antidrift"}:
                final_axis_hold_cross_track_convergence_reason = "disabled"
                if self.config.final_axis_hold_cross_track_convergence_enabled:
                    if (
                        state.distance_to_threshold_m
                        > self.config.final_axis_hold_cross_track_max_distance_m
                    ):
                        final_axis_hold_cross_track_convergence_reason = "distance_gate"
                    elif abs_lateral_m < self.config.final_axis_hold_cross_track_min_lateral_m:
                        final_axis_hold_cross_track_convergence_reason = "small_lateral_gate"
                    elif (
                        abs(heading_error_for_course_hold_deg)
                        > self.config.final_axis_hold_cross_track_max_heading_error_deg
                    ):
                        final_axis_hold_cross_track_convergence_reason = "heading_gate"
                    elif not math.isfinite(lateral_closure_rate_mps):
                        final_axis_hold_cross_track_convergence_reason = "no_closure_rate"
                    elif (
                        lateral_closure_rate_mps
                        > self.config.final_axis_hold_cross_track_min_closure_rate_mps
                    ):
                        final_axis_hold_cross_track_convergence_reason = "closing_fast_gate"
                    elif self.config.final_axis_hold_cross_track_min_intercept_deg <= 0.0:
                        final_axis_hold_cross_track_convergence_reason = "no_min_intercept"
                    else:
                        final_axis_hold_cross_track_convergence_reason = "active"
                        final_axis_hold_cross_track_convergence_active = True
                        final_axis_hold_cross_track_convergence_heading_damping_scale = clamp(
                            self.config.final_axis_hold_cross_track_heading_damping_scale,
                            0.0,
                            1.0,
                        )
                final_axis_hold_parallel_crab_reason = "disabled"
                if self.config.final_axis_hold_parallel_crab_enabled:
                    if (
                        state.distance_to_threshold_m
                        > self.config.final_axis_hold_parallel_crab_max_distance_m
                    ):
                        final_axis_hold_parallel_crab_reason = "distance_gate"
                    elif abs_lateral_m < self.config.final_axis_hold_parallel_crab_min_lateral_m:
                        final_axis_hold_parallel_crab_reason = "small_lateral_gate"
                    elif (
                        abs(heading_error_for_course_hold_deg)
                        > self.config.final_axis_hold_parallel_crab_max_heading_error_deg
                    ):
                        final_axis_hold_parallel_crab_reason = "heading_gate"
                    elif not math.isfinite(lateral_closure_rate_mps):
                        final_axis_hold_parallel_crab_reason = "no_closure_rate"
                    elif (
                        lateral_closure_rate_mps
                        > self.config.final_axis_hold_parallel_crab_min_closure_rate_mps
                    ):
                        final_axis_hold_parallel_crab_reason = "closing_fast_gate"
                    elif self.config.final_axis_hold_parallel_crab_min_intercept_deg <= 0.0:
                        final_axis_hold_parallel_crab_reason = "no_min_intercept"
                    else:
                        final_axis_hold_parallel_crab_reason = "active"
                        final_axis_hold_parallel_crab_active = True
                final_axis_hold_lateral_correction_deg = (
                    self.config.geometric_lateral_sign
                    * self.config.final_axis_hold_lateral_gain_deg_per_m
                    * final_lateral_error_m
                )
                final_axis_hold_crosswind_correction_deg = (
                    self.config.final_axis_hold_crosswind_gain_deg_per_mps
                    * (state.crosswind_mps if math.isfinite(state.crosswind_mps) else 0.0)
                )
                final_axis_hold_heading_damping_deg = (
                    -self.config.final_axis_hold_heading_damping_gain
                    * heading_error_for_course_hold_deg
                    * final_axis_hold_cross_track_convergence_heading_damping_scale
                )
                max_axis_hold_correction_deg = self.config.final_axis_hold_max_correction_deg
                if max_axis_hold_correction_deg <= 0.0 or not math.isfinite(max_axis_hold_correction_deg):
                    max_axis_hold_correction_deg = self.config.max_intercept_angle_deg
                if (
                    final_axis_hold_near_centerline_active
                    and self.config.final_axis_hold_near_centerline_max_correction_deg > 0.0
                    and math.isfinite(self.config.final_axis_hold_near_centerline_max_correction_deg)
                ):
                    max_axis_hold_correction_deg = min(
                        max_axis_hold_correction_deg,
                        self.config.final_axis_hold_near_centerline_max_correction_deg,
                    )
                max_axis_hold_correction_deg = min(
                    max_axis_hold_correction_deg,
                    self.config.max_intercept_angle_deg,
                )
                if final_axis_hold_parallel_crab_active:
                    max_parallel_crab_intercept_deg = self.config.final_axis_hold_parallel_crab_max_intercept_deg
                    if max_parallel_crab_intercept_deg > 0.0 and math.isfinite(max_parallel_crab_intercept_deg):
                        max_axis_hold_correction_deg = min(
                            max_axis_hold_correction_deg,
                            max_parallel_crab_intercept_deg,
                        )
                elif final_axis_hold_cross_track_convergence_active:
                    max_cross_track_intercept_deg = self.config.final_axis_hold_cross_track_max_intercept_deg
                    if max_cross_track_intercept_deg > 0.0 and math.isfinite(max_cross_track_intercept_deg):
                        max_axis_hold_correction_deg = min(
                            max_axis_hold_correction_deg,
                            max_cross_track_intercept_deg,
                        )
                final_axis_hold_raw_intercept_angle_deg = clamp(
                    final_axis_hold_lateral_correction_deg
                    + final_axis_hold_crosswind_correction_deg
                    + final_axis_hold_heading_damping_deg,
                    -max_axis_hold_correction_deg,
                    max_axis_hold_correction_deg,
                )
                min_axis_hold_correction_deg = self.config.final_axis_hold_min_correction_deg
                if (
                    final_axis_hold_near_centerline_active
                    and math.isfinite(self.config.final_axis_hold_near_centerline_min_correction_deg)
                ):
                    min_axis_hold_correction_deg = self.config.final_axis_hold_near_centerline_min_correction_deg
                if min_axis_hold_correction_deg <= 0.0 or not math.isfinite(min_axis_hold_correction_deg):
                    min_axis_hold_correction_deg = 0.0
                min_axis_hold_correction_deg = min(
                    min_axis_hold_correction_deg,
                    max_axis_hold_correction_deg,
                )
                if (
                    min_axis_hold_correction_deg > 0.0
                    and final_axis_hold_raw_intercept_angle_deg != 0.0
                    and abs(final_axis_hold_raw_intercept_angle_deg) < min_axis_hold_correction_deg
                ):
                    final_axis_hold_raw_intercept_angle_deg = math.copysign(
                        min_axis_hold_correction_deg,
                        final_axis_hold_raw_intercept_angle_deg,
                    )
                    final_axis_hold_min_correction_applied = True
                if final_axis_hold_cross_track_convergence_active:
                    required_cross_track_intercept_deg = min(
                        max(
                            self.config.final_axis_hold_cross_track_min_intercept_deg,
                            0.0,
                        ),
                        max_axis_hold_correction_deg,
                    )
                    if required_cross_track_intercept_deg > 0.0:
                        cross_track_direction_deg = final_axis_hold_lateral_correction_deg
                        if cross_track_direction_deg == 0.0:
                            cross_track_direction_deg = (
                                self.config.geometric_lateral_sign * final_lateral_error_m
                            )
                        final_axis_hold_cross_track_convergence_required_deg = math.copysign(
                            required_cross_track_intercept_deg,
                            cross_track_direction_deg,
                        )
                        same_direction_as_cross_track = (
                            final_axis_hold_raw_intercept_angle_deg
                            * final_axis_hold_cross_track_convergence_required_deg
                            > 0.0
                        )
                        if (
                            not same_direction_as_cross_track
                            or abs(final_axis_hold_raw_intercept_angle_deg)
                            < required_cross_track_intercept_deg
                        ):
                            final_axis_hold_raw_intercept_angle_deg = (
                                final_axis_hold_cross_track_convergence_required_deg
                            )
                if final_axis_hold_parallel_crab_active:
                    lateral_excess_m = max(
                        abs_lateral_m - self.config.final_axis_hold_parallel_crab_min_lateral_m,
                        0.0,
                    )
                    required_parallel_crab_deg = min(
                        max(
                            self.config.final_axis_hold_parallel_crab_min_intercept_deg
                            + lateral_excess_m
                            * self.config.final_axis_hold_parallel_crab_lateral_gain_deg_per_m,
                            0.0,
                        ),
                        max_axis_hold_correction_deg,
                    )
                    if required_parallel_crab_deg > 0.0:
                        parallel_crab_direction_deg = final_axis_hold_lateral_correction_deg
                        if parallel_crab_direction_deg == 0.0:
                            parallel_crab_direction_deg = (
                                self.config.geometric_lateral_sign * final_lateral_error_m
                            )
                        final_axis_hold_parallel_crab_required_deg = math.copysign(
                            required_parallel_crab_deg,
                            parallel_crab_direction_deg,
                        )
                        same_direction_as_parallel_crab = (
                            final_axis_hold_raw_intercept_angle_deg
                            * final_axis_hold_parallel_crab_required_deg
                            > 0.0
                        )
                        if (
                            not same_direction_as_parallel_crab
                            or abs(final_axis_hold_raw_intercept_angle_deg)
                            < required_parallel_crab_deg
                        ):
                            final_axis_hold_raw_intercept_angle_deg = (
                                final_axis_hold_parallel_crab_required_deg
                            )
                final_axis_hold_blend_weight = clamp(
                    self.config.final_axis_hold_blend_weight,
                    0.0,
                    1.0,
                )
                if (
                    final_axis_hold_near_centerline_active
                    and math.isfinite(self.config.final_axis_hold_near_centerline_blend_weight)
                ):
                    final_axis_hold_blend_weight = clamp(
                        self.config.final_axis_hold_near_centerline_blend_weight,
                        0.0,
                        1.0,
                    )
                if (
                    final_axis_hold_cross_track_convergence_active
                    and math.isfinite(self.config.final_axis_hold_cross_track_blend_weight)
                ):
                    final_axis_hold_blend_weight = clamp(
                        self.config.final_axis_hold_cross_track_blend_weight,
                        0.0,
                        1.0,
                    )
                if (
                    final_axis_hold_parallel_crab_active
                    and math.isfinite(self.config.final_axis_hold_parallel_crab_blend_weight)
                ):
                    final_axis_hold_blend_weight = clamp(
                        self.config.final_axis_hold_parallel_crab_blend_weight,
                        0.0,
                        1.0,
                    )
                final_axis_hold_intercept_angle_deg = final_axis_hold_raw_intercept_angle_deg
                if math.isfinite(intercept_angle):
                    final_axis_hold_intercept_angle_deg = clamp(
                        (1.0 - final_axis_hold_blend_weight) * intercept_angle
                        + final_axis_hold_blend_weight * final_axis_hold_raw_intercept_angle_deg,
                        -self.config.max_intercept_angle_deg,
                        self.config.max_intercept_angle_deg,
                    )
                    same_direction_as_existing = intercept_angle * final_axis_hold_intercept_angle_deg > 0.0
                    if (
                        self.config.final_axis_hold_preserve_stronger_existing
                        and same_direction_as_existing
                        and abs(intercept_angle) > abs(final_axis_hold_intercept_angle_deg)
                    ):
                        final_axis_hold_intercept_angle_deg = intercept_angle
                        final_axis_hold_preserved_stronger_existing = True
                intercept_angle = final_axis_hold_intercept_angle_deg
                lateral_guidance_source = "final_axis_hold"
                final_axis_hold_active = True
        elif self.config.final_axis_hold_enabled:
            final_axis_hold_reason = "not_ready"
        target_heading_deg = (state.runway_heading_deg + intercept_angle) % 360.0
        target_heading_error_deg = angle_diff_deg(target_heading_deg, state.yaw_deg)
        lateral_roll_limit_deg = self.config.max_roll_command_deg
        if large_offset_lateral_active:
            lateral_roll_limit_deg *= clamp(self.config.large_offset_lateral_roll_scale, 0.1, 1.0)
        if large_offset_lateral_overshoot_active:
            lateral_roll_limit_deg *= large_offset_lateral_scale
        roll_cmd_deg = clamp(
            self.config.roll_heading_gain * target_heading_error_deg,
            -lateral_roll_limit_deg,
            lateral_roll_limit_deg,
        )
        rudder_cmd_deg = math.nan
        if self.config.rudder_control_enabled and math.isfinite(target_heading_error_deg):
            yaw_rate_deg_s = state.r_deg_s if math.isfinite(state.r_deg_s) else 0.0
            rudder_cmd_deg = clamp(
                self.config.rudder_heading_gain * target_heading_error_deg
                - self.config.rudder_yaw_rate_damping_gain * yaw_rate_deg_s,
                -self.config.max_rudder_command_deg,
                self.config.max_rudder_command_deg,
            )
        pre_relax_roll_cmd_deg = roll_cmd_deg
        final_lateral_relax_active, final_lateral_relax_scale, final_lateral_relax_reason = (
            self._final_lateral_relax_active(state)
        )
        final_lateral_relax_rate_deg_s = self.config.max_roll_command_rate_deg_s
        if final_lateral_relax_active:
            roll_cmd_deg *= final_lateral_relax_scale
            if math.isfinite(self.config.final_lateral_relax_max_roll_deg):
                roll_cmd_deg = clamp(
                    roll_cmd_deg,
                    -self.config.final_lateral_relax_max_roll_deg,
                    self.config.final_lateral_relax_max_roll_deg,
                )
            if math.isfinite(self.config.final_lateral_relax_max_roll_rate_deg_s):
                final_lateral_relax_rate_deg_s = min(
                    final_lateral_relax_rate_deg_s,
                    self.config.final_lateral_relax_max_roll_rate_deg_s,
                )
        self.last_guidance.update(
            {
                "localizer_lateral_sign": self.config.localizer_lateral_sign,
                "lateral_guidance_source": lateral_guidance_source,
                "lateral_intercept_angle_deg": intercept_angle,
                "final_lateral_aimpoint_bias_m": final_lateral_aimpoint_bias_m,
                "final_lateral_error_m": final_lateral_error_m,
                "localizer_intercept_angle_deg": localizer_intercept_angle_deg,
                "geometric_lateral_active": float(geometric_lateral_active),
                "geometric_lateral_sign": self.config.geometric_lateral_sign,
                "geometric_lateral_intercept_angle_deg": geometric_lateral_intercept_angle_deg,
                "geometric_lateral_localizer_trim_deg": geometric_lateral_trim_deg,
                "geometric_lateral_lookahead_m": geometric_lateral_lookahead_m,
                "final_course_hold_active": float(final_course_hold_active),
                "final_course_hold_reason": final_course_hold_reason,
                "final_course_hold_lateral_correction_deg": final_course_hold_lateral_correction_deg,
                "final_course_hold_heading_correction_deg": final_course_hold_heading_correction_deg,
                "final_course_hold_localizer_correction_deg": final_course_hold_localizer_correction_deg,
                "final_course_hold_raw_intercept_angle_deg": final_course_hold_raw_intercept_angle_deg,
                "final_course_hold_pre_intercept_angle_deg": final_course_hold_pre_intercept_angle_deg,
                "final_course_hold_blend_weight": final_course_hold_blend_weight,
                "final_course_hold_shape_factor": final_course_hold_shape_factor,
                "final_course_hold_preserved_geometry": float(final_course_hold_preserved_geometry),
                "final_course_hold_intercept_angle_deg": final_course_hold_intercept_angle_deg,
                "final_axis_convergence_active": float(final_axis_convergence_active),
                "final_axis_convergence_reason": final_axis_convergence_reason,
                "final_axis_convergence_pre_source": final_axis_convergence_pre_source,
                "final_axis_convergence_pre_intercept_angle_deg": final_axis_convergence_pre_intercept_angle_deg,
                "final_axis_convergence_lateral_correction_deg": final_axis_convergence_lateral_correction_deg,
                "final_axis_convergence_intercept_angle_deg": final_axis_convergence_intercept_angle_deg,
                "final_axis_convergence_blend_weight": final_axis_convergence_blend_weight,
                "final_axis_convergence_shape_factor": final_axis_convergence_shape_factor,
                "final_axis_convergence_min_correction_deg": final_axis_convergence_min_correction_deg,
                "final_axis_convergence_min_correction_applied": float(
                    final_axis_convergence_min_correction_applied
                ),
                "final_axis_convergence_lateral_closure_rate_mps": lateral_closure_rate_mps,
                "final_axis_convergence_closure_boost_deg": final_axis_convergence_closure_boost_deg,
                "final_axis_convergence_closure_boost_applied": float(
                    final_axis_convergence_closure_boost_applied
                ),
                "final_axis_convergence_closure_boost_blocked_reason": (
                    final_axis_convergence_closure_boost_blocked_reason
                ),
                "final_axis_convergence_heading_gate_overridden": float(
                    final_axis_convergence_heading_gate_overridden
                ),
                "final_axis_convergence_centerline_latched": float(
                    final_axis_convergence_centerline_latched
                ),
                "final_axis_convergence_centerline_latch_reason": (
                    final_axis_convergence_centerline_latch_reason
                ),
                "final_axis_convergence_crossing_latch_applied": float(
                    final_axis_convergence_crossing_latch_applied
                ),
                "final_axis_convergence_latched_constraints_applied": float(
                    final_axis_convergence_latched_constraints_applied
                ),
                "drift_compensation_active": float(drift_compensation_active),
                "drift_compensation_reason": drift_compensation_reason,
                "drift_compensation_lateral_correction_deg": drift_compensation_lateral_correction_deg,
                "drift_compensation_lateral_gain_deg_per_m": drift_compensation_lateral_gain_deg_per_m,
                "drift_compensation_crosswind_correction_deg": drift_compensation_crosswind_correction_deg,
                "drift_compensation_wind_triangle_crab_deg": drift_compensation_wind_triangle_crab_deg,
                "drift_compensation_raw_intercept_angle_deg": drift_compensation_raw_intercept_angle_deg,
                "drift_compensation_intercept_angle_deg": drift_compensation_intercept_angle_deg,
                "drift_compensation_blend_weight": drift_compensation_blend_weight,
                "drift_compensation_geometric_candidate_deg": drift_compensation_geometric_candidate_deg,
                "drift_compensation_preserved_geometric": float(drift_compensation_preserved_geometric),
                "final_axis_hold_active": float(final_axis_hold_active),
                "final_axis_hold_reason": final_axis_hold_reason,
                "final_axis_hold_raw_intercept_angle_deg": final_axis_hold_raw_intercept_angle_deg,
                "final_axis_hold_intercept_angle_deg": final_axis_hold_intercept_angle_deg,
                "final_axis_hold_lateral_correction_deg": final_axis_hold_lateral_correction_deg,
                "final_axis_hold_crosswind_correction_deg": final_axis_hold_crosswind_correction_deg,
                "final_axis_hold_heading_damping_deg": final_axis_hold_heading_damping_deg,
                "final_axis_hold_blend_weight": final_axis_hold_blend_weight,
                "final_axis_hold_min_correction_applied": float(final_axis_hold_min_correction_applied),
                "final_axis_hold_near_centerline_active": float(final_axis_hold_near_centerline_active),
                "final_axis_hold_cross_track_convergence_active": float(
                    final_axis_hold_cross_track_convergence_active
                ),
                "final_axis_hold_cross_track_convergence_reason": (
                    final_axis_hold_cross_track_convergence_reason
                ),
                "final_axis_hold_cross_track_convergence_required_deg": (
                    final_axis_hold_cross_track_convergence_required_deg
                ),
                "final_axis_hold_cross_track_convergence_heading_damping_scale": (
                    final_axis_hold_cross_track_convergence_heading_damping_scale
                ),
                "final_axis_hold_parallel_crab_active": float(final_axis_hold_parallel_crab_active),
                "final_axis_hold_parallel_crab_reason": final_axis_hold_parallel_crab_reason,
                "final_axis_hold_parallel_crab_required_deg": final_axis_hold_parallel_crab_required_deg,
                "final_axis_hold_preserved_stronger_existing": float(
                    final_axis_hold_preserved_stronger_existing
                ),
                "large_offset_lateral_active": float(large_offset_lateral_active),
                "large_offset_lateral_overshoot_active": float(large_offset_lateral_overshoot_active),
                "large_offset_lateral_initial_sign": self._large_offset_initial_sign,
                "large_offset_lateral_scale": large_offset_lateral_scale,
                "large_offset_lateral_lookahead_m": large_offset_lateral_lookahead_m,
                "lateral_roll_limit_deg": lateral_roll_limit_deg,
                "phase_gate_localizer_signal_valid": float(localizer_signal_valid),
                "phase_gate_localizer_signal_captured": float(localizer_signal_captured),
                "phase_gate_geometric_lateral_captured": float(geometric_lateral_captured),
                "phase_gate_geometric_lateral_capture_arm_m": geometric_lateral_capture_arm_m,
                "lateral_target_heading_deg": target_heading_deg,
                "lateral_target_heading_error_deg": target_heading_error_deg,
                "lateral_roll_raw_cmd_deg": pre_relax_roll_cmd_deg,
                "lateral_roll_after_relax_cmd_deg": roll_cmd_deg,
                "final_lateral_relax_active": float(final_lateral_relax_active),
                "final_lateral_relax_reason": final_lateral_relax_reason,
                "final_lateral_relax_scale": final_lateral_relax_scale,
                "final_lateral_relax_roll_rate_deg_s": final_lateral_relax_rate_deg_s,
            }
        )
        final_pitch_relax_active = self._final_pitch_relax_active(state, geometric_altitude_error_m)
        final_pitch_relax_rate_deg_s = self.config.max_pitch_command_rate_deg_s
        if final_pitch_relax_active:
            pitch_cmd_deg = clamp(
                pitch_cmd_deg,
                self.config.final_pitch_relax_min_cmd_deg,
                self.config.final_pitch_relax_max_cmd_deg,
            )
            if math.isfinite(self.config.final_pitch_relax_max_rate_deg_s):
                final_pitch_relax_rate_deg_s = min(
                    final_pitch_relax_rate_deg_s,
                    self.config.final_pitch_relax_max_rate_deg_s,
                )
        if (
            bool(float(self.last_guidance.get("intercept_capture_sink_guard_active", 0.0)))
            and self.config.intercept_capture_sink_guard_pitch_rate_deg_s > 0.0
        ):
            final_pitch_relax_rate_deg_s = max(
                final_pitch_relax_rate_deg_s,
                self.config.intercept_capture_sink_guard_pitch_rate_deg_s,
            )
        high_path_recovery_nose_down_rate_active = False
        recovery_nose_down_rate_deg_s = (
            self.config.intercept_capture_high_path_recovery_nose_down_rate_deg_s
        )
        if (
            bool(float(self.last_guidance.get("intercept_high_path_recovery_active", 0.0)))
            and recovery_nose_down_rate_deg_s > 0.0
            and self._last_pitch_cmd_deg is not None
            and math.isfinite(pitch_cmd_deg)
            and pitch_cmd_deg < self._last_pitch_cmd_deg
        ):
            # Recovery may accelerate only a nose-down correction. The normal
            # comfort rate still governs every upward command.
            final_pitch_relax_rate_deg_s = max(
                final_pitch_relax_rate_deg_s,
                recovery_nose_down_rate_deg_s,
            )
            high_path_recovery_nose_down_rate_active = True
        self.last_guidance["final_pitch_relax_active"] = float(final_pitch_relax_active)
        self.last_guidance["final_pitch_relax_rate_deg_s"] = final_pitch_relax_rate_deg_s
        self.last_guidance["intercept_high_path_recovery_nose_down_rate_active"] = float(
            high_path_recovery_nose_down_rate_active
        )
        pitch_cmd_deg = clamp(
            pitch_cmd_deg,
            -self.config.max_pitch_command_deg,
            self.config.max_pitch_command_deg,
        )
        pitch_cmd_deg = self._slew_limit(
            pitch_cmd_deg,
            self._last_pitch_cmd_deg,
            final_pitch_relax_rate_deg_s,
            dt_s,
        )
        roll_cmd_deg = self._slew_limit(
            roll_cmd_deg,
            self._last_roll_cmd_deg,
            final_lateral_relax_rate_deg_s,
            dt_s,
        )
        rudder_cmd_deg = self._slew_limit(
            rudder_cmd_deg,
            self._last_rudder_cmd_deg,
            self.config.max_rudder_command_rate_deg_s,
            dt_s,
        )
        self._last_roll_cmd_deg = roll_cmd_deg if math.isfinite(roll_cmd_deg) else self._last_roll_cmd_deg
        self._last_rudder_cmd_deg = (
            rudder_cmd_deg if math.isfinite(rudder_cmd_deg) else self._last_rudder_cmd_deg
        )
        self.last_guidance["rudder_cmd_deg"] = rudder_cmd_deg
        speed_feedback_mps = (
            state.indicated_airspeed_mps
            if math.isfinite(state.indicated_airspeed_mps) and state.indicated_airspeed_mps > 30.0
            else state.ground_speed_mps
        )
        speed_target_mps = self.config.speed_target_mps
        if math.isfinite(speed_feedback_mps):
            speed_error_mps = speed_target_mps - speed_feedback_mps
            speed_pid_output = self.speed_pid.update(
                speed_error_mps,
                dt_s,
                measurement=speed_feedback_mps if self.config.speed.derivative_on_measurement else None,
            )
            throttle_cmd = clamp(
                self.config.speed_base_throttle + speed_pid_output,
                self.config.throttle_min,
                self.config.throttle_max,
            )
        else:
            speed_error_mps = math.nan
            speed_pid_output = math.nan
            throttle_cmd = math.nan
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
        approach_low_ias_guard_ready = (
            self.phase == "APPROACH"
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m >= self.config.approach_low_ias_guard_min_distance_m
        )
        low_ias_guard_active = (
            (self.phase == "INTERCEPT" or approach_low_ias_guard_ready)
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

        above_profile_capture_active = bool(
            float(self.last_guidance.get("above_profile_capture_active", 0.0) or 0.0)
        )
        if above_profile_capture_active and not low_ias_guard_active and not altitude_priority:
            if math.isfinite(self.config.above_profile_capture_max_throttle):
                throttle_cmd = min(
                    throttle_cmd,
                    clamp(
                        self.config.above_profile_capture_max_throttle,
                        self.config.throttle_min,
                        self.config.throttle_max,
                    ),
                )
            if self.config.above_profile_capture_airbrake_cmd_mm > 0.0:
                airbrake_cmd_mm = max(
                    airbrake_cmd_mm,
                    clamp(
                        self.config.above_profile_capture_airbrake_cmd_mm,
                        0.0,
                        self.config.max_airbrake_cmd_mm,
                    ),
                )
            if math.isfinite(self.config.above_profile_capture_pitch_ceiling_deg):
                pitch_cmd_deg = max(pitch_cmd_deg, self.config.above_profile_capture_pitch_ceiling_deg)

        if real_profile_vs_damper_active and not low_ias_guard_active and not altitude_priority:
            if math.isfinite(self.config.real_profile_vs_damper_pitch_ceiling_deg):
                pitch_cmd_deg = max(pitch_cmd_deg, self.config.real_profile_vs_damper_pitch_ceiling_deg)
            if math.isfinite(self.config.real_profile_vs_damper_max_throttle):
                throttle_cmd = min(
                    throttle_cmd,
                    clamp(
                        self.config.real_profile_vs_damper_max_throttle,
                        self.config.throttle_min,
                        self.config.throttle_max,
                    ),
                )
            if self.config.real_profile_vs_damper_airbrake_cmd_mm > 0.0:
                airbrake_cmd_mm = max(
                    airbrake_cmd_mm,
                    clamp(
                        self.config.real_profile_vs_damper_airbrake_cmd_mm,
                        0.0,
                        self.config.max_airbrake_cmd_mm,
                    ),
                )
        self.last_guidance["real_profile_vs_damper_active"] = float(real_profile_vs_damper_active)
        self.last_guidance["real_profile_vs_damper_error_m"] = unbiased_geometric_altitude_error_m
        self.last_guidance["real_profile_vs_damper_target_vs_mps"] = (
            self.config.real_profile_vs_damper_target_vs_mps if real_profile_vs_damper_active else math.nan
        )

        above_profile_energy_guard_active = (
            not valid_weight_on_wheels
            and self.phase in {"INTERCEPT", "APPROACH"}
            and not low_ias_guard_active
            and not altitude_priority
            and not bool(float(self.last_guidance.get("intercept_capture_sink_guard_active", 0.0)))
        )
        energy_guard_reason = "off"
        if above_profile_energy_guard_active:
            above_profile_energy_guard_active, energy_guard_reason = self._above_profile_energy_guard_active(
                state,
                above_profile_energy_guard_error_m,
                energy_projected_error_m,
            )
        if above_profile_energy_guard_active:
            if math.isfinite(self.config.above_profile_energy_guard_max_throttle):
                throttle_cmd = min(
                    throttle_cmd,
                    clamp(
                        self.config.above_profile_energy_guard_max_throttle,
                        self.config.throttle_min,
                        self.config.throttle_max,
                    ),
                )
            if self.config.above_profile_energy_guard_airbrake_cmd_mm > 0.0:
                airbrake_cmd_mm = max(
                    airbrake_cmd_mm,
                    clamp(
                        self.config.above_profile_energy_guard_airbrake_cmd_mm,
                        0.0,
                        self.config.max_airbrake_cmd_mm,
                    ),
                )
            # A capture profile already owns a bounded descent trajectory.
            # Let the energy guard cap throttle, but never let its softer
            # pitch floor overwrite the capture demand and arrest recovery
            # while the aircraft is still above the geometric path.
            intercept_capture_owns_pitch = (
                self.phase == "INTERCEPT"
                and self.last_guidance.get("vertical_guidance_mode") == "intercept_capture_profile"
            )
            above_profile_capture_owns_pitch = above_profile_capture_active
            if (
                not intercept_capture_owns_pitch
                and not above_profile_capture_owns_pitch
                and math.isfinite(self.config.above_profile_energy_guard_pitch_ceiling_deg)
            ):
                pitch_cmd_deg = max(pitch_cmd_deg, self.config.above_profile_energy_guard_pitch_ceiling_deg)
        self.last_guidance["above_profile_energy_guard_active"] = float(above_profile_energy_guard_active)
        self.last_guidance["above_profile_energy_guard_reason"] = energy_guard_reason
        self.last_guidance["above_profile_energy_guard_error_m"] = above_profile_energy_guard_error_m
        self.last_guidance["above_profile_energy_guard_filtered_error_m"] = energy_filtered_error_m
        self.last_guidance["above_profile_energy_guard_error_rate_mps"] = energy_error_rate_mps
        self.last_guidance["above_profile_energy_guard_projected_error_m"] = energy_projected_error_m
        self.last_guidance["above_profile_energy_guard_throttle_cap"] = (
            self.config.above_profile_energy_guard_max_throttle
            if above_profile_energy_guard_active
            and math.isfinite(self.config.above_profile_energy_guard_max_throttle)
            else math.nan
        )
        self.last_guidance["above_profile_energy_guard_airbrake_cmd_mm"] = (
            self.config.above_profile_energy_guard_airbrake_cmd_mm if above_profile_energy_guard_active else 0.0
        )
        above_profile_energy_guard_pitch_rate_deg_s = final_pitch_relax_rate_deg_s
        if (
            above_profile_energy_guard_active
            and math.isfinite(self.config.above_profile_energy_guard_max_pitch_rate_deg_s)
        ):
            above_profile_energy_guard_pitch_rate_deg_s = max(
                above_profile_energy_guard_pitch_rate_deg_s,
                self.config.above_profile_energy_guard_max_pitch_rate_deg_s,
            )
        self.last_guidance["above_profile_energy_guard_pitch_rate_deg_s"] = (
            above_profile_energy_guard_pitch_rate_deg_s
            if above_profile_energy_guard_active
            else math.nan
        )
        self.last_guidance["above_profile_capture_max_throttle"] = (
            self.config.above_profile_capture_max_throttle
            if above_profile_capture_active and math.isfinite(self.config.above_profile_capture_max_throttle)
            else math.nan
        )
        self.last_guidance["above_profile_capture_airbrake_cmd_mm"] = (
            self.config.above_profile_capture_airbrake_cmd_mm if above_profile_capture_active else 0.0
        )

        if self.phase == "FLARE":
            throttle_cmd = self.config.throttle_min
            airbrake_cmd_mm = 0.0
        elif self.phase == "ROLLOUT":
            throttle_cmd = 0.0
            airbrake_cmd_mm = self.config.rollout_airbrake_cmd_mm

        if (
            self.phase not in {"FLARE", "ROLLOUT"}
            and math.isfinite(throttle_cmd)
            and math.isfinite(speed_pid_output)
        ):
            self.speed_pid.track(
                throttle_cmd - self.config.speed_base_throttle,
                dt_s,
                commanded_output=speed_pid_output,
            )
        self.last_guidance["speed_pid_output"] = speed_pid_output
        self.last_guidance["speed_pid_integral"] = self.speed_pid.integral
        self.last_guidance["speed_pid_derivative"] = self.speed_pid.derivative
        self.last_guidance["control_dt_s"] = dt_s
        self.last_guidance["control_dt_source"] = control_dt_source

        if not math.isfinite(state.glideslope_deviation_dots) and not geometric_profile_ready:
            pitch_cmd_deg = math.nan
        if not math.isfinite(speed_feedback_mps):
            throttle_cmd = math.nan
            airbrake_cmd_mm = math.nan

        # Energy and low-speed guards are applied after the ordinary command
        # slew limiter. Limit the final command as well, so a safety override
        # cannot create a one-tick elevator step. A guard may use its own
        # bounded emergency rate when it needs more authority than the normal
        # comfort limit.
        if math.isfinite(pitch_cmd_deg):
            pitch_cmd_deg = self._slew_limit(
                pitch_cmd_deg,
                self._last_pitch_cmd_deg,
                above_profile_energy_guard_pitch_rate_deg_s,
                dt_s,
            )
            self._last_pitch_cmd_deg = pitch_cmd_deg

        if math.isfinite(current_lateral_abs_m) and math.isfinite(state.sim_time_s):
            self._last_lateral_deviation_m = state.lateral_deviation_m
            self._last_lateral_abs_m = current_lateral_abs_m
            self._last_lateral_time_s = state.sim_time_s

        throttle_left_norm, throttle_right_norm, engine_asymmetry_throttle_compensation_active, engine_asymmetry_throttle_compensation_reason = (
            engine_asymmetry_throttle_pair(
                throttle_cmd,
                self.config,
                active=self.phase in {"INTERCEPT", "APPROACH"},
            )
        )
        self.last_guidance["engine_asymmetry_throttle_compensation_active"] = float(
            engine_asymmetry_throttle_compensation_active
        )
        self.last_guidance["engine_asymmetry_throttle_compensation_reason"] = (
            engine_asymmetry_throttle_compensation_reason
        )
        self.last_guidance["throttle_left_norm"] = throttle_left_norm
        self.last_guidance["throttle_right_norm"] = throttle_right_norm

        control_valid_mask = 0
        if math.isfinite(pitch_cmd_deg):
            control_valid_mask |= CONTROL_VALID_ELEVATOR
        if math.isfinite(roll_cmd_deg):
            control_valid_mask |= CONTROL_VALID_AILERON
        if math.isfinite(rudder_cmd_deg):
            control_valid_mask |= CONTROL_VALID_RUDDER
        if math.isfinite(throttle_left_norm) and math.isfinite(throttle_right_norm):
            control_valid_mask |= CONTROL_VALID_THROTTLE_NORM
        if math.isfinite(airbrake_cmd_mm):
            control_valid_mask |= CONTROL_VALID_AIRBRAKE

        return ControlCommand(
            control_valid_mask=control_valid_mask,
            control_mode=1,
            elevator_cmd_g=pitch_cmd_deg,
            aileron_cmd_deg=roll_cmd_deg,
            rudder_cmd_deg=rudder_cmd_deg,
            throttle_left_norm=throttle_left_norm,
            throttle_right_norm=throttle_right_norm,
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


# Backward-compatible import name for scripts and frozen artifacts.  New code
# should use the architecture-accurate name above.
TwoPidApproachController = CascadedApproachController


def startup_stabilization_command(
    state: SimulatorState, config: ControllerConfig
) -> ControlCommand:
    """Return the bounded command used while a fresh teleport settles."""
    dynamic_pitch_ready = config.startup_command_stabilize_dynamic_enabled and all(
        math.isfinite(value)
        for value in (
            state.vertical_speed_mps,
            state.q_deg_s,
            config.startup_command_stabilize_pitch_deg,
            config.startup_command_stabilize_target_vs_mps,
            config.startup_command_stabilize_vs_gain_deg_per_mps,
            config.startup_command_stabilize_pitch_rate_damping_gain,
            config.startup_command_stabilize_overshoot_damping_gain,
            config.startup_command_stabilize_min_pitch_deg,
            config.startup_command_stabilize_max_pitch_deg,
        )
    )
    if dynamic_pitch_ready:
        # The UDP field is a pitch *target*. Use the scenario's spawn-pitch
        # anchor plus a small VS correction. Do not follow an already-moving
        # measured attitude while the airframe is still settling.
        vs_recovery_correction = config.startup_command_stabilize_vs_gain_deg_per_mps * (
            config.startup_command_stabilize_target_vs_mps - state.vertical_speed_mps
        )
        overshoot_damping = config.startup_command_stabilize_overshoot_damping_gain * max(
            0.0,
            state.pitch_deg - config.startup_command_stabilize_pitch_deg,
        )
        # A fast sink needs a positive recovery command, but completely
        # disabling attitude damping lets a spawned airframe keep pitching up
        # past the safe envelope. Preserve at least half of the VS recovery
        # term while damping excess measured attitude.
        if vs_recovery_correction > 0.0:
            overshoot_damping = min(overshoot_damping, 0.5 * vs_recovery_correction)
        pitch_rate_deg_s = state.q_deg_s
        max_abs_pitch_rate_deg_s = config.startup_command_stabilize_max_abs_pitch_rate_deg_s
        if math.isfinite(max_abs_pitch_rate_deg_s) and max_abs_pitch_rate_deg_s > 0.0:
            # Teleporting can create a one-tick angular-rate spike. It is not
            # an aerodynamic pitch rate and must not turn the settle assist
            # into a full nose-up command.
            pitch_rate_deg_s = clamp(
                pitch_rate_deg_s,
                -max_abs_pitch_rate_deg_s,
                max_abs_pitch_rate_deg_s,
            )
        target_pitch = (
            config.startup_command_stabilize_pitch_deg
            + vs_recovery_correction
            - config.startup_command_stabilize_pitch_rate_damping_gain * pitch_rate_deg_s
            - overshoot_damping
        )
        if (
            config.startup_command_stabilize_sink_pitch_floor_enabled
            and math.isfinite(state.pitch_deg)
        ):
            excess_sink_mps = max(
                config.startup_command_stabilize_target_vs_mps - state.vertical_speed_mps,
                0.0,
            )
            threshold_mps = max(
                config.startup_command_stabilize_sink_pitch_floor_threshold_mps,
                0.0,
            )
            if excess_sink_mps > threshold_mps:
                lead_deg = clamp(
                    max(
                        config.startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps,
                        0.0,
                    )
                    * excess_sink_mps,
                    0.0,
                    max(config.startup_command_stabilize_sink_pitch_lead_max_deg, 0.0),
                )
                # The bridge's pitch hold tracks this target. Keep it at or
                # slightly above the current attitude while the airframe is
                # in a substantial sink, rather than asking it to lower the
                # nose because a stale spawn anchor is smaller.
                target_pitch = max(target_pitch, state.pitch_deg + lead_deg)
        pitch_floor = min(
            config.startup_command_stabilize_min_pitch_deg,
            config.startup_command_stabilize_max_pitch_deg,
        )
        pitch_ceiling = max(
            config.startup_command_stabilize_min_pitch_deg,
            config.startup_command_stabilize_max_pitch_deg,
        )
        pitch_cmd_deg = clamp(
            target_pitch,
            max(pitch_floor, -config.max_pitch_command_deg),
            min(pitch_ceiling, config.max_pitch_command_deg),
        )
    else:
        pitch_cmd_deg = clamp(
            config.startup_command_stabilize_pitch_deg,
            -config.max_pitch_command_deg,
            config.max_pitch_command_deg,
        )
    if not math.isfinite(pitch_cmd_deg):
        pitch_cmd_deg = 0.0
    roll_cmd_deg = state.roll_deg if math.isfinite(state.roll_deg) else 0.0
    startup_heading_gain = max(config.startup_command_stabilize_heading_gain, 0.0)
    startup_max_roll_deg = max(config.startup_command_stabilize_max_roll_deg, 0.0)
    if (
        startup_heading_gain > 0.0
        and startup_max_roll_deg > 0.0
        and math.isfinite(state.runway_heading_deg)
        and math.isfinite(state.yaw_deg)
    ):
        runway_heading_error_deg = angle_diff_deg(state.runway_heading_deg, state.yaw_deg)
        roll_cmd_deg = clamp(
            startup_heading_gain * runway_heading_error_deg,
            -startup_max_roll_deg,
            startup_max_roll_deg,
        )
    throttle_cmd = config.startup_command_stabilize_throttle_norm
    dynamic_throttle_ready = config.startup_command_stabilize_dynamic_enabled and all(
        math.isfinite(value)
        for value in (
            state.indicated_airspeed_mps,
            config.startup_command_stabilize_throttle_norm,
            config.startup_command_stabilize_speed_throttle_gain,
            config.startup_command_stabilize_min_throttle_norm,
            config.startup_command_stabilize_max_throttle_norm,
        )
    )
    if dynamic_throttle_ready:
        target_ias = config.startup_command_stabilize_target_ias_mps
        if target_ias <= 0.0:
            target_ias = config.speed_target_mps
        if math.isfinite(target_ias):
            throttle_cmd += config.startup_command_stabilize_speed_throttle_gain * (
                target_ias - state.indicated_airspeed_mps
            )
            throttle_floor = min(
                config.startup_command_stabilize_min_throttle_norm,
                config.startup_command_stabilize_max_throttle_norm,
            )
            throttle_ceiling = max(
                config.startup_command_stabilize_min_throttle_norm,
                config.startup_command_stabilize_max_throttle_norm,
            )
            throttle_cmd = clamp(throttle_cmd, throttle_floor, throttle_ceiling)
    if not math.isfinite(throttle_cmd):
        throttle_cmd = 0.0
    throttle_cmd = clamp(throttle_cmd, 0.0, 1.0)
    throttle_left_norm, throttle_right_norm, _compensation_active, _compensation_reason = (
        engine_asymmetry_throttle_pair(throttle_cmd, config, active=True)
    )
    return ControlCommand(
        control_valid_mask=(
            CONTROL_VALID_ELEVATOR
            | CONTROL_VALID_AILERON
            | CONTROL_VALID_THROTTLE_NORM
        ),
        control_mode=1,
        elevator_cmd_g=pitch_cmd_deg,
        aileron_cmd_deg=roll_cmd_deg,
        throttle_left_norm=throttle_left_norm,
        throttle_right_norm=throttle_right_norm,
    )


def startup_handoff_state_stable(state: SimulatorState, config: ControllerConfig) -> bool:
    """Whether bounded teleport recovery may hand off to the cascade."""
    min_ias_mps = max(config.startup_command_stabilize_handoff_min_ias_mps, 0.0)
    if min_ias_mps > 0.0 and (
        not math.isfinite(state.indicated_airspeed_mps)
        or state.indicated_airspeed_mps < min_ias_mps
    ):
        return False
    max_abs_vs_mps = config.startup_command_stabilize_handoff_max_abs_vs_mps
    if math.isfinite(max_abs_vs_mps) and max_abs_vs_mps > 0.0 and (
        not math.isfinite(state.vertical_speed_mps)
        or abs(state.vertical_speed_mps) > max_abs_vs_mps
    ):
        return False
    max_abs_pitch_deg = config.startup_command_stabilize_handoff_max_abs_pitch_deg
    if math.isfinite(max_abs_pitch_deg) and max_abs_pitch_deg > 0.0 and (
        not math.isfinite(state.pitch_deg)
        or abs(state.pitch_deg) > max_abs_pitch_deg
    ):
        return False
    return True


def run_controller(config_path: str | Path) -> None:
    config = load_config(config_path)
    controller = CascadedApproachController(config)

    state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    state_sock.bind((config.state_bind_ip, config.state_bind_port))
    state_sock.settimeout(1.0)

    command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (config.command_target_ip, config.command_target_port)
    last_print_time = 0.0
    print_interval_s = 1.0 / max(config.console_rate_hz, 0.1)
    startup_arm_distance_m = config.startup_command_arm_distance_m
    startup_commands_armed = startup_arm_distance_m is None
    startup_arm_tolerance_m = max(config.startup_command_arm_distance_tolerance_m, 0.0)
    startup_arm_hold_s = max(config.startup_command_arm_hold_s, 0.0)
    startup_command_inhibit_s = max(config.startup_command_inhibit_s, 0.0)
    startup_arm_seen_at: float | None = None
    startup_handoff_stable_at: float | None = None
    last_startup_command: ControlCommand | None = None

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
            if not startup_commands_armed:
                distance_matches_spawn = (
                    math.isfinite(state.distance_to_threshold_m)
                    and abs(state.distance_to_threshold_m - startup_arm_distance_m)
                    <= startup_arm_tolerance_m
                )
                now = time.monotonic()
                if startup_arm_seen_at is None:
                    if not distance_matches_spawn:
                        continue
                    startup_arm_seen_at = now

                startup_hold_elapsed = now - startup_arm_seen_at >= startup_arm_hold_s
                state_stable = startup_handoff_state_stable(state, config)
                if not startup_hold_elapsed or not state_stable:
                    startup_handoff_stable_at = None
                elif startup_handoff_stable_at is None:
                    startup_handoff_stable_at = now
                startup_handoff_ready = (
                    startup_hold_elapsed
                    and state_stable
                    and startup_handoff_stable_at is not None
                    and now - startup_handoff_stable_at
                    >= max(config.startup_command_stabilize_handoff_stable_s, 0.0)
                )

                if not startup_handoff_ready:
                    startup_command = None
                    phase = "STARTUP_HOLD"
                    pitch_cmd = 0.0
                    roll_cmd = 0.0
                    throttle_cmd = 0.0
                    startup_command_inhibited = now - startup_arm_seen_at < startup_command_inhibit_s
                    if startup_command_inhibited:
                        phase = "STARTUP_INHIBIT"
                    elif config.startup_command_stabilize_enabled:
                        startup_command = startup_stabilization_command(state, config)
                        last_startup_command = startup_command
                        phase = "STARTUP_STABILIZE"
                        pitch_cmd = startup_command.elevator_cmd_g
                        roll_cmd = startup_command.aileron_cmd_deg
                        throttle_cmd = startup_command.throttle_left_norm

                    if now - last_print_time >= print_interval_s:
                        last_print_time = now
                        print(
                            "seq={seq:06d} phase={phase} src={src} "
                            "vdef={vdef:+.3f} hdef={hdef:+.3f} "
                            "pitch_cmd={pitch_cmd:+.3f} roll_cmd={roll_cmd:+.3f} thr={thr:.2f} airbr=0.0 sbr_cmd=0.00 "
                            "ra={ra:.1f}m baro={baro:.1f}m ias={ias:.1f}m/s gs={gs:.1f}m/s vs={vs:+.1f}m/s "
                            "pitch={pitch:+.1f} roll={roll:+.1f} hdg={hdg:.1f} "
                            "hdg_err={hdg_err:+.1f} wow={wow} latdev={latdev:+.1f}m "
                            "yp={yoke_pitch:+.3f} cyp={cockpit_yoke_pitch:+.3f} trim={trim:+.3f} "
                            "ovj={override_joystick:.0f} ovp={override_joystick_pitch:.0f} "
                            "lat={lat:.5f} lon={lon:.5f} dist={dist:.1f}m".format(
                                seq=sequence,
                                phase=phase,
                                src=f"{addr[0]}:{addr[1]}",
                                pitch_cmd=pitch_cmd,
                                roll_cmd=roll_cmd,
                                thr=throttle_cmd,
                                vdef=state.glideslope_deviation_dots,
                                hdef=state.localizer_deviation_dots,
                                ra=state.radio_altitude_m,
                                baro=state.baro_altitude_m,
                                ias=state.indicated_airspeed_mps,
                                gs=state.ground_speed_mps,
                                vs=state.vertical_speed_mps,
                                pitch=state.pitch_deg,
                                roll=state.roll_deg,
                                hdg=state.yaw_deg,
                                hdg_err=state.heading_error_deg,
                                wow=state.weight_on_wheels,
                                latdev=state.lateral_deviation_m,
                                yoke_pitch=state.yoke_pitch_ratio,
                                cockpit_yoke_pitch=state.cockpit_yoke_pitch_ratio,
                                trim=state.elevator_trim_ratio,
                                override_joystick=state.override_joystick,
                                override_joystick_pitch=state.override_joystick_pitch,
                                lat=state.latitude_deg,
                                lon=state.longitude_deg,
                                dist=state.distance_to_threshold_m,
                            )
                        )
                    if startup_command is not None and config.send_commands:
                        command_sock.sendto(controller.next_packet(startup_command), target)
                    continue

                # Do not carry PID/phase memory from the aircraft state that
                # existed before the runner teleported to this scenario.
                controller = CascadedApproachController(config)
                if last_startup_command is not None:
                    controller.prime_startup_handoff(last_startup_command, state)
                startup_commands_armed = True
            command = controller.update(state)
            now = time.monotonic()
            if now - last_print_time >= print_interval_s:
                last_print_time = now
                print(
                    "seq={seq:06d} phase={phase} src={src} vdef={vdef:+.3f} hdef={hdef:+.3f} "
                    "pitch_cmd={pitch:+.3f} roll_cmd={roll:+.3f} rudder_cmd={rudder:+.3f} thr={thr:.2f} airbr={airbr:.1f} "
                    "sbr_cmd={sbr:.2f} abr={abr} "
                    "vg={vg} fg={fg:.0f} lig={lig:.0f} apc={apc:.0f} apct={apct:+.1f} "
                    "hpra={hpra:.0f} hpre={hpre:+.2f} hppa={hppa:+.2f} hprol={hprol:.0f} hprr={hprr:.0f} vbl={vbl:.0f} vblw={vblw:.2f} "
                    "ice={ice:+.1f}m ico={ico:+.1f}m icvs={icvs:+.1f} icvl={icvl:+.2f} icva={icva:+.2f} icvp={icvp:+.1f} icxd={icxd:+.1f} ivd={ivd:+.2f} icsg={icsg:.0f} isgp={isgp:+.2f} "
                    "gssign={gssign:+.0f} gsgain={gsgain:.2f} gseff={gseff:.2f} gserr={gserr:+.3f} gscorr={gscorr:+.2f} "
                    "rpd={rpd:.0f} rpe={rpe:+.0f}m rpt={rpt:+.1f} eg={eg} egr={egr:+.1f} egp={egp:+.0f}m "
                    "ref={ref:.0f}m gref={gref:.0f}m gerr={gerr:+.0f}m "
                    "lg={lg} li={li:+.1f} lti={lti:+.1f} gli={gli:+.1f} glk={glk:.0f} "
                    "dca={dca:.0f} dcr={dcr} dkg={dkg:.3f} dcl={dcl:+.2f} dcc={dcc:+.2f} dct={dct:+.2f} dci={dci:+.2f} "
                    "fch={fch:.0f} fchr={fchr} fchc={fchc:+.1f} fchb={fchb:.2f} "
                    "fax={fax:.0f} faxr={faxr} faxc={faxc:+.1f} faxb={faxb:.2f} faxp={faxp:+.1f} "
                    "faxlat={faxlat:+.1f} faxl={faxl:.0f} faxlr={faxlr} faxlc={faxlc:.0f} "
                    "faxcr={faxcr:+.2f} faxboost={faxboost:.0f} "
                    "fah={fah:.0f} fahr={fahr} fahc={fahc:+.1f} fahb={fahb:.2f} "
                    "fahx={fahx:.0f} fahxr={fahxr} fahxd={fahxd:+.1f} "
                    "fahp={fahp:.0f} fahpr={fahpr} fahpd={fahpd:+.1f} "
                    "flr={flr:.0f} flrs={flrs:.2f} fpr={fpr:.0f} "
                    "ra={ra:.1f}m baro={baro:.1f}m ias={ias:.1f}m/s gs={gs:.1f}m/s vs={vs:+.1f}m/s "
                    "pitch={pitch_actual:+.1f} roll={roll_actual:+.1f} p={p_rate:+.2f} q={q_rate:+.2f} r={r_rate:+.2f} "
                    "nz={normal_accel:+.2f} ax={longitudinal_accel:+.2f} ay={lateral_accel:+.2f} "
                    "hdg={hdg:.1f} hdg_err={hdg_err:+.1f} wow={wow} latdev={latdev:+.1f}m "
                    "yp={yoke_pitch:+.3f} cyp={cockpit_yoke_pitch:+.3f} trim={trim:+.3f} "
                    "ovj={override_joystick:.0f} ovp={override_joystick_pitch:.0f} "
                    "lat={lat:.5f} lon={lon:.5f} dist={dist:.1f}m".format(
                        seq=sequence,
                        phase=controller.phase,
                        src=f"{addr[0]}:{addr[1]}",
                        vdef=state.glideslope_deviation_dots,
                        hdef=state.localizer_deviation_dots,
                        pitch=command.elevator_cmd_g,
                        roll=command.aileron_cmd_deg,
                        rudder=command.rudder_cmd_deg,
                        thr=command.throttle_left_norm,
                        airbr=command.airbrake_cmd_mm,
                        sbr=command.airbrake_cmd_mm / 55.0 if math.isfinite(command.airbrake_cmd_mm) else math.nan,
                        abr=controller.last_guidance.get("abort_reason", "-"),
                        vg=controller.last_guidance.get("vertical_guidance_mode", "-"),
                        fg=float(controller.last_guidance.get("final_below_profile_guard_active", 0.0)),
                        lig=float(controller.last_guidance.get("low_ias_guard_active", 0.0)),
                        apc=float(controller.last_guidance.get("above_profile_capture_active", 0.0)),
                        apct=float(controller.last_guidance.get("above_profile_capture_target_vs_mps", math.nan)),
                        hpra=float(controller.last_guidance.get("intercept_high_path_recovery_active", 0.0)),
                        hpre=float(
                            controller.last_guidance.get(
                                "intercept_high_path_recovery_extra_descent_mps", math.nan
                            )
                        ),
                        hppa=float(
                            controller.last_guidance.get(
                                "intercept_high_path_recovery_pitch_assist_deg", math.nan
                            )
                        ),
                        hprol=float(
                            controller.last_guidance.get(
                                "intercept_high_path_recovery_oversink_limited", 0.0
                            )
                        ),
                        hprr=float(
                            controller.last_guidance.get(
                                "intercept_high_path_recovery_nose_down_rate_active", 0.0
                            )
                        ),
                        vbl=float(controller.last_guidance.get("intercept_approach_vertical_blend_active", 0.0)),
                        vblw=float(controller.last_guidance.get("intercept_approach_vertical_blend_weight", 0.0)),
                        ice=float(controller.last_guidance.get("intercept_capture_error_m", math.nan)),
                        ico=float(controller.last_guidance.get("intercept_capture_offset_m", math.nan)),
                        icvs=float(controller.last_guidance.get("geometric_target_vs_mps", math.nan)),
                        icvl=float(
                            controller.last_guidance.get(
                                "intercept_capture_vs_lead_correction_mps", math.nan
                            )
                        ),
                        icva=float(
                            controller.last_guidance.get(
                                "intercept_capture_vertical_accel_mps2", math.nan
                            )
                        ),
                        icvp=float(
                            controller.last_guidance.get(
                                "intercept_capture_predicted_vs_mps", math.nan
                            )
                        ),
                        icxd=float(controller.last_guidance.get("intercept_capture_extra_descent_mps", math.nan)),
                        ivd=float(controller.last_guidance.get("intercept_vertical_damping_deg", math.nan)),
                        icsg=float(controller.last_guidance.get("intercept_capture_sink_guard_active", 0.0)),
                        isgp=float(
                            controller.last_guidance.get(
                                "intercept_capture_sink_guard_pitch_floor_deg", math.nan
                            )
                        ),
                        gssign=float(controller.last_guidance.get("glideslope_vertical_sign", math.nan)),
                        gsgain=float(controller.last_guidance.get("glideslope_vs_error_gain_active", math.nan)),
                        gseff=float(controller.last_guidance.get("glideslope_vs_gain_effective", math.nan)),
                        gserr=float(controller.last_guidance.get("glideslope_shaped_error_dots", math.nan)),
                        gscorr=float(controller.last_guidance.get("glideslope_vs_error_correction_mps", math.nan)),
                        rpd=float(controller.last_guidance.get("real_profile_vs_damper_active", 0.0)),
                        rpe=float(controller.last_guidance.get("real_profile_vs_damper_error_m", math.nan)),
                        rpt=float(controller.last_guidance.get("real_profile_vs_damper_target_vs_mps", math.nan)),
                        eg=controller.last_guidance.get("above_profile_energy_guard_reason", "off"),
                        egr=float(controller.last_guidance.get("above_profile_energy_guard_error_rate_mps", math.nan)),
                        egp=float(controller.last_guidance.get("above_profile_energy_guard_projected_error_m", math.nan)),
                        ref=float(controller.last_guidance.get("reference_altitude_m", math.nan)),
                        gref=(
                            state.baro_altitude_m
                            + float(controller.last_guidance.get("geometric_altitude_error_m", math.nan))
                            if math.isfinite(state.baro_altitude_m)
                            and math.isfinite(
                                float(controller.last_guidance.get("geometric_altitude_error_m", math.nan))
                            )
                            else math.nan
                        ),
                        gerr=float(controller.last_guidance.get("geometric_altitude_error_m", math.nan)),
                        lg=controller.last_guidance.get("lateral_guidance_source", "-"),
                        li=float(controller.last_guidance.get("lateral_intercept_angle_deg", math.nan)),
                        lti=float(controller.last_guidance.get("localizer_intercept_angle_deg", math.nan)),
                        gli=float(controller.last_guidance.get("geometric_lateral_intercept_angle_deg", math.nan)),
                        glk=float(controller.last_guidance.get("geometric_lateral_lookahead_m", math.nan)),
                        dca=float(controller.last_guidance.get("drift_compensation_active", 0.0)),
                        dcr=controller.last_guidance.get("drift_compensation_reason", "off"),
                        dkg=float(
                            controller.last_guidance.get(
                                "drift_compensation_lateral_gain_deg_per_m", math.nan
                            )
                        ),
                        dcl=float(
                            controller.last_guidance.get("drift_compensation_lateral_correction_deg", math.nan)
                        ),
                        dcc=float(
                            controller.last_guidance.get("drift_compensation_crosswind_correction_deg", math.nan)
                        ),
                        dct=float(
                            controller.last_guidance.get("drift_compensation_wind_triangle_crab_deg", math.nan)
                        ),
                        dci=float(
                            controller.last_guidance.get("drift_compensation_intercept_angle_deg", math.nan)
                        ),
                        fch=float(controller.last_guidance.get("final_course_hold_active", 0.0)),
                        fchr=controller.last_guidance.get("final_course_hold_reason", "off"),
                        fchc=float(controller.last_guidance.get("final_course_hold_intercept_angle_deg", math.nan)),
                        fchb=float(controller.last_guidance.get("final_course_hold_blend_weight", math.nan)),
                        fax=float(controller.last_guidance.get("final_axis_convergence_active", 0.0)),
                        faxr=controller.last_guidance.get("final_axis_convergence_reason", "off"),
                        faxc=float(controller.last_guidance.get("final_axis_convergence_intercept_angle_deg", math.nan)),
                        faxb=float(controller.last_guidance.get("final_axis_convergence_blend_weight", math.nan)),
                        faxp=float(
                            controller.last_guidance.get(
                                "final_axis_convergence_pre_intercept_angle_deg",
                                math.nan,
                            )
                        ),
                        faxlat=float(
                            controller.last_guidance.get(
                                "final_axis_convergence_lateral_correction_deg",
                                math.nan,
                            )
                        ),
                        faxl=float(
                            controller.last_guidance.get(
                                "final_axis_convergence_centerline_latched",
                                0.0,
                            )
                        ),
                        faxlr=controller.last_guidance.get(
                            "final_axis_convergence_centerline_latch_reason",
                            "off",
                        ),
                        faxlc=float(
                            controller.last_guidance.get(
                                "final_axis_convergence_latched_constraints_applied",
                                0.0,
                            )
                        ),
                        faxcr=float(
                            controller.last_guidance.get(
                                "final_axis_convergence_lateral_closure_rate_mps",
                                math.nan,
                            )
                        ),
                        faxboost=float(
                            controller.last_guidance.get(
                                "final_axis_convergence_closure_boost_applied",
                                0.0,
                            )
                        ),
                        fah=float(controller.last_guidance.get("final_axis_hold_active", 0.0)),
                        fahr=controller.last_guidance.get("final_axis_hold_reason", "off"),
                        fahc=float(controller.last_guidance.get("final_axis_hold_intercept_angle_deg", math.nan)),
                        fahb=float(controller.last_guidance.get("final_axis_hold_blend_weight", math.nan)),
                        fahx=float(
                            controller.last_guidance.get(
                                "final_axis_hold_cross_track_convergence_active",
                                0.0,
                            )
                        ),
                        fahxr=controller.last_guidance.get(
                            "final_axis_hold_cross_track_convergence_reason",
                            "off",
                        ),
                        fahxd=float(
                            controller.last_guidance.get(
                                "final_axis_hold_cross_track_convergence_required_deg",
                                math.nan,
                            )
                        ),
                        fahp=float(
                            controller.last_guidance.get(
                                "final_axis_hold_parallel_crab_active",
                                0.0,
                            )
                        ),
                        fahpr=controller.last_guidance.get(
                            "final_axis_hold_parallel_crab_reason",
                            "off",
                        ),
                        fahpd=float(
                            controller.last_guidance.get(
                                "final_axis_hold_parallel_crab_required_deg",
                                math.nan,
                            )
                        ),
                        flr=float(controller.last_guidance.get("final_lateral_relax_active", 0.0)),
                        flrs=float(controller.last_guidance.get("final_lateral_relax_scale", math.nan)),
                        fpr=float(controller.last_guidance.get("final_pitch_relax_active", 0.0)),
                        ra=state.radio_altitude_m,
                        baro=state.baro_altitude_m,
                        ias=state.indicated_airspeed_mps,
                        gs=state.ground_speed_mps,
                        vs=state.vertical_speed_mps,
                        pitch_actual=state.pitch_deg,
                        roll_actual=state.roll_deg,
                        p_rate=state.p_deg_s,
                        q_rate=state.q_deg_s,
                        r_rate=state.r_deg_s,
                        normal_accel=state.normal_accel_g,
                        longitudinal_accel=state.longitudinal_accel_mps2,
                        lateral_accel=state.lateral_accel_mps2,
                        hdg=state.yaw_deg,
                        hdg_err=state.heading_error_deg,
                        wow=state.weight_on_wheels,
                        latdev=state.lateral_deviation_m,
                        yoke_pitch=state.yoke_pitch_ratio,
                        cockpit_yoke_pitch=state.cockpit_yoke_pitch_ratio,
                        trim=state.elevator_trim_ratio,
                        override_joystick=state.override_joystick,
                        override_joystick_pitch=state.override_joystick_pitch,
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
