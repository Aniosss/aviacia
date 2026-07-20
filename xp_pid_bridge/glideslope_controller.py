from __future__ import annotations

import json
import math
import socket
import time
from dataclasses import dataclass
from pathlib import Path
from threading import Event
from typing import Any

from .packets import (
    CONTROL_MODE_MANUAL_TEST,
    CONTROL_VALID_AILERON,
    CONTROL_VALID_AIRBRAKE,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_RUDDER,
    CONTROL_VALID_THROTTLE_NORM,
    MSG_CONTROL_COMMAND,
    MSG_MODE_INDICATION,
    MSG_SIMULATOR_STATE,
    ControlCommand,
    ModeIndication,
    SimulatorState,
    clamp,
    pack_packet,
    unpack_packet_with_flags,
)
from .pid import PID, PidConfig
from .faults import FAULT_BITS


@dataclass(slots=True)
class ControllerConfig:
    state_bind_ip: str
    state_bind_port: int
    command_target_ip: str
    command_target_port: int
    mode_target_ip: str
    mode_target_port: int
    send_commands: bool
    send_mode_indications: bool
    console_rate_hz: float
    source_id: int
    min_dt_s: float
    max_dt_s: float
    abort_on_unstable_approach: bool
    abort_on_gear_misconfig: bool
    abort_on_stabilizer_jam: bool
    unstable_approach_timeout_s: float
    unstable_approach_max_radio_altitude_m: float
    unstable_approach_min_radio_altitude_m: float
    unstable_approach_max_lateral_m: float
    unstable_approach_max_heading_error_deg: float
    unstable_approach_heading_crab_compensation_enabled: bool
    unstable_approach_max_geometric_error_m: float
    unstable_approach_allow_converging_lateral_recovery: bool
    unstable_approach_recovery_min_distance_m: float
    unstable_approach_recovery_max_lateral_m: float
    unstable_approach_recovery_min_closure_rate_mps: float
    unstable_approach_allow_converging_heading_target_recovery: bool
    unstable_approach_heading_target_recovery_min_distance_m: float
    unstable_approach_heading_target_recovery_max_lateral_m: float
    unstable_approach_heading_target_recovery_max_error_deg: float
    unstable_approach_heading_target_recovery_min_improvement_deg_s: float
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
    # Keep the wide-capture director authoritative by default. A profile may
    # explicitly hand its final closure to the bounded final-axis director.
    large_offset_lateral_final_axis_handoff_enabled: bool
    large_offset_lateral_lookahead_ratio: float
    large_offset_lateral_lookahead_min_m: float
    large_offset_lateral_lookahead_max_m: float
    large_offset_lateral_max_correction_deg: float
    large_offset_lateral_roll_scale: float
    large_offset_lateral_overshoot_scale: float
    # Disabled by default. This is a bounded outer-guidance brake for a
    # measured XTE closing trajectory, not a PID gain change.
    lateral_predictive_brake_enabled: bool
    lateral_predictive_brake_min_distance_m: float
    lateral_predictive_brake_max_distance_m: float
    lateral_predictive_brake_min_lateral_m: float
    lateral_predictive_brake_max_lateral_m: float
    lateral_predictive_brake_horizon_s: float
    lateral_predictive_brake_full_strength_time_s: float
    lateral_predictive_brake_max_intercept_deg: float
    roll_heading_gain: float
    rudder_control_enabled: bool
    rudder_heading_gain: float
    rudder_yaw_rate_damping_gain: float
    max_rudder_command_deg: float
    max_rudder_command_rate_deg_s: float
    max_pitch_command_deg: float
    max_pitch_command_rate_deg_s: float
    # Optional, phase-scoped comfort limit. The global rate remains the
    # startup/intercept contract; this narrower limit applies only after the
    # controller is established on the final approach.
    approach_max_pitch_command_rate_deg_s: float
    approach_pitch_base_deg: float
    glideslope_nominal_deg: float
    glideslope_vertical_sign: float
    glideslope_vs_error_gain_mps_per_dot: float
    glideslope_vs_error_gain_near_mps_per_dot: float
    glideslope_vs_error_gain_far_distance_m: float
    glideslope_vs_error_gain_near_distance_m: float
    glideslope_vs_error_negative_gain_scale: float
    glideslope_error_deadband_dots: float
    # Optional causal low-pass filter for the measured ILS GS deviation.  It
    # is disabled by default so frozen baseline profiles retain their exact
    # command surface.
    glideslope_error_filter_enabled: bool
    glideslope_error_filter_tau_s: float
    glideslope_vs_error_correction_limit_mps: float
    glideslope_vs_gain: float
    glideslope_vs_gain_high_rate_start_mps: float
    glideslope_vs_gain_high_rate_full_mps: float
    glideslope_vs_gain_high_rate_min_scale: float
    # Optional gain schedule on the outer VS tracking residual. Unlike the
    # high-rate schedule, this is symmetric around the requested path speed
    # and therefore can reduce delayed recovery overshoot in either direction.
    # Infinite thresholds preserve all frozen command surfaces exactly.
    glideslope_vs_gain_error_start_mps: float
    glideslope_vs_gain_error_full_mps: float
    glideslope_vs_gain_error_min_scale: float
    # Optional bounded integral action closes a persistent vertical-speed
    # tracking offset without increasing the proportional gain into a hunt.
    # It is disabled by default to preserve frozen-profile command surfaces.
    approach_vs_integral_enabled: bool
    approach_vs_integral_start_distance_m: float
    approach_vs_integral_stop_distance_m: float
    approach_vs_integral_gain_deg_per_m: float
    approach_vs_integral_limit_m: float
    approach_vs_integral_max_abs_pitch_deg: float
    approach_vs_integral_deadband_mps: float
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
    final_axis_convergence_heading_crab_compensation_enabled: bool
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
    drift_compensation_crosswind_filter_tau_s: float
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
    drift_compensation_geometric_wind_feedforward_enabled: bool
    drift_compensation_final_axis_feedforward_enabled: bool
    drift_compensation_final_axis_feedforward_weight: float
    final_pitch_relax_distance_m: float
    final_pitch_relax_abs_error_m: float
    final_pitch_relax_min_cmd_deg: float
    final_pitch_relax_max_cmd_deg: float
    final_pitch_relax_max_rate_deg_s: float
    speed_target_mps: float
    # Optional final-approach IAS schedule. A non-finite target or an invalid
    # distance window preserves the historic fixed speed target exactly.
    final_speed_target_mps: float
    final_speed_schedule_start_distance_m: float
    final_speed_schedule_full_distance_m: float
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
    above_profile_energy_guard_max_speed_deficit_mps: float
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
    # Optional independently calibrated angle for the geometry cross-check.
    # NaN retains the control-law nominal angle for backwards compatibility.
    geometric_profile_glideslope_deg: float
    geometric_profile_altitude_bias_m: float
    # Optional final-only reference correction. Disabled without a valid window.
    geometric_profile_final_altitude_bias_m: float
    geometric_profile_final_bias_start_distance_m: float
    geometric_profile_final_bias_full_distance_m: float
    geometric_profile_start_distance_m: float
    geometric_profile_vs_gain: float
    geometric_profile_vs_correction_limit_mps: float
    geometric_profile_ils_blend: float
    # Optional final-only ILS-weight schedule. Disabled without a finite target
    # blend and a valid start/full distance window.
    geometric_profile_ils_final_blend: float
    geometric_profile_ils_final_blend_start_distance_m: float
    geometric_profile_ils_final_blend_full_distance_m: float
    # Optional reference-arbitration guard for a material low-path conflict:
    # geometry says the aircraft is below path while the raw ILS correction
    # still requests more sink. Disabled by default for frozen compatibility.
    low_path_geometry_blend_guard_enabled: bool
    low_path_geometry_blend_guard_start_error_m: float
    low_path_geometry_blend_guard_full_error_m: float
    low_path_geometry_blend_guard_min_ils_blend: float
    # Optional reciprocal reference-arbitration guard.  When the aircraft is
    # materially above the geometric path and the raw ILS asks for a shallower
    # descent than geometry, retain enough geometric authority to recapture
    # before the final ILS-only schedule begins.
    high_path_geometry_blend_guard_enabled: bool
    high_path_geometry_blend_guard_start_error_m: float
    high_path_geometry_blend_guard_full_error_m: float
    high_path_geometry_blend_guard_min_ils_blend: float
    final_below_profile_guard_distance_m: float
    final_below_profile_guard_error_m: float
    final_below_profile_min_vs_mps: float
    final_above_profile_guard_distance_m: float
    final_above_profile_guard_error_m: float
    final_above_profile_target_vs_mps: float
    # A non-zero width ramps the high-path descent request instead of applying
    # a discontinuous target-VS step at the guard threshold.
    final_above_profile_guard_blend_width_m: float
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
    intercept_approach_vertical_blend_max_vs_error_mps: float
    intercept_approach_vertical_blend_max_geometric_error_m: float
    # A separate output handoff prevents a discontinuous pitch demand when
    # the INTERCEPT capture law hands control to the final VS law. Disabled
    # by default so existing frozen profiles retain their exact trajectory.
    approach_vertical_handoff_enabled: bool
    approach_vertical_handoff_duration_s: float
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
    # Optional protection for the geometric INTERCEPT branch.  This is kept
    # disabled by default so frozen baseline profiles retain their behavior.
    intercept_geometric_oversink_guard_enabled: bool
    intercept_geometric_oversink_guard_margin_mps: float
    intercept_geometric_oversink_guard_gain_deg_per_mps: float
    intercept_geometric_oversink_guard_max_pitch_deg: float
    intercept_geometric_oversink_guard_pitch_rate_damping_gain: float
    intercept_geometric_oversink_guard_max_descent_mps: float
    intercept_geometric_oversink_guard_pitch_rate_deg_s: float
    # Optional terminal counterpart of the INTERCEPT oversink guard. It only
    # supplies an upward pitch floor while the APPROACH is already high and
    # sinking faster than its reference; disabled frozen profiles are exact.
    approach_geometric_oversink_guard_enabled: bool
    approach_geometric_oversink_guard_distance_m: float
    approach_geometric_oversink_guard_high_path_error_m: float
    approach_geometric_oversink_guard_margin_mps: float
    approach_geometric_oversink_guard_gain_deg_per_mps: float
    approach_geometric_oversink_guard_max_pitch_deg: float
    approach_geometric_oversink_guard_pitch_rate_damping_gain: float
    approach_geometric_oversink_guard_pitch_rate_deg_s: float
    # Optional target-VS governor for the geometric INTERCEPT branch.  Unlike
    # the legacy pitch floor, this limits the reference before vertical PID.
    intercept_geometric_vs_governor_enabled: bool
    intercept_geometric_vs_governor_max_descent_mps: float
    intercept_geometric_vs_governor_descent_rate_mps2: float
    intercept_geometric_vs_governor_oversink_error_scale_mps: float
    intercept_geometric_vs_governor_hold_approach_until_vs_stable: bool
    intercept_geometric_vs_governor_approach_vs_margin_mps: float
    # The geometric INTERCEPT law already owns its descent through target VS.
    # This optional, one-sided cap prevents a large *high-path* position error
    # (negative: reference minus actual altitude) from adding a second,
    # competing nose-down demand.  Infinite preserves frozen profiles exactly.
    intercept_geometric_high_path_error_limit_m: float
    # One-shot, default-off closed-loop identification pulse.  It is applied
    # before the ordinary command limits, never replaces the PID, and is only
    # armed from a measured stable INTERCEPT state.  APPROACH remains opt-in
    # for diagnostic-only traces that already begin on the captured path.
    system_id_pitch_pulse_enabled: bool
    system_id_pitch_pulse_amplitude_deg: float
    system_id_pitch_pulse_duration_s: float
    system_id_pitch_pulse_required_stable_s: float
    system_id_pitch_pulse_max_abs_vs_mps: float
    system_id_pitch_pulse_min_ias_mps: float
    system_id_pitch_pulse_max_ias_mps: float
    # Stability may be observed in a wider envelope before the perturbation
    # itself is armed in the narrow arm window. This makes a fixed-location
    # experiment possible without shortening its required continuous dwell.
    # The feature is explicitly default-off; ordinary profiles keep using the
    # arm window for dwell as before.
    system_id_pitch_pulse_stability_window_enabled: bool
    system_id_pitch_pulse_stability_min_distance_m: float
    system_id_pitch_pulse_stability_max_distance_m: float
    # The arm window can be narrower than the completion window.  A bounded
    # experiment that has already passed every safety gate must not be cut off
    # solely because the aircraft traverses the arm boundary during its held
    # post-response samples.  The completion floor is never allowed to expand
    # the arm envelope and defaults to the arm floor for existing profiles.
    system_id_pitch_pulse_min_distance_m: float
    system_id_pitch_pulse_completion_min_distance_m: float
    system_id_pitch_pulse_max_distance_m: float
    # Optional ILS-centre gate for closed-loop approach diagnostics. Infinite
    # by default so frozen/ordinary profiles retain their historical behavior.
    system_id_pitch_pulse_max_abs_glideslope_dots: float
    system_id_pitch_pulse_allow_approach: bool
    # A separate diagnostic-only opt-in for a level INTERCEPT operating point.
    # Default false preserves the frozen geometric-glideslope identification path.
    system_id_pitch_pulse_allow_intercept_altitude_hold: bool
    # Hold the current pitch target for an explicitly diagnostic-only inner
    # pitch response trace. Default false keeps all ordinary altitude laws.
    system_id_pitch_pulse_allow_intercept_attitude_hold: bool
    system_id_pitch_pulse_hold_base_demand_enabled: bool
    # Optional full measurement window around a diagnostic pulse.  With both
    # values at zero this remains the historical pulse-only hold behaviour.
    system_id_pitch_pulse_hold_pre_s: float
    system_id_pitch_pulse_hold_post_s: float
    system_id_pitch_pulse_max_abs_geometric_error_m: float
    system_id_pitch_pulse_max_abs_geometric_error_rate_mps: float
    system_id_pitch_pulse_max_abs_base_command_tracking_error_deg: float
    # Optional trajectory-relative admission gate for the diagnostic pulse.
    # A 3-degree descent is not stationary in absolute altitude, so this
    # checks whether the aircraft is settled around its commanded descent
    # trajectory before the test command is allowed to start.
    system_id_pitch_pulse_require_quasi_stationary: bool
    # A local dynamics identification may use the measured descent rate as
    # its stationarity operating point when a separately logged ILS/geometry
    # disagreement prevents an otherwise smooth trace from tracking either
    # reference exactly.  This is diagnostic-only and default-off; the
    # guidance-relative residual remains logged independently.
    system_id_pitch_pulse_stationary_use_measured_vs: bool
    system_id_pitch_pulse_max_abs_target_vs_error_mps: float
    system_id_pitch_pulse_max_abs_vs_accel_mps2: float
    system_id_pitch_pulse_max_abs_pitch_rate_deg_s: float
    # Diagnostic-only alternate input path.  It bypasses the bridge's
    # pitch-target-to-sidestick inner loop so a held pulse has a known input.
    # It is default-off and never used by an ordinary approach profile.
    system_id_direct_yoke_pulse_enabled: bool
    system_id_direct_yoke_pulse_amplitude_ratio: float
    system_id_direct_yoke_pulse_max_abs_ratio: float
    # A zero direct-yoke pulse is meaningful only as a matched diagnostic
    # control trajectory. Keep it separately opt-in so an accidental zero
    # amplitude remains an invalid pulse in all ordinary configurations.
    system_id_direct_yoke_zero_control_enabled: bool
    # The pitch-target path has the same explicit zero-input control rule.
    # It is diagnostic-only and defaults off, preserving the normal approach.
    system_id_pitch_zero_control_enabled: bool
    # Hold only the thrust/drag input during an already-admitted diagnostic
    # pitch pulse. This is deliberately narrower than disabling autothrottle
    # for an entire approach: the ordinary energy controller owns every other
    # tick, and any safety override makes the measurement invalid in telemetry.
    system_id_energy_hold_enabled: bool
    system_id_energy_hold_throttle_norm: float
    # A separately explicit extension for a bounded prehold/pulse/posthold
    # experiment. Default false preserves the historic pulse-only energy hold.
    system_id_energy_hold_include_pulse_hold_window: bool
    # A diagnostic hold may record an already-active altitude-priority
    # minimum only when it requests exactly the same bounded throttle.  It is
    # default-off so ordinary approaches and all other test inputs retain the
    # altitude safety override unchanged.
    system_id_energy_hold_allow_altitude_priority_match: bool
    # A geometry-reference disagreement may otherwise suppress the explicitly
    # held energy input even while the radio ILS is centred. This opt-in is
    # diagnostic-only and is bounded by a small disagreement envelope.
    system_id_energy_hold_allow_ils_centered_geometry_conflict: bool
    system_id_energy_hold_max_abs_geometric_conflict_m: float
    intercept_glideslope_arm_dots: float
    intercept_localizer_arm_dots: float
    intercept_heading_arm_deg: float
    intercept_lateral_arm_m: float
    intercept_target_heading_arm_deg: float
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
    flare_min_pitch_command_deg: float
    flare_pitch_recovery_rate_deg_s: float
    flare_max_distance_to_threshold_m: float
    rollout_pitch_command_deg: float
    rollout_airbrake_cmd_mm: float
    wow_valid_radio_altitude_m: float
    rollout_max_distance_before_threshold_m: float
    glideslope: PidConfig
    localizer: PidConfig
    speed: PidConfig
    # Optional inner-loop damping of measured vertical acceleration.  It is
    # disabled by default so frozen PID profiles keep their exact live law.
    vertical_accel_damping_gain_deg_per_mps2: float = 0.0
    vertical_accel_damping_filter_tau_s: float = 0.15
    vertical_accel_damping_max_abs_deg: float = math.inf
    # Predict only continuing sink in the APPROACH VS loop. This is disabled
    # by default so frozen profiles retain their exact command surface.
    approach_vs_lead_enabled: bool = False
    approach_vs_lead_time_s: float = 0.0
    approach_vs_lead_max_correction_mps: float = 0.0
    # Optional measurement-conditioning layer between the aircraft vertical
    # speed and the final VS-to-pitch loop.  The filter is deliberately
    # default-off.  When enabled, an actual oversink bypasses the filter so
    # the controller never delays an arrest command just to smooth recovery.
    # A positive blend width makes that bypass continuous, preserving the
    # legacy binary switch at the default width of zero.
    approach_vs_feedback_filter_enabled: bool = False
    approach_vs_feedback_filter_tau_s: float = 0.0
    approach_vs_feedback_filter_oversink_margin_mps: float = 0.0
    approach_vs_feedback_filter_oversink_blend_width_mps: float = 0.0
    # Optional slew limiter for the final vertical-speed reference.  This is
    # off by default so frozen profiles retain their existing command law.
    approach_target_vs_governor_enabled: bool = False
    approach_target_vs_rate_limit_mps2: float = math.inf
    # Keep high-rate smoothing from suppressing recovery when the geometric
    # path error says the aircraft is materially below the glidepath.
    glideslope_vs_gain_high_rate_disable_below_profile_error_m: float = math.inf
    # The converse opt-in escape hatch preserves descent-correction authority
    # when the aircraft remains materially above the geometric path. A negative
    # finite threshold is required; ``-inf`` preserves the frozen schedule.
    glideslope_vs_gain_high_rate_disable_above_profile_error_m: float = -math.inf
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
    # A finite value prevents the sink floor from ratcheting a post-teleport
    # recovery target upward with the measured attitude. The default preserves
    # established profiles; collection diagnostics may tighten it.
    startup_command_stabilize_sink_pitch_floor_max_attitude_deg: float = math.inf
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


def predictive_lateral_brake(
    intercept_angle_deg: float,
    lateral_error_m: float,
    lateral_closure_rate_mps: float,
    *,
    geometric_lateral_sign: float,
    horizon_s: float,
    full_strength_time_s: float,
    max_brake_intercept_deg: float,
) -> tuple[float, float, float | None]:
    """Blend a bounded outward intercept when an axis crossing is imminent."""
    if (
        not math.isfinite(intercept_angle_deg)
        or not math.isfinite(lateral_error_m)
        or not math.isfinite(lateral_closure_rate_mps)
        or lateral_closure_rate_mps <= 1e-4
        or abs(lateral_error_m) <= 1e-4
        or not math.isfinite(horizon_s)
        or horizon_s <= 0.0
        or not math.isfinite(max_brake_intercept_deg)
        or max_brake_intercept_deg <= 0.0
    ):
        return intercept_angle_deg, 0.0, None
    time_to_axis_s = abs(lateral_error_m) / lateral_closure_rate_mps
    if time_to_axis_s >= horizon_s:
        return intercept_angle_deg, 0.0, time_to_axis_s
    full_strength_time_s = clamp(full_strength_time_s, 0.0, horizon_s)
    denominator = max(horizon_s - full_strength_time_s, 1e-6)
    strength = clamp((horizon_s - time_to_axis_s) / denominator, 0.0, 1.0)
    toward_axis_sign = math.copysign(1.0, geometric_lateral_sign * lateral_error_m)
    if intercept_angle_deg * toward_axis_sign <= 0.0:
        return intercept_angle_deg, 0.0, time_to_axis_s
    outward_brake_deg = -toward_axis_sign * max_brake_intercept_deg
    return (
        (1.0 - strength) * intercept_angle_deg + strength * outward_brake_deg,
        strength,
        time_to_axis_s,
    )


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
        mode_target_ip=str(udp.get("mode_target_ip", "127.0.0.1")),
        mode_target_port=int(udp.get("mode_target_port", 50122)),
        send_commands=bool(raw.get("send_commands", False)),
        send_mode_indications=bool(raw.get("send_mode_indications", True)),
        console_rate_hz=float(raw.get("console_rate_hz", 2.0)),
        source_id=int(raw.get("source_id", 0xC0DE0002)),
        min_dt_s=float(raw.get("min_dt_s", 0.005)),
        max_dt_s=float(raw.get("max_dt_s", 0.2)),
        abort_on_unstable_approach=bool(raw.get("abort_on_unstable_approach", True)),
        abort_on_gear_misconfig=bool(raw.get("abort_on_gear_misconfig", True)),
        # A jam fixes the bridge's pitch command and removes the PID's direct
        # vertical authority. Keep the historic behavior by default; dedicated
        # shield profiles opt in to an airborne fail-closed abort.
        abort_on_stabilizer_jam=bool(raw.get("abort_on_stabilizer_jam", False)),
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
        unstable_approach_heading_crab_compensation_enabled=bool(
            raw.get("unstable_approach_heading_crab_compensation_enabled", False)
        ),
        unstable_approach_max_geometric_error_m=float(
            raw.get("unstable_approach_max_geometric_error_m", 25.0)
        ),
        unstable_approach_allow_converging_lateral_recovery=bool(
            raw.get("unstable_approach_allow_converging_lateral_recovery", False)
        ),
        unstable_approach_recovery_min_distance_m=float(
            raw.get("unstable_approach_recovery_min_distance_m", math.inf)
        ),
        unstable_approach_recovery_max_lateral_m=float(
            raw.get("unstable_approach_recovery_max_lateral_m", 0.0)
        ),
        unstable_approach_recovery_min_closure_rate_mps=float(
            raw.get("unstable_approach_recovery_min_closure_rate_mps", math.inf)
        ),
        unstable_approach_allow_converging_heading_target_recovery=bool(
            raw.get("unstable_approach_allow_converging_heading_target_recovery", False)
        ),
        unstable_approach_heading_target_recovery_min_distance_m=float(
            raw.get("unstable_approach_heading_target_recovery_min_distance_m", math.inf)
        ),
        unstable_approach_heading_target_recovery_max_lateral_m=float(
            raw.get("unstable_approach_heading_target_recovery_max_lateral_m", 0.0)
        ),
        unstable_approach_heading_target_recovery_max_error_deg=float(
            raw.get("unstable_approach_heading_target_recovery_max_error_deg", 0.0)
        ),
        unstable_approach_heading_target_recovery_min_improvement_deg_s=float(
            raw.get("unstable_approach_heading_target_recovery_min_improvement_deg_s", math.inf)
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
        large_offset_lateral_final_axis_handoff_enabled=bool(
            raw.get("large_offset_lateral_final_axis_handoff_enabled", False)
        ),
        large_offset_lateral_lookahead_ratio=float(raw.get("large_offset_lateral_lookahead_ratio", 0.18)),
        large_offset_lateral_lookahead_min_m=float(raw.get("large_offset_lateral_lookahead_min_m", 1800.0)),
        large_offset_lateral_lookahead_max_m=float(raw.get("large_offset_lateral_lookahead_max_m", 5200.0)),
        large_offset_lateral_max_correction_deg=float(raw.get("large_offset_lateral_max_correction_deg", 18.0)),
        large_offset_lateral_roll_scale=float(raw.get("large_offset_lateral_roll_scale", 0.8)),
        large_offset_lateral_overshoot_scale=float(raw.get("large_offset_lateral_overshoot_scale", 0.35)),
        lateral_predictive_brake_enabled=bool(raw.get("lateral_predictive_brake_enabled", False)),
        lateral_predictive_brake_min_distance_m=float(raw.get("lateral_predictive_brake_min_distance_m", 0.0)),
        lateral_predictive_brake_max_distance_m=float(raw.get("lateral_predictive_brake_max_distance_m", math.inf)),
        lateral_predictive_brake_min_lateral_m=float(raw.get("lateral_predictive_brake_min_lateral_m", 0.0)),
        lateral_predictive_brake_max_lateral_m=float(raw.get("lateral_predictive_brake_max_lateral_m", math.inf)),
        lateral_predictive_brake_horizon_s=float(raw.get("lateral_predictive_brake_horizon_s", 0.0)),
        lateral_predictive_brake_full_strength_time_s=float(
            raw.get("lateral_predictive_brake_full_strength_time_s", 0.0)
        ),
        lateral_predictive_brake_max_intercept_deg=float(
            raw.get("lateral_predictive_brake_max_intercept_deg", 0.0)
        ),
        roll_heading_gain=float(raw.get("roll_heading_gain", 0.55)),
        rudder_control_enabled=bool(raw.get("rudder_control_enabled", False)),
        rudder_heading_gain=float(raw.get("rudder_heading_gain", 0.12)),
        rudder_yaw_rate_damping_gain=float(raw.get("rudder_yaw_rate_damping_gain", 0.06)),
        max_rudder_command_deg=float(raw.get("max_rudder_command_deg", 4.0)),
        max_rudder_command_rate_deg_s=float(raw.get("max_rudder_command_rate_deg_s", 3.0)),
        max_pitch_command_deg=float(raw.get("max_pitch_command_deg", 8.0)),
        max_pitch_command_rate_deg_s=float(raw.get("max_pitch_command_rate_deg_s", math.inf)),
        approach_max_pitch_command_rate_deg_s=float(
            raw.get("approach_max_pitch_command_rate_deg_s", math.inf)
        ),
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
        glideslope_error_filter_enabled=bool(raw.get("glideslope_error_filter_enabled", False)),
        glideslope_error_filter_tau_s=float(raw.get("glideslope_error_filter_tau_s", 0.0)),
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
        glideslope_vs_gain_error_start_mps=float(
            raw.get("glideslope_vs_gain_error_start_mps", math.inf)
        ),
        glideslope_vs_gain_error_full_mps=float(
            raw.get("glideslope_vs_gain_error_full_mps", math.inf)
        ),
        glideslope_vs_gain_error_min_scale=float(
            raw.get("glideslope_vs_gain_error_min_scale", 1.0)
        ),
        approach_vs_integral_enabled=bool(raw.get("approach_vs_integral_enabled", False)),
        approach_vs_integral_start_distance_m=float(
            raw.get("approach_vs_integral_start_distance_m", 0.0)
        ),
        approach_vs_integral_stop_distance_m=float(
            raw.get("approach_vs_integral_stop_distance_m", 0.0)
        ),
        approach_vs_integral_gain_deg_per_m=float(
            raw.get("approach_vs_integral_gain_deg_per_m", 0.0)
        ),
        approach_vs_integral_limit_m=float(raw.get("approach_vs_integral_limit_m", 0.0)),
        approach_vs_integral_max_abs_pitch_deg=float(
            raw.get("approach_vs_integral_max_abs_pitch_deg", 0.0)
        ),
        approach_vs_integral_deadband_mps=float(raw.get("approach_vs_integral_deadband_mps", 0.0)),
        vertical_accel_damping_gain_deg_per_mps2=float(
            raw.get("vertical_accel_damping_gain_deg_per_mps2", 0.0)
        ),
        vertical_accel_damping_filter_tau_s=float(raw.get("vertical_accel_damping_filter_tau_s", 0.15)),
        vertical_accel_damping_max_abs_deg=float(raw.get("vertical_accel_damping_max_abs_deg", math.inf)),
        approach_vs_lead_enabled=bool(raw.get("approach_vs_lead_enabled", False)),
        approach_vs_lead_time_s=float(raw.get("approach_vs_lead_time_s", 0.0)),
        approach_vs_lead_max_correction_mps=float(raw.get("approach_vs_lead_max_correction_mps", 0.0)),
        approach_vs_feedback_filter_enabled=bool(raw.get("approach_vs_feedback_filter_enabled", False)),
        approach_vs_feedback_filter_tau_s=float(raw.get("approach_vs_feedback_filter_tau_s", 0.0)),
        approach_vs_feedback_filter_oversink_margin_mps=float(
            raw.get("approach_vs_feedback_filter_oversink_margin_mps", 0.0)
        ),
        approach_vs_feedback_filter_oversink_blend_width_mps=float(
            raw.get("approach_vs_feedback_filter_oversink_blend_width_mps", 0.0)
        ),
        approach_target_vs_governor_enabled=bool(raw.get("approach_target_vs_governor_enabled", False)),
        approach_target_vs_rate_limit_mps2=float(raw.get("approach_target_vs_rate_limit_mps2", math.inf)),
        glideslope_vs_gain_high_rate_disable_below_profile_error_m=float(
            raw.get("glideslope_vs_gain_high_rate_disable_below_profile_error_m", math.inf)
        ),
        glideslope_vs_gain_high_rate_disable_above_profile_error_m=float(
            raw.get("glideslope_vs_gain_high_rate_disable_above_profile_error_m", -math.inf)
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
        final_axis_convergence_heading_crab_compensation_enabled=bool(
            raw.get("final_axis_convergence_heading_crab_compensation_enabled", False)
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
        drift_compensation_crosswind_filter_tau_s=float(
            raw.get("drift_compensation_crosswind_filter_tau_s", 0.0)
        ),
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
        drift_compensation_geometric_wind_feedforward_enabled=bool(
            raw.get("drift_compensation_geometric_wind_feedforward_enabled", False)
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
        final_speed_target_mps=float(raw.get("final_speed_target_mps", math.nan)),
        final_speed_schedule_start_distance_m=float(
            raw.get("final_speed_schedule_start_distance_m", math.inf)
        ),
        final_speed_schedule_full_distance_m=float(
            raw.get("final_speed_schedule_full_distance_m", -math.inf)
        ),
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
        above_profile_energy_guard_max_speed_deficit_mps=float(
            raw.get("above_profile_energy_guard_max_speed_deficit_mps", math.inf)
        ),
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
        geometric_profile_glideslope_deg=float(
            raw.get("geometric_profile_glideslope_deg", math.nan)
        ),
        geometric_profile_altitude_bias_m=float(raw.get("geometric_profile_altitude_bias_m", 0.0)),
        geometric_profile_final_altitude_bias_m=float(
            raw.get("geometric_profile_final_altitude_bias_m", 0.0)
        ),
        geometric_profile_final_bias_start_distance_m=float(
            raw.get("geometric_profile_final_bias_start_distance_m", 0.0)
        ),
        geometric_profile_final_bias_full_distance_m=float(
            raw.get("geometric_profile_final_bias_full_distance_m", 0.0)
        ),
        geometric_profile_start_distance_m=float(raw.get("geometric_profile_start_distance_m", math.inf)),
        geometric_profile_vs_gain=float(raw.get("geometric_profile_vs_gain", 0.012)),
        geometric_profile_vs_correction_limit_mps=float(
            raw.get("geometric_profile_vs_correction_limit_mps", 3.0)
        ),
        geometric_profile_ils_blend=float(raw.get("geometric_profile_ils_blend", 1.0)),
        geometric_profile_ils_final_blend=float(
            raw.get("geometric_profile_ils_final_blend", math.nan)
        ),
        geometric_profile_ils_final_blend_start_distance_m=float(
            raw.get("geometric_profile_ils_final_blend_start_distance_m", 0.0)
        ),
        geometric_profile_ils_final_blend_full_distance_m=float(
            raw.get("geometric_profile_ils_final_blend_full_distance_m", 0.0)
        ),
        low_path_geometry_blend_guard_enabled=bool(
            raw.get("low_path_geometry_blend_guard_enabled", False)
        ),
        low_path_geometry_blend_guard_start_error_m=float(
            raw.get("low_path_geometry_blend_guard_start_error_m", math.inf)
        ),
        low_path_geometry_blend_guard_full_error_m=float(
            raw.get("low_path_geometry_blend_guard_full_error_m", math.inf)
        ),
        low_path_geometry_blend_guard_min_ils_blend=float(
            raw.get("low_path_geometry_blend_guard_min_ils_blend", 1.0)
        ),
        high_path_geometry_blend_guard_enabled=bool(
            raw.get("high_path_geometry_blend_guard_enabled", False)
        ),
        high_path_geometry_blend_guard_start_error_m=float(
            raw.get("high_path_geometry_blend_guard_start_error_m", math.inf)
        ),
        high_path_geometry_blend_guard_full_error_m=float(
            raw.get("high_path_geometry_blend_guard_full_error_m", math.inf)
        ),
        high_path_geometry_blend_guard_min_ils_blend=float(
            raw.get("high_path_geometry_blend_guard_min_ils_blend", 1.0)
        ),
        final_below_profile_guard_distance_m=float(raw.get("final_below_profile_guard_distance_m", 0.0)),
        final_below_profile_guard_error_m=float(raw.get("final_below_profile_guard_error_m", 15.0)),
        final_below_profile_min_vs_mps=float(raw.get("final_below_profile_min_vs_mps", 0.5)),
        final_above_profile_guard_distance_m=float(raw.get("final_above_profile_guard_distance_m", 0.0)),
        final_above_profile_guard_error_m=float(raw.get("final_above_profile_guard_error_m", 30.0)),
        final_above_profile_target_vs_mps=float(raw.get("final_above_profile_target_vs_mps", -5.0)),
        final_above_profile_guard_blend_width_m=float(
            raw.get("final_above_profile_guard_blend_width_m", 0.0)
        ),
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
        intercept_approach_vertical_blend_max_vs_error_mps=float(
            raw.get("intercept_approach_vertical_blend_max_vs_error_mps", math.inf)
        ),
        intercept_approach_vertical_blend_max_geometric_error_m=float(
            raw.get("intercept_approach_vertical_blend_max_geometric_error_m", math.inf)
        ),
        approach_vertical_handoff_enabled=bool(raw.get("approach_vertical_handoff_enabled", False)),
        approach_vertical_handoff_duration_s=float(
            raw.get("approach_vertical_handoff_duration_s", 0.0)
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
        intercept_geometric_oversink_guard_enabled=bool(
            raw.get("intercept_geometric_oversink_guard_enabled", False)
        ),
        intercept_geometric_oversink_guard_margin_mps=float(
            raw.get("intercept_geometric_oversink_guard_margin_mps", 0.0)
        ),
        intercept_geometric_oversink_guard_gain_deg_per_mps=float(
            raw.get("intercept_geometric_oversink_guard_gain_deg_per_mps", 0.0)
        ),
        intercept_geometric_oversink_guard_max_pitch_deg=float(
            raw.get("intercept_geometric_oversink_guard_max_pitch_deg", 0.0)
        ),
        intercept_geometric_oversink_guard_pitch_rate_damping_gain=float(
            raw.get("intercept_geometric_oversink_guard_pitch_rate_damping_gain", 0.0)
        ),
        intercept_geometric_oversink_guard_max_descent_mps=float(
            raw.get("intercept_geometric_oversink_guard_max_descent_mps", math.inf)
        ),
        intercept_geometric_oversink_guard_pitch_rate_deg_s=float(
            raw.get("intercept_geometric_oversink_guard_pitch_rate_deg_s", 0.0)
        ),
        approach_geometric_oversink_guard_enabled=bool(
            raw.get("approach_geometric_oversink_guard_enabled", False)
        ),
        approach_geometric_oversink_guard_distance_m=float(
            raw.get("approach_geometric_oversink_guard_distance_m", 0.0)
        ),
        approach_geometric_oversink_guard_high_path_error_m=float(
            raw.get("approach_geometric_oversink_guard_high_path_error_m", math.inf)
        ),
        approach_geometric_oversink_guard_margin_mps=float(
            raw.get("approach_geometric_oversink_guard_margin_mps", 0.0)
        ),
        approach_geometric_oversink_guard_gain_deg_per_mps=float(
            raw.get("approach_geometric_oversink_guard_gain_deg_per_mps", 0.0)
        ),
        approach_geometric_oversink_guard_max_pitch_deg=float(
            raw.get("approach_geometric_oversink_guard_max_pitch_deg", 0.0)
        ),
        approach_geometric_oversink_guard_pitch_rate_damping_gain=float(
            raw.get("approach_geometric_oversink_guard_pitch_rate_damping_gain", 0.0)
        ),
        approach_geometric_oversink_guard_pitch_rate_deg_s=float(
            raw.get("approach_geometric_oversink_guard_pitch_rate_deg_s", 0.0)
        ),
        intercept_geometric_vs_governor_enabled=bool(
            raw.get("intercept_geometric_vs_governor_enabled", False)
        ),
        intercept_geometric_vs_governor_max_descent_mps=float(
            raw.get("intercept_geometric_vs_governor_max_descent_mps", math.inf)
        ),
        intercept_geometric_vs_governor_descent_rate_mps2=float(
            raw.get("intercept_geometric_vs_governor_descent_rate_mps2", 0.0)
        ),
        intercept_geometric_vs_governor_oversink_error_scale_mps=float(
            raw.get("intercept_geometric_vs_governor_oversink_error_scale_mps", 0.0)
        ),
        intercept_geometric_vs_governor_hold_approach_until_vs_stable=bool(
            raw.get("intercept_geometric_vs_governor_hold_approach_until_vs_stable", False)
        ),
        intercept_geometric_vs_governor_approach_vs_margin_mps=float(
            raw.get("intercept_geometric_vs_governor_approach_vs_margin_mps", 0.0)
        ),
        intercept_geometric_high_path_error_limit_m=float(
            raw.get("intercept_geometric_high_path_error_limit_m", math.inf)
        ),
        system_id_pitch_pulse_enabled=bool(raw.get("system_id_pitch_pulse_enabled", False)),
        system_id_pitch_pulse_amplitude_deg=float(
            raw.get("system_id_pitch_pulse_amplitude_deg", 0.0)
        ),
        system_id_pitch_pulse_duration_s=float(
            raw.get("system_id_pitch_pulse_duration_s", 0.0)
        ),
        system_id_pitch_pulse_required_stable_s=float(
            raw.get("system_id_pitch_pulse_required_stable_s", 0.0)
        ),
        system_id_pitch_pulse_max_abs_vs_mps=float(
            raw.get("system_id_pitch_pulse_max_abs_vs_mps", 0.0)
        ),
        system_id_pitch_pulse_min_ias_mps=float(
            raw.get("system_id_pitch_pulse_min_ias_mps", 0.0)
        ),
        system_id_pitch_pulse_max_ias_mps=float(
            raw.get("system_id_pitch_pulse_max_ias_mps", math.inf)
        ),
        system_id_pitch_pulse_min_distance_m=float(
            raw.get("system_id_pitch_pulse_min_distance_m", 0.0)
        ),
        system_id_pitch_pulse_stability_min_distance_m=float(
            raw.get(
                "system_id_pitch_pulse_stability_min_distance_m",
                raw.get("system_id_pitch_pulse_min_distance_m", 0.0),
            )
        ),
        system_id_pitch_pulse_stability_max_distance_m=float(
            raw.get(
                "system_id_pitch_pulse_stability_max_distance_m",
                raw.get("system_id_pitch_pulse_max_distance_m", math.inf),
            )
        ),
        system_id_pitch_pulse_stability_window_enabled=bool(
            raw.get("system_id_pitch_pulse_stability_window_enabled", False)
        ),
        system_id_pitch_pulse_completion_min_distance_m=float(
            raw.get(
                "system_id_pitch_pulse_completion_min_distance_m",
                raw.get("system_id_pitch_pulse_min_distance_m", 0.0),
            )
        ),
        system_id_pitch_pulse_max_distance_m=float(
            raw.get("system_id_pitch_pulse_max_distance_m", math.inf)
        ),
        system_id_pitch_pulse_max_abs_glideslope_dots=float(
            raw.get("system_id_pitch_pulse_max_abs_glideslope_dots", math.inf)
        ),
        system_id_pitch_pulse_allow_approach=bool(
            raw.get("system_id_pitch_pulse_allow_approach", False)
        ),
        system_id_pitch_pulse_allow_intercept_altitude_hold=bool(
            raw.get("system_id_pitch_pulse_allow_intercept_altitude_hold", False)
        ),
        system_id_pitch_pulse_allow_intercept_attitude_hold=bool(
            raw.get("system_id_pitch_pulse_allow_intercept_attitude_hold", False)
        ),
        system_id_pitch_pulse_hold_base_demand_enabled=bool(
            raw.get("system_id_pitch_pulse_hold_base_demand_enabled", False)
        ),
        system_id_pitch_pulse_hold_pre_s=float(raw.get("system_id_pitch_pulse_hold_pre_s", 0.0)),
        system_id_pitch_pulse_hold_post_s=float(raw.get("system_id_pitch_pulse_hold_post_s", 0.0)),
        system_id_pitch_pulse_max_abs_geometric_error_m=float(
            raw.get("system_id_pitch_pulse_max_abs_geometric_error_m", math.inf)
        ),
        system_id_pitch_pulse_max_abs_geometric_error_rate_mps=float(
            raw.get("system_id_pitch_pulse_max_abs_geometric_error_rate_mps", math.inf)
        ),
        system_id_pitch_pulse_max_abs_base_command_tracking_error_deg=float(
            raw.get(
                "system_id_pitch_pulse_max_abs_base_command_tracking_error_deg",
                math.inf,
            )
        ),
        system_id_pitch_pulse_require_quasi_stationary=bool(
            raw.get("system_id_pitch_pulse_require_quasi_stationary", False)
        ),
        system_id_pitch_pulse_stationary_use_measured_vs=bool(
            raw.get("system_id_pitch_pulse_stationary_use_measured_vs", False)
        ),
        system_id_pitch_pulse_max_abs_target_vs_error_mps=float(
            raw.get("system_id_pitch_pulse_max_abs_target_vs_error_mps", math.inf)
        ),
        system_id_pitch_pulse_max_abs_vs_accel_mps2=float(
            raw.get("system_id_pitch_pulse_max_abs_vs_accel_mps2", math.inf)
        ),
        system_id_pitch_pulse_max_abs_pitch_rate_deg_s=float(
            raw.get("system_id_pitch_pulse_max_abs_pitch_rate_deg_s", math.inf)
        ),
        system_id_direct_yoke_pulse_enabled=bool(
            raw.get("system_id_direct_yoke_pulse_enabled", False)
        ),
        system_id_direct_yoke_pulse_amplitude_ratio=float(
            raw.get("system_id_direct_yoke_pulse_amplitude_ratio", 0.0)
        ),
        system_id_direct_yoke_pulse_max_abs_ratio=float(
            raw.get("system_id_direct_yoke_pulse_max_abs_ratio", 0.05)
        ),
        system_id_direct_yoke_zero_control_enabled=bool(
            raw.get("system_id_direct_yoke_zero_control_enabled", False)
        ),
        system_id_pitch_zero_control_enabled=bool(
            raw.get("system_id_pitch_zero_control_enabled", False)
        ),
        system_id_energy_hold_enabled=bool(raw.get("system_id_energy_hold_enabled", False)),
        system_id_energy_hold_throttle_norm=float(
            raw.get("system_id_energy_hold_throttle_norm", math.nan)
        ),
        system_id_energy_hold_include_pulse_hold_window=bool(
            raw.get("system_id_energy_hold_include_pulse_hold_window", False)
        ),
        system_id_energy_hold_allow_altitude_priority_match=bool(
            raw.get("system_id_energy_hold_allow_altitude_priority_match", False)
        ),
        system_id_energy_hold_allow_ils_centered_geometry_conflict=bool(
            raw.get("system_id_energy_hold_allow_ils_centered_geometry_conflict", False)
        ),
        system_id_energy_hold_max_abs_geometric_conflict_m=float(
            raw.get("system_id_energy_hold_max_abs_geometric_conflict_m", 0.0)
        ),
        intercept_glideslope_arm_dots=float(raw.get("intercept_glideslope_arm_dots", 0.7)),
        intercept_localizer_arm_dots=float(raw.get("intercept_localizer_arm_dots", 0.7)),
        intercept_heading_arm_deg=float(raw.get("intercept_heading_arm_deg", 8.0)),
        intercept_lateral_arm_m=float(raw.get("intercept_lateral_arm_m", math.inf)),
        intercept_target_heading_arm_deg=float(
            raw.get("intercept_target_heading_arm_deg", math.inf)
        ),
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
        flare_min_pitch_command_deg=float(raw.get("flare_min_pitch_command_deg", -math.inf)),
        flare_pitch_recovery_rate_deg_s=float(raw.get("flare_pitch_recovery_rate_deg_s", 0.0)),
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
        startup_command_stabilize_sink_pitch_floor_max_attitude_deg=float(
            raw.get("startup_command_stabilize_sink_pitch_floor_max_attitude_deg", math.inf)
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

@dataclass(slots=True)
class EngineAsymmetryCompensationObserver:
    """Infer a persistent weak-engine scale from commanded and actual thrust.

    The simulator applies the injected fault after the bridge receives the
    throttle command.  Comparing each engine's thrust with its *own previous*
    command therefore distinguishes an engine fault from a temporary common
    throttle change.  The observer deliberately requires repeated evidence and
    latches its estimate, so the compensation loop cannot chase spool lag.
    """

    weak_engine: str | None = None
    command_scale: float | None = None
    observations: int = 0
    healthy_observations: int = 0

    def reset(self) -> None:
        self.weak_engine = None
        self.command_scale = None
        self.observations = 0
        self.healthy_observations = 0

    def update(
        self,
        *,
        left_thrust_norm: float,
        right_thrust_norm: float,
        previous_left_command_norm: float | None,
        previous_right_command_norm: float | None,
    ) -> tuple[str | None, float | None, bool, str]:
        """Return the observed weak side after three bounded measurements."""
        values = (
            left_thrust_norm,
            right_thrust_norm,
            previous_left_command_norm,
            previous_right_command_norm,
        )
        if not all(value is not None and math.isfinite(value) for value in values):
            return self._current("auto_waiting_for_feedback")
        assert previous_left_command_norm is not None
        assert previous_right_command_norm is not None
        if previous_left_command_norm < 0.20 or previous_right_command_norm < 0.20:
            return self._current("auto_low_command")

        left_effectiveness = left_thrust_norm / previous_left_command_norm
        right_effectiveness = right_thrust_norm / previous_right_command_norm
        if not (0.35 <= left_effectiveness <= 1.30 and 0.35 <= right_effectiveness <= 1.30):
            return self._current("auto_unreliable_feedback")

        stronger = max(left_effectiveness, right_effectiveness)
        weaker = min(left_effectiveness, right_effectiveness)
        ratio = weaker / stronger if stronger > 0.0 else math.nan
        if not math.isfinite(ratio):
            return self._current("auto_unreliable_feedback")

        # A three-percent band absorbs normal spool and DataRef jitter.  A
        # persistent fault below it is then identified over three samples.
        if ratio >= 0.97:
            self.healthy_observations += 1
            if self.healthy_observations >= 3:
                self.reset()
                return None, None, False, "auto_healthy"
            return self._current("auto_healthy_pending")

        self.healthy_observations = 0
        candidate_engine = "left" if left_effectiveness < right_effectiveness else "right"
        candidate_scale = clamp(ratio, 0.50, 1.0)
        if self.weak_engine == candidate_engine and self.command_scale is not None:
            self.command_scale = 0.65 * self.command_scale + 0.35 * candidate_scale
            self.observations += 1
        else:
            self.weak_engine = candidate_engine
            self.command_scale = candidate_scale
            self.observations = 1

        if self.observations < 3:
            return self.weak_engine, self.command_scale, False, "auto_candidate"
        return self.weak_engine, self.command_scale, True, "auto_identified"

    def _current(self, reason: str) -> tuple[str | None, float | None, bool, str]:
        active = (
            self.weak_engine in {"left", "right"}
            and self.command_scale is not None
            and self.observations >= 3
        )
        return self.weak_engine, self.command_scale, active, reason


def engine_asymmetry_fault_status_estimate(
    fault_flags: int,
    engine_left_status: int,
    engine_right_status: int,
    config: ControllerConfig,
) -> tuple[str | None, float | None, bool, str]:
    """Resolve a known engine-asymmetry side from the bridge status fields.

    The V3 packet already contains per-engine health states: normal=1,
    degraded=2, failed=3.  The bridge marks only the reduced engine as
    degraded for an asymmetry.  Magnitude remains the profile's bounded,
    severity-specific allocation scale; neither PID coefficients nor scenario
    metadata are used to select a side.
    """
    if not bool(fault_flags & FAULT_BITS["engine_asymmetry"]):
        return None, None, False, "auto_fault_inactive"
    scale = config.engine_asymmetry_weak_engine_command_scale
    if not math.isfinite(scale) or not 0.5 <= scale < 0.999999:
        return None, None, False, "auto_invalid_profile_scale"
    left_degraded = engine_left_status in {2, 3}
    right_degraded = engine_right_status in {2, 3}
    if left_degraded and not right_degraded:
        return "left", scale, True, "auto_fault_status_left"
    if right_degraded and not left_degraded:
        return "right", scale, True, "auto_fault_status_right"
    return None, None, False, "auto_fault_status_ambiguous"


def engine_asymmetry_throttle_pair(
    throttle_norm: float,
    config: ControllerConfig,
    *,
    active: bool,
    observed_weak_engine: str | None = None,
    observed_command_scale: float | None = None,
) -> tuple[float, float, bool, str]:
    """Return a bounded pre-fault throttle pair for a known or observed weak engine.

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
    configured_weak_engine = config.engine_asymmetry_weak_engine.strip().lower()
    if configured_weak_engine == "auto":
        weak_engine = observed_weak_engine
        scale = observed_command_scale
        if weak_engine is None or scale is None:
            return common, common, False, "auto_unidentified"
    else:
        weak_engine = configured_weak_engine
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
        self._approach_vs_lead_previous_vertical_speed_mps: float | None = None
        self._approach_vs_feedback_filtered_mps: float | None = None
        self._approach_vs_integral_error_m = 0.0
        self._approach_governed_target_vs_mps: float | None = None
        self._filtered_glideslope_error_dots: float | None = None
        self._intercept_geometric_governed_vs_mps: float | None = None
        self._previous_vertical_speed_mps: float | None = None
        self._filtered_vertical_accel_mps2 = math.nan
        self._system_id_pitch_pulse_stable_elapsed_s = 0.0
        self._system_id_pitch_pulse_elapsed_s = 0.0
        self._system_id_pitch_pulse_completed = False
        self._system_id_pitch_pulse_base_command_deg: float | None = None
        self._system_id_pitch_pulse_stage = "idle"
        self._system_id_pitch_pulse_hold_pre_elapsed_s = 0.0
        self._system_id_pitch_pulse_hold_post_elapsed_s = 0.0
        self._system_id_pitch_pulse_hold_window_active = False
        self._system_id_pitch_pulse_base_tracking_error_deg = math.nan
        self._system_id_pitch_pulse_target_vs_mps = math.nan
        self._system_id_pitch_pulse_target_vs_error_mps = math.nan
        self._system_id_pitch_pulse_guidance_vs_error_mps = math.nan
        self._system_id_pitch_pulse_vertical_accel_mps2 = math.nan
        self._system_id_pitch_pulse_last_vertical_speed_mps: float | None = None
        self._system_id_pitch_pulse_geometric_error_rate_mps = math.nan
        self._system_id_pitch_pulse_last_geometric_error_m: float | None = None
        self._system_id_direct_yoke_base_ratio: float | None = None
        self._intercept_high_path_recovery_latched = False
        self._approach_high_path_recovery_entry_distance_m: float | None = None
        self._intercept_capture_auto_offset_m: float | None = None
        self._intercept_capture_auto_start_distance_m: float | None = None
        self._intercept_approach_vertical_blend_armed = False
        self._approach_vertical_handoff_started_sim_time_s: float | None = None
        self._approach_vertical_handoff_start_pitch_cmd_deg: float | None = None
        self._large_offset_latched = False
        self._large_offset_initial_sign = 0.0
        self._final_axis_centerline_latched = False
        self._final_axis_centerline_latch_reason = "off"
        self._last_lateral_deviation_m: float | None = None
        self._last_lateral_abs_m: float | None = None
        self._last_lateral_time_s: float | None = None
        self._last_distance_to_threshold_m: float | None = None
        self._filtered_crosswind_mps: float | None = None
        self._last_lateral_target_heading_deg: float | None = None
        self._last_lateral_target_heading_error_deg: float | None = None
        self._engine_asymmetry_observer = EngineAsymmetryCompensationObserver()
        self._last_throttle_left_norm: float | None = None
        self._last_throttle_right_norm: float | None = None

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
        self._approach_vs_lead_previous_vertical_speed_mps = None
        self._approach_vs_feedback_filtered_mps = None
        self._approach_vs_integral_error_m = 0.0
        self._approach_governed_target_vs_mps = None
        self._filtered_glideslope_error_dots = None
        self._intercept_geometric_governed_vs_mps = None
        self._previous_vertical_speed_mps = None
        self._filtered_vertical_accel_mps2 = math.nan
        self._system_id_pitch_pulse_stable_elapsed_s = 0.0
        self._system_id_pitch_pulse_elapsed_s = 0.0
        self._system_id_pitch_pulse_completed = False
        self._system_id_pitch_pulse_base_command_deg = None
        self._system_id_pitch_pulse_stage = "idle"
        self._system_id_pitch_pulse_hold_pre_elapsed_s = 0.0
        self._system_id_pitch_pulse_hold_post_elapsed_s = 0.0
        self._system_id_pitch_pulse_hold_window_active = False
        self._system_id_pitch_pulse_base_tracking_error_deg = math.nan
        self._system_id_pitch_pulse_target_vs_mps = math.nan
        self._system_id_pitch_pulse_target_vs_error_mps = math.nan
        self._system_id_pitch_pulse_guidance_vs_error_mps = math.nan
        self._system_id_pitch_pulse_vertical_accel_mps2 = math.nan
        self._system_id_pitch_pulse_last_vertical_speed_mps = None
        self._system_id_pitch_pulse_geometric_error_rate_mps = math.nan
        self._system_id_pitch_pulse_last_geometric_error_m = None
        self._system_id_direct_yoke_base_ratio = None
        self._intercept_high_path_recovery_latched = False
        self._approach_high_path_recovery_entry_distance_m = None
        self._intercept_capture_auto_offset_m = None
        self._intercept_capture_auto_start_distance_m = None
        self._intercept_approach_vertical_blend_armed = False
        self._approach_vertical_handoff_started_sim_time_s = None
        self._approach_vertical_handoff_start_pitch_cmd_deg = None
        self._large_offset_latched = False
        self._large_offset_initial_sign = 0.0
        self._final_axis_centerline_latched = False
        self._final_axis_centerline_latch_reason = "teleport_reset"
        self._last_lateral_deviation_m = None
        self._last_lateral_abs_m = None
        self._last_lateral_time_s = None
        self._filtered_crosswind_mps = None
        self._last_lateral_target_heading_deg = None
        self._last_lateral_target_heading_error_deg = None
        self._engine_asymmetry_observer.reset()
        self._last_throttle_left_norm = None
        self._last_throttle_right_norm = None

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

    def _filtered_glideslope_error(
        self, raw_error_dots: float, dt_s: float | None
    ) -> tuple[float, bool]:
        """Return a causal filtered ILS error without changing the frozen path."""
        enabled = (
            self.config.glideslope_error_filter_enabled
            and math.isfinite(self.config.glideslope_error_filter_tau_s)
            and self.config.glideslope_error_filter_tau_s > 0.0
            and dt_s is not None
            and math.isfinite(dt_s)
            and dt_s > 0.0
        )
        if not enabled:
            return raw_error_dots, False
        if self._filtered_glideslope_error_dots is None:
            self._filtered_glideslope_error_dots = raw_error_dots
            return raw_error_dots, True
        alpha = 1.0 - math.exp(-dt_s / self.config.glideslope_error_filter_tau_s)
        self._filtered_glideslope_error_dots += alpha * (
            raw_error_dots - self._filtered_glideslope_error_dots
        )
        return self._filtered_glideslope_error_dots, True

    def _glideslope_vs_error_correction_mps(
        self, state: SimulatorState, dt_s: float | None = None
    ) -> tuple[float, float, float, float, bool]:
        raw_error_dots = state.glideslope_deviation_dots
        if not math.isfinite(raw_error_dots):
            self._filtered_glideslope_error_dots = None
            return math.nan, math.nan, math.nan, math.nan, False

        filtered_error_dots, filter_active = self._filtered_glideslope_error(raw_error_dots, dt_s)
        signed_error_dots = self.config.glideslope_vertical_sign * filtered_error_dots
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
        return correction_mps, active_gain, shaped_error_dots, filtered_error_dots, filter_active

    def _scheduled_geometric_profile_ils_blend(
        self, distance_to_threshold_m: float
    ) -> tuple[float, bool, float]:
        """Ramp the ILS weight only inside an explicit final-approach window."""
        base_blend = clamp(self.config.geometric_profile_ils_blend, 0.0, 1.0)
        final_blend = self.config.geometric_profile_ils_final_blend
        start_distance_m = self.config.geometric_profile_ils_final_blend_start_distance_m
        full_distance_m = self.config.geometric_profile_ils_final_blend_full_distance_m
        if (
            not math.isfinite(final_blend)
            or not math.isfinite(distance_to_threshold_m)
            or not math.isfinite(start_distance_m)
            or not math.isfinite(full_distance_m)
            or start_distance_m <= full_distance_m
            or full_distance_m < 0.0
            or distance_to_threshold_m >= start_distance_m
        ):
            return base_blend, False, 0.0

        if distance_to_threshold_m <= full_distance_m:
            return clamp(final_blend, 0.0, 1.0), True, 1.0

        progress = clamp(
            (start_distance_m - distance_to_threshold_m)
            / (start_distance_m - full_distance_m),
            0.0,
            1.0,
        )
        smooth_progress = progress * progress * (3.0 - 2.0 * progress)
        scheduled_blend = base_blend + smooth_progress * (
            clamp(final_blend, 0.0, 1.0) - base_blend
        )
        return scheduled_blend, smooth_progress > 0.0, smooth_progress

    def _effective_geometric_profile_ils_blend(
        self,
        geometric_profile_ready: bool,
        geometric_altitude_error_m: float,
        distance_to_threshold_m: float = math.inf,
    ) -> tuple[float, bool, float]:
        """Return the ILS weight after an optional smooth low-path guard.

        Positive geometric altitude error means the aircraft is below the
        geometric path.  The guard deliberately preserves the ILS receiver;
        it only reduces its authority when its sink request disagrees with a
        known geometric reference.  With the guard disabled, this is an exact
        compatibility wrapper around ``geometric_profile_ils_blend`` when the
        optional final ILS-weight schedule is disabled.
        """
        configured_blend, _schedule_active, _schedule_progress = (
            self._scheduled_geometric_profile_ils_blend(distance_to_threshold_m)
        )
        if (
            not geometric_profile_ready
            or not self.config.low_path_geometry_blend_guard_enabled
            or not math.isfinite(geometric_altitude_error_m)
        ):
            return configured_blend, False, 0.0

        start_error_m = self.config.low_path_geometry_blend_guard_start_error_m
        full_error_m = self.config.low_path_geometry_blend_guard_full_error_m
        if not math.isfinite(start_error_m) or not math.isfinite(full_error_m):
            return configured_blend, False, 0.0
        if geometric_altitude_error_m <= start_error_m:
            return configured_blend, False, 0.0

        if full_error_m <= start_error_m:
            progress = 1.0
        else:
            progress = clamp(
                (geometric_altitude_error_m - start_error_m) / (full_error_m - start_error_m),
                0.0,
                1.0,
            )
        smooth_progress = progress * progress * (3.0 - 2.0 * progress)
        minimum_ils_blend = clamp(self.config.low_path_geometry_blend_guard_min_ils_blend, 0.0, 1.0)
        effective_blend = configured_blend + smooth_progress * (minimum_ils_blend - configured_blend)
        return effective_blend, smooth_progress > 0.0, smooth_progress

    def _effective_high_path_geometry_ils_blend(
        self,
        configured_blend: float,
        geometric_profile_ready: bool,
        geometric_altitude_error_m: float,
        ils_target_vs_mps: float,
        geometric_target_vs_mps: float,
    ) -> tuple[float, bool, float]:
        """Preserve geometric capture authority during a high-path conflict.

        A negative geometric error means the aircraft is above its geometric
        path.  This guard applies only while the ILS asks for *less* descent
        than geometry, which is the upstream conflict observed before final
        capture.  Once ILS asks for more descent, including the final capture
        region, it remains fully authoritative.
        """
        if (
            not geometric_profile_ready
            or not self.config.high_path_geometry_blend_guard_enabled
            or not math.isfinite(geometric_altitude_error_m)
            or not math.isfinite(ils_target_vs_mps)
            or not math.isfinite(geometric_target_vs_mps)
            or ils_target_vs_mps <= geometric_target_vs_mps
        ):
            return configured_blend, False, 0.0

        start_error_m = self.config.high_path_geometry_blend_guard_start_error_m
        full_error_m = self.config.high_path_geometry_blend_guard_full_error_m
        if not math.isfinite(start_error_m) or not math.isfinite(full_error_m):
            return configured_blend, False, 0.0

        above_path_error_m = -geometric_altitude_error_m
        if above_path_error_m <= start_error_m:
            return configured_blend, False, 0.0
        if full_error_m <= start_error_m:
            progress = 1.0
        else:
            progress = clamp(
                (above_path_error_m - start_error_m) / (full_error_m - start_error_m),
                0.0,
                1.0,
            )
        smooth_progress = progress * progress * (3.0 - 2.0 * progress)
        minimum_ils_blend = clamp(
            self.config.high_path_geometry_blend_guard_min_ils_blend, 0.0, 1.0
        )
        effective_blend = configured_blend + smooth_progress * (minimum_ils_blend - configured_blend)
        return effective_blend, smooth_progress > 0.0, smooth_progress

    def _effective_glideslope_vs_gain(
        self,
        state: SimulatorState,
        geometric_altitude_error_m: float = math.nan,
        target_vs_mps: float = math.nan,
    ) -> float:
        """Apply optional high-rate and tracking-error gain schedules to outer VS feedback."""
        nominal_gain = self.config.glideslope_vs_gain
        below_path_gate_m = self.config.glideslope_vs_gain_high_rate_disable_below_profile_error_m
        above_path_gate_m = self.config.glideslope_vs_gain_high_rate_disable_above_profile_error_m
        if (
            math.isfinite(geometric_altitude_error_m)
            and (
                (
                    math.isfinite(below_path_gate_m)
                    and geometric_altitude_error_m >= below_path_gate_m
                )
                or (
                    math.isfinite(above_path_gate_m)
                    and geometric_altitude_error_m <= above_path_gate_m
                )
            )
        ):
            high_rate_gain = nominal_gain
        else:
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
                high_rate_gain = nominal_gain
            else:
                progress = clamp(
                    (abs(state.vertical_speed_mps) - start_mps) / (full_mps - start_mps),
                    0.0,
                    1.0,
                )
                smooth_progress = progress * progress * (3.0 - 2.0 * progress)
                min_scale = clamp(self.config.glideslope_vs_gain_high_rate_min_scale, 0.0, 1.0)
                high_rate_gain = nominal_gain * (1.0 - smooth_progress * (1.0 - min_scale))

        error_scale, _, _ = self._glideslope_vs_error_gain_scale(state, target_vs_mps)
        return high_rate_gain * error_scale

    def _glideslope_vs_error_gain_scale(
        self,
        state: SimulatorState,
        target_vs_mps: float,
    ) -> tuple[float, float, bool]:
        """Return the bounded outer-loop scale and its observable trigger state."""
        error_start_mps = self.config.glideslope_vs_gain_error_start_mps
        error_full_mps = self.config.glideslope_vs_gain_error_full_mps
        if (
            not math.isfinite(target_vs_mps)
            or not math.isfinite(state.vertical_speed_mps)
            or not math.isfinite(error_start_mps)
            or not math.isfinite(error_full_mps)
            or error_start_mps < 0.0
            or error_full_mps <= error_start_mps
        ):
            return 1.0, math.nan, False

        error_mps = abs(target_vs_mps - state.vertical_speed_mps)
        if error_mps <= error_start_mps:
            return 1.0, error_mps, False
        progress = clamp(
            (error_mps - error_start_mps) / (error_full_mps - error_start_mps),
            0.0,
            1.0,
        )
        smooth_progress = progress * progress * (3.0 - 2.0 * progress)
        error_min_scale = clamp(self.config.glideslope_vs_gain_error_min_scale, 0.0, 1.0)
        return 1.0 - smooth_progress * (1.0 - error_min_scale), error_mps, True

    def _vertical_accel_damping(
        self, state: SimulatorState, dt_s: float
    ) -> tuple[float, float, float]:
        """Return a bounded pitch correction opposing vertical-speed changes.

        This is deliberately separate from pitch-rate damping: a stabilizer or
        pitch-effectiveness fault can create a delayed vertical response even
        while the angular rate itself is small.  A zero gain is an exact
        compatibility mode for frozen baseline profiles.
        """
        raw_vertical_accel_mps2 = math.nan
        filtered_vertical_accel_mps2 = math.nan
        if math.isfinite(state.vertical_speed_mps):
            previous_vs_mps = self._previous_vertical_speed_mps
            if (
                previous_vs_mps is not None
                and math.isfinite(previous_vs_mps)
                and math.isfinite(dt_s)
                and dt_s > 1e-3
            ):
                raw_vertical_accel_mps2 = clamp(
                    (state.vertical_speed_mps - previous_vs_mps) / dt_s,
                    -20.0,
                    20.0,
                )
                tau_s = max(0.0, self.config.vertical_accel_damping_filter_tau_s)
                alpha = 1.0 if tau_s <= 0.0 else clamp(dt_s / (tau_s + dt_s), 0.0, 1.0)
                if math.isfinite(self._filtered_vertical_accel_mps2):
                    filtered_vertical_accel_mps2 = self._filtered_vertical_accel_mps2 + alpha * (
                        raw_vertical_accel_mps2 - self._filtered_vertical_accel_mps2
                    )
                else:
                    filtered_vertical_accel_mps2 = raw_vertical_accel_mps2
            self._previous_vertical_speed_mps = state.vertical_speed_mps
        else:
            self._previous_vertical_speed_mps = None

        self._filtered_vertical_accel_mps2 = filtered_vertical_accel_mps2
        gain = self.config.vertical_accel_damping_gain_deg_per_mps2
        if (
            not math.isfinite(filtered_vertical_accel_mps2)
            or not math.isfinite(gain)
            or gain == 0.0
        ):
            return 0.0, raw_vertical_accel_mps2, filtered_vertical_accel_mps2

        damping_deg = -gain * filtered_vertical_accel_mps2
        max_abs_deg = max(0.0, self.config.vertical_accel_damping_max_abs_deg)
        if math.isfinite(max_abs_deg):
            damping_deg = clamp(damping_deg, -max_abs_deg, max_abs_deg)
        return damping_deg, raw_vertical_accel_mps2, filtered_vertical_accel_mps2

    def _approach_vs_lead_prediction(
        self, state: SimulatorState, dt_s: float
    ) -> tuple[float, float, float]:
        """Predict bounded continuing sink for the final vertical-speed loop.

        Pitch has a measured delay before it changes vertical speed in the
        simulator. During an accelerating descent, using only the current VS
        leaves the feedback loop nose-down after the aircraft has already
        accumulated additional sink. The prediction is one-sided: it can only
        reduce a continuing sink request and remains a no-op unless explicitly
        enabled in a diagnostic profile.
        """
        current_vs_mps = state.vertical_speed_mps
        previous_vs_mps = self._approach_vs_lead_previous_vertical_speed_mps
        raw_vertical_accel_mps2 = math.nan
        correction_mps = 0.0
        predicted_vs_mps = current_vs_mps
        if (
            self.config.approach_vs_lead_enabled
            and math.isfinite(current_vs_mps)
            and previous_vs_mps is not None
            and math.isfinite(previous_vs_mps)
            and math.isfinite(dt_s)
            and dt_s > 1e-3
        ):
            raw_vertical_accel_mps2 = clamp(
                (current_vs_mps - previous_vs_mps) / dt_s,
                -10.0,
                10.0,
            )
            correction_mps = clamp(
                max(0.0, -raw_vertical_accel_mps2)
                * max(0.0, self.config.approach_vs_lead_time_s),
                0.0,
                max(0.0, self.config.approach_vs_lead_max_correction_mps),
            )
            predicted_vs_mps = current_vs_mps - correction_mps
        self._approach_vs_lead_previous_vertical_speed_mps = (
            current_vs_mps if math.isfinite(current_vs_mps) else None
        )
        return predicted_vs_mps, raw_vertical_accel_mps2, correction_mps

    def _approach_vs_feedback_measurement(
        self,
        predicted_vs_mps: float,
        target_vs_mps: float,
        dt_s: float,
    ) -> tuple[float, float, bool, float]:
        """Condition final VS feedback without delaying an oversink arrest.

        The ordinary outer loop reacts to raw vertical speed.  A slow aircraft
        response can make that loop alternately demand nose-up and nose-down
        before the previous demand has affected the flight path.  This opt-in
        layer supplies a causal filtered measurement for ordinary recovery,
        but always exposes a measured sink beyond the configured safety margin
        immediately. A positive blend width transitions continuously to that
        raw measurement as excess sink increases. Frozen profiles leave it
        disabled and therefore retain their exact command surface.
        """
        config = self.config
        enabled = (
            config.approach_vs_feedback_filter_enabled
            and math.isfinite(predicted_vs_mps)
            and math.isfinite(target_vs_mps)
            and math.isfinite(dt_s)
            and dt_s > 1e-3
            and math.isfinite(config.approach_vs_feedback_filter_tau_s)
            and config.approach_vs_feedback_filter_tau_s > 0.0
        )
        if not enabled:
            self._approach_vs_feedback_filtered_mps = None
            return predicted_vs_mps, predicted_vs_mps, False, 1.0

        previous = self._approach_vs_feedback_filtered_mps
        if previous is None or not math.isfinite(previous):
            filtered_vs_mps = predicted_vs_mps
        else:
            alpha = clamp(
                dt_s / (config.approach_vs_feedback_filter_tau_s + dt_s),
                0.0,
                1.0,
            )
            filtered_vs_mps = previous + alpha * (predicted_vs_mps - previous)
        self._approach_vs_feedback_filtered_mps = filtered_vs_mps

        oversink_margin_mps = max(
            0.0,
            config.approach_vs_feedback_filter_oversink_margin_mps,
        )
        oversink_excess_mps = max(
            0.0,
            target_vs_mps - predicted_vs_mps - oversink_margin_mps,
        )
        blend_width_mps = max(
            0.0,
            config.approach_vs_feedback_filter_oversink_blend_width_mps,
        )
        if blend_width_mps <= 0.0:
            raw_weight = 1.0 if oversink_excess_mps > 0.0 else 0.0
        else:
            raw_weight = clamp(oversink_excess_mps / blend_width_mps, 0.0, 1.0)
        oversink_bypass_active = raw_weight > 0.0
        feedback_vs_mps = filtered_vs_mps + raw_weight * (
            predicted_vs_mps - filtered_vs_mps
        )
        return feedback_vs_mps, filtered_vs_mps, oversink_bypass_active, raw_weight

    def _approach_vs_integral_correction(
        self,
        state: SimulatorState,
        target_vs_mps: float,
        dt_s: float,
    ) -> tuple[float, float, bool]:
        """Integrate only a bounded final-approach VS tracking residual.

        The normal vertical loop is deliberately P+D so it remains responsive
        to a changing glideslope request. A sustained bias can nevertheless
        leave a stable non-zero VS error (for example after a crosswind
        capture). This opt-in term is limited in state and output, only runs
        in a configured distance window, and is reset as soon as its input is
        not trustworthy. Frozen profiles leave it disabled.
        """
        config = self.config
        start_distance_m = config.approach_vs_integral_start_distance_m
        stop_distance_m = config.approach_vs_integral_stop_distance_m
        enabled = (
            config.approach_vs_integral_enabled
            and self.phase == "APPROACH"
            and math.isfinite(start_distance_m)
            and math.isfinite(stop_distance_m)
            and start_distance_m > stop_distance_m >= 0.0
            and math.isfinite(state.distance_to_threshold_m)
            and stop_distance_m <= state.distance_to_threshold_m <= start_distance_m
            and math.isfinite(target_vs_mps)
            and math.isfinite(state.vertical_speed_mps)
            and math.isfinite(dt_s)
            and dt_s > 1e-3
            and math.isfinite(config.approach_vs_integral_gain_deg_per_m)
            and config.approach_vs_integral_gain_deg_per_m != 0.0
            and math.isfinite(config.approach_vs_integral_limit_m)
            and config.approach_vs_integral_limit_m > 0.0
            and math.isfinite(config.approach_vs_integral_max_abs_pitch_deg)
            and config.approach_vs_integral_max_abs_pitch_deg > 0.0
        )
        if not enabled:
            self._approach_vs_integral_error_m = 0.0
            return 0.0, 0.0, False

        tracking_error_mps = target_vs_mps - state.vertical_speed_mps
        deadband_mps = max(0.0, config.approach_vs_integral_deadband_mps)
        if abs(tracking_error_mps) <= deadband_mps:
            tracking_error_mps = 0.0
        limit_m = abs(config.approach_vs_integral_limit_m)
        self._approach_vs_integral_error_m = clamp(
            self._approach_vs_integral_error_m + tracking_error_mps * dt_s,
            -limit_m,
            limit_m,
        )
        correction_deg = clamp(
            config.approach_vs_integral_gain_deg_per_m * self._approach_vs_integral_error_m,
            -abs(config.approach_vs_integral_max_abs_pitch_deg),
            abs(config.approach_vs_integral_max_abs_pitch_deg),
        )
        return correction_deg, self._approach_vs_integral_error_m, True

    def _govern_approach_target_vs(self, requested_vs_mps: float, dt_s: float) -> tuple[float, bool]:
        """Slew-limit an opt-in final vertical-speed reference.

        The controller's final path has several bounded directors that may
        change the requested vertical speed together.  On a delayed aircraft
        response, an abrupt handoff can make the feedback loop chase its own
        previous sink.  The governor is deliberately profile-opt-in and only
        limits the *reference*, never the measured-state safety guards.
        """
        if (
            not self.config.approach_target_vs_governor_enabled
            or not math.isfinite(requested_vs_mps)
            or not math.isfinite(dt_s)
            or dt_s <= 1e-3
        ):
            self._approach_governed_target_vs_mps = None
            return requested_vs_mps, False

        max_rate_mps2 = self.config.approach_target_vs_rate_limit_mps2
        if not math.isfinite(max_rate_mps2) or max_rate_mps2 <= 0.0:
            self._approach_governed_target_vs_mps = requested_vs_mps
            return requested_vs_mps, False

        previous_vs_mps = self._approach_governed_target_vs_mps
        if previous_vs_mps is None or not math.isfinite(previous_vs_mps):
            self._approach_governed_target_vs_mps = requested_vs_mps
            return requested_vs_mps, False

        max_delta_mps = max_rate_mps2 * dt_s
        governed_vs_mps = clamp(
            requested_vs_mps,
            previous_vs_mps - max_delta_mps,
            previous_vs_mps + max_delta_mps,
        )
        self._approach_governed_target_vs_mps = governed_vs_mps
        return governed_vs_mps, not math.isclose(governed_vs_mps, requested_vs_mps, abs_tol=1e-9)

    def _effective_geometric_profile_bias_m(self, distance_m: float) -> tuple[float, float]:
        """Return total reference bias and final-correction progress.

        The optional final correction is zero upstream of its start distance
        and reaches full value at its lower distance bound. Invalid windows
        are a no-op, preserving legacy behaviour by default.
        """
        base_bias_m = self.config.geometric_profile_altitude_bias_m
        final_bias_m = self.config.geometric_profile_final_altitude_bias_m
        start_distance_m = self.config.geometric_profile_final_bias_start_distance_m
        full_distance_m = self.config.geometric_profile_final_bias_full_distance_m
        if (
            not math.isfinite(distance_m)
            or not math.isfinite(final_bias_m)
            or abs(final_bias_m) <= 1e-9
            or not math.isfinite(start_distance_m)
            or not math.isfinite(full_distance_m)
            or start_distance_m <= full_distance_m
            or full_distance_m < 0.0
        ):
            return base_bias_m, 0.0
        if distance_m >= start_distance_m:
            return base_bias_m, 0.0
        if distance_m <= full_distance_m:
            return base_bias_m + final_bias_m, 1.0
        progress = clamp(
            (start_distance_m - distance_m) / (start_distance_m - full_distance_m),
            0.0,
            1.0,
        )
        smooth_progress = progress * progress * (3.0 - 2.0 * progress)
        return base_bias_m + final_bias_m * smooth_progress, smooth_progress

    def _geometric_profile(self, state: SimulatorState) -> tuple[bool, float, float, float, float]:
        if (
            not self.config.geometric_glideslope_enabled
            or not math.isfinite(state.distance_to_threshold_m)
            or state.distance_to_threshold_m > self.config.geometric_profile_start_distance_m
        ):
            return False, math.nan, math.nan, math.nan, math.nan
        distance_m = max(state.distance_to_threshold_m, 0.0)
        geometric_angle_deg = self.config.geometric_profile_glideslope_deg
        if not math.isfinite(geometric_angle_deg):
            geometric_angle_deg = self.config.glideslope_nominal_deg
        profile_bias_m, _ = self._effective_geometric_profile_bias_m(distance_m)
        reference_altitude_m = (
            self.config.runway_elevation_m
            + self.config.threshold_crossing_height_m
            + profile_bias_m
            + distance_m * math.tan(math.radians(geometric_angle_deg))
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
        minimum_descent_target_vs_mps: float = math.nan,
        vertical_accel_damping_deg: float = 0.0,
    ) -> tuple[bool, float, float, float]:
        """Blend the capture-line pitch law into the final vertical law before handoff.

        A high-path recovery may be actively demanding more descent than the
        final ILS law.  Preserve that bounded target through the blend; without
        it, the two vertical laws issue opposing speed demands during the last
        part of an otherwise smooth handoff.
        """
        blend_distance_m = self.config.intercept_approach_vertical_blend_distance_m
        release_distance_m = self.config.intercept_capture_release_distance_m
        if (
            blend_distance_m <= 0.0
            or not self._intercept_approach_vertical_blend_armed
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
        gs_error_correction_mps, _, _, _, _ = self._glideslope_vs_error_correction_mps(state)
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
        if math.isfinite(minimum_descent_target_vs_mps):
            target_vs_mps = min(target_vs_mps, minimum_descent_target_vs_mps)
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
            + vertical_accel_damping_deg
        )
        return True, weight, target_vs_mps, clamp(
            pitch_cmd_deg,
            -self.config.max_pitch_command_deg,
            self.config.max_pitch_command_deg,
        )

    def _apply_approach_vertical_handoff(
        self,
        pitch_cmd_deg: float,
        state: SimulatorState,
    ) -> tuple[float, bool, float, float]:
        """Smooth only the first bounded vertical command after GS capture.

        This differs from the optional pre-handoff capture-line blend: it
        retains the last applied pitch demand and ramps into the already
        selected APPROACH law. It is intentionally a short-lived, output-side
        reference governor; the approach PID and safety floors remain active.
        """
        duration_s = self.config.approach_vertical_handoff_duration_s
        started_s = self._approach_vertical_handoff_started_sim_time_s
        start_pitch_cmd_deg = self._approach_vertical_handoff_start_pitch_cmd_deg
        if (
            not self.config.approach_vertical_handoff_enabled
            or self.phase != "APPROACH"
            or duration_s <= 0.0
            or started_s is None
            or start_pitch_cmd_deg is None
            or not math.isfinite(state.sim_time_s)
            or not math.isfinite(pitch_cmd_deg)
        ):
            return pitch_cmd_deg, False, 0.0, math.nan
        elapsed_s = max(0.0, state.sim_time_s - started_s)
        progress = clamp(elapsed_s / duration_s, 0.0, 1.0)
        if progress >= 1.0:
            return pitch_cmd_deg, False, 1.0, elapsed_s
        # A smoothstep avoids injecting a new slope into the existing pitch
        # command rate limiter at either end of the transition.
        weight = progress * progress * (3.0 - 2.0 * progress)
        return (
            start_pitch_cmd_deg + weight * (pitch_cmd_deg - start_pitch_cmd_deg),
            True,
            weight,
            elapsed_s,
        )

    def _scheduled_speed_target_mps(
        self,
        state: SimulatorState,
    ) -> tuple[float, bool, float]:
        """Return the bounded final-speed reference without altering legacy profiles.

        The speed loop previously retained one intercept IAS all the way to
        threshold.  When a profile explicitly supplies a valid final target
        and distance window, this progressively removes that excess IAS
        demand during APPROACH.  The smoothstep prevents a new throttle step
        at either endpoint.  Invalid or absent settings are deliberately an
        exact fixed-target fallback.
        """
        base_target_mps = self.config.speed_target_mps
        final_target_mps = self.config.final_speed_target_mps
        start_distance_m = self.config.final_speed_schedule_start_distance_m
        full_distance_m = self.config.final_speed_schedule_full_distance_m
        distance_m = state.distance_to_threshold_m
        valid_window = (
            self.phase == "APPROACH"
            and math.isfinite(final_target_mps)
            and final_target_mps > 30.0
            and math.isfinite(start_distance_m)
            and math.isfinite(full_distance_m)
            and start_distance_m > full_distance_m >= 0.0
            and math.isfinite(distance_m)
        )
        if not valid_window:
            return base_target_mps, False, 0.0
        if distance_m >= start_distance_m:
            return base_target_mps, False, 0.0
        if distance_m <= full_distance_m:
            return final_target_mps, True, 1.0
        progress = clamp(
            (start_distance_m - distance_m) / (start_distance_m - full_distance_m),
            0.0,
            1.0,
        )
        weight = progress * progress * (3.0 - 2.0 * progress)
        return base_target_mps + weight * (final_target_mps - base_target_mps), True, progress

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

    def _crosswind_for_guidance(self, raw_crosswind_mps: float, dt_s: float) -> float:
        """Return the bounded wind estimate shared by crab and lateral guidance.

        A gust can change the measured crosswind faster than an A330 can yaw
        into the corresponding crab angle.  Filtering only one consumer would
        make the controller and its unstable-approach shield disagree, so both
        use this same opt-in first-order estimate.
        """
        if not math.isfinite(raw_crosswind_mps):
            self._filtered_crosswind_mps = None
            return raw_crosswind_mps

        tau_s = self.config.drift_compensation_crosswind_filter_tau_s
        if not math.isfinite(tau_s) or tau_s <= 0.0:
            self._filtered_crosswind_mps = raw_crosswind_mps
            return raw_crosswind_mps

        previous = self._filtered_crosswind_mps
        if previous is None or not math.isfinite(previous):
            filtered = raw_crosswind_mps
        else:
            alpha = clamp(dt_s / (tau_s + dt_s), 0.0, 1.0)
            filtered = previous + alpha * (raw_crosswind_mps - previous)
        self._filtered_crosswind_mps = filtered
        return filtered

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

        max_speed_deficit_mps = self.config.above_profile_energy_guard_max_speed_deficit_mps
        if (
            math.isfinite(max_speed_deficit_mps)
            and max_speed_deficit_mps >= 0.0
            and math.isfinite(self.config.speed_target_mps)
            and state.indicated_airspeed_mps
            < self.config.speed_target_mps - max_speed_deficit_mps
        ):
            return False, "speed_priority"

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

    def _system_id_energy_hold_may_waive_geometry_guard(
        self,
        state: SimulatorState,
        geometric_altitude_error_m: float,
        *,
        diagnostic_window_active: bool,
        energy_hold_requested: bool,
    ) -> bool:
        """Permit a bounded diagnostic energy hold through a known reference conflict.

        This does not relax the normal high-path protection.  It exists only
        for the short, explicitly configured system-identification input where
        a centred radio ILS and the geometric reference disagree by a bounded
        amount.  All flight profiles leave this disabled.
        """
        max_conflict_m = self.config.system_id_energy_hold_max_abs_geometric_conflict_m
        ils_limit_dots = self.config.system_id_pitch_pulse_max_abs_glideslope_dots
        return bool(
            self.config.system_id_energy_hold_allow_ils_centered_geometry_conflict
            and diagnostic_window_active
            and energy_hold_requested
            and self.phase == "APPROACH"
            and math.isfinite(max_conflict_m)
            and max_conflict_m > 0.0
            and math.isfinite(geometric_altitude_error_m)
            and abs(geometric_altitude_error_m) <= max_conflict_m
            # The explicit finite ILS envelope is what makes this a
            # radio-ILS-centred diagnostic rather than a generic bypass.
            and math.isfinite(ils_limit_dots)
            and ils_limit_dots >= 0.0
            and math.isfinite(state.glideslope_deviation_dots)
            and abs(state.glideslope_deviation_dots) <= ils_limit_dots
        )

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

    def _govern_intercept_geometric_target_vs(
        self,
        requested_vs_mps: float,
        dt_s: float,
    ) -> tuple[float, bool, bool]:
        """Bound a geometric INTERCEPT descent reference before PID feedback.

        The governor is deliberately independent of the pitch-command slew.
        It caps an unsafe descent request immediately and rate-limits only a
        further nose-down change; recovery toward a shallower target remains
        immediate.  Disabled profiles return the exact requested value.
        """
        if (
            not self.config.intercept_geometric_vs_governor_enabled
            or not math.isfinite(requested_vs_mps)
            or not math.isfinite(self.config.intercept_geometric_vs_governor_max_descent_mps)
            or self.config.intercept_geometric_vs_governor_max_descent_mps <= 0.0
        ):
            self._intercept_geometric_governed_vs_mps = None
            return requested_vs_mps, False, False

        capped_vs_mps = max(
            requested_vs_mps,
            -self.config.intercept_geometric_vs_governor_max_descent_mps,
        )
        governed_vs_mps = capped_vs_mps
        rate_limited = False
        previous_vs_mps = self._intercept_geometric_governed_vs_mps
        descent_rate_mps2 = max(
            0.0,
            self.config.intercept_geometric_vs_governor_descent_rate_mps2,
        )
        if (
            previous_vs_mps is not None
            and math.isfinite(previous_vs_mps)
            and descent_rate_mps2 > 0.0
            and dt_s > 0.0
            and capped_vs_mps < previous_vs_mps
        ):
            governed_vs_mps = max(capped_vs_mps, previous_vs_mps - descent_rate_mps2 * dt_s)
            rate_limited = governed_vs_mps > capped_vs_mps
        self._intercept_geometric_governed_vs_mps = governed_vs_mps
        return (
            governed_vs_mps,
            not math.isclose(governed_vs_mps, requested_vs_mps, abs_tol=1e-9),
            rate_limited,
        )

    def _govern_intercept_geometric_altitude_error(
        self,
        altitude_error_m: float,
        target_vs_mps: float,
        actual_vs_mps: float,
    ) -> tuple[float, float, float]:
        """Remove nose-down path-error authority while already oversinking.

        Above-path error is allowed to request descent only while the aircraft
        is inside the governed VS envelope. Below-path recovery is untouched.
        """
        oversink_mps = max(0.0, target_vs_mps - actual_vs_mps)
        scale_mps = max(
            0.0,
            self.config.intercept_geometric_vs_governor_oversink_error_scale_mps,
        )
        if (
            not self.config.intercept_geometric_vs_governor_enabled
            or not math.isfinite(altitude_error_m)
            or not math.isfinite(target_vs_mps)
            or not math.isfinite(actual_vs_mps)
            or altitude_error_m >= 0.0
            or scale_mps <= 0.0
        ):
            return altitude_error_m, 1.0, oversink_mps
        scale = clamp(1.0 - oversink_mps / scale_mps, 0.0, 1.0)
        return altitude_error_m * scale, scale, oversink_mps

    def _system_id_pitch_pulse(
        self,
        state: SimulatorState,
        dt_s: float,
        valid_weight_on_wheels: bool,
        base_pitch_cmd_deg: float | None = None,
        geometric_error_m_current: float | None = None,
        target_vs_mps_current: float | None = None,
    ) -> tuple[float, bool, str]:
        """Return a bounded one-shot identification perturbation, if safely armed.

        This is intentionally part of the existing PID command path rather
        than an external UDP command source: all normal saturation, slew, and
        low-speed protections continue to govern the final elevator request.
        A failed gate resets the dwell timer and a completed pulse never
        repeats until the next teleport/reset.
        """
        if not self.config.system_id_pitch_pulse_enabled:
            return 0.0, False, "disabled"
        if self._system_id_pitch_pulse_completed:
            return 0.0, False, "complete"

        self._system_id_pitch_pulse_target_vs_mps = (
            float(target_vs_mps_current)
            if target_vs_mps_current is not None and math.isfinite(target_vs_mps_current)
            else math.nan
        )
        if not math.isfinite(self._system_id_pitch_pulse_target_vs_mps):
            try:
                self._system_id_pitch_pulse_target_vs_mps = float(
                    self.last_guidance.get(
                        "glideslope_target_vs_mps",
                        self.last_guidance.get(
                            "geometric_target_vs_mps",
                            self.last_guidance.get("intercept_target_vs_proxy_mps", math.nan),
                        ),
                    )
                )
            except (TypeError, ValueError):
                self._system_id_pitch_pulse_target_vs_mps = math.nan
        if not math.isfinite(self._system_id_pitch_pulse_target_vs_mps):
            try:
                self._system_id_pitch_pulse_target_vs_mps = float(
                    self.last_guidance.get("geometric_target_vs_mps", math.nan)
                )
            except (TypeError, ValueError):
                self._system_id_pitch_pulse_target_vs_mps = math.nan
        guidance_target_vs_mps = self._system_id_pitch_pulse_target_vs_mps
        attitude_hold_diagnostic = (
            self.phase == "INTERCEPT"
            and self.config.system_id_pitch_pulse_allow_intercept_attitude_hold
            and self.last_guidance.get("vertical_guidance_mode")
            == "intercept_system_id_attitude_hold"
        )
        measured_vs_operating_point = (
            attitude_hold_diagnostic
            or (
                self.phase == "APPROACH"
                and self.config.system_id_pitch_pulse_stationary_use_measured_vs
            )
        )
        if measured_vs_operating_point and math.isfinite(state.vertical_speed_mps):
            # This local inner-loop experiment has no external trajectory
            # target.  An explicit APPROACH diagnostic may likewise isolate
            # the local pitch dynamics from a separately logged ILS/geometry
            # reference disagreement.  The absolute VS/IAS/q safety gates
            # remain in force and the guidance-relative residual is retained
            # below, so this never masquerades as path-tracking evidence.
            self._system_id_pitch_pulse_target_vs_mps = state.vertical_speed_mps
        self._system_id_pitch_pulse_target_vs_error_mps = math.nan
        self._system_id_pitch_pulse_vertical_accel_mps2 = math.nan
        if math.isfinite(state.vertical_speed_mps):
            if (
                self._system_id_pitch_pulse_last_vertical_speed_mps is not None
                and math.isfinite(self._system_id_pitch_pulse_last_vertical_speed_mps)
                and dt_s > 1e-6
            ):
                self._system_id_pitch_pulse_vertical_accel_mps2 = (
                    state.vertical_speed_mps - self._system_id_pitch_pulse_last_vertical_speed_mps
                ) / dt_s
            self._system_id_pitch_pulse_last_vertical_speed_mps = state.vertical_speed_mps
        else:
            self._system_id_pitch_pulse_last_vertical_speed_mps = None
        if math.isfinite(self._system_id_pitch_pulse_target_vs_mps) and math.isfinite(
            state.vertical_speed_mps
        ):
            self._system_id_pitch_pulse_target_vs_error_mps = (
                self._system_id_pitch_pulse_target_vs_mps - state.vertical_speed_mps
            )
        self._system_id_pitch_pulse_guidance_vs_error_mps = math.nan
        if math.isfinite(guidance_target_vs_mps) and math.isfinite(state.vertical_speed_mps):
            self._system_id_pitch_pulse_guidance_vs_error_mps = (
                guidance_target_vs_mps - state.vertical_speed_mps
            )

        def guidance_active(name: str) -> bool:
            value = self.last_guidance.get(name, 0.0)
            try:
                return bool(float(value))
            except (TypeError, ValueError):
                return False

        guard_keys = (
            "intercept_capture_sink_guard_active",
            "intercept_geometric_oversink_guard_active",
            "approach_geometric_oversink_guard_active",
            "intercept_geometric_vs_governor_active",
            "intercept_high_path_recovery_active",
            "final_below_profile_guard_active",
            "above_profile_capture_active",
            "real_profile_vs_damper_active",
        )
        geometric_error_m = (
            float(geometric_error_m_current)
            if geometric_error_m_current is not None and math.isfinite(geometric_error_m_current)
            else math.nan
        )
        if not math.isfinite(geometric_error_m):
            try:
                geometric_error_m = float(
                    self.last_guidance.get("geometric_altitude_error_m", math.nan)
                )
            except (TypeError, ValueError):
                geometric_error_m = math.nan
        self._system_id_pitch_pulse_geometric_error_rate_mps = math.nan
        if math.isfinite(geometric_error_m):
            if (
                self._system_id_pitch_pulse_last_geometric_error_m is not None
                and math.isfinite(self._system_id_pitch_pulse_last_geometric_error_m)
                and dt_s > 1e-6
            ):
                self._system_id_pitch_pulse_geometric_error_rate_mps = (
                    geometric_error_m - self._system_id_pitch_pulse_last_geometric_error_m
                ) / dt_s
            self._system_id_pitch_pulse_last_geometric_error_m = geometric_error_m
        else:
            self._system_id_pitch_pulse_last_geometric_error_m = None
        self._system_id_pitch_pulse_base_tracking_error_deg = math.nan
        direct_yoke_pulse = self.config.system_id_direct_yoke_pulse_enabled
        reason = "stable"
        allowed_approach = self.config.system_id_pitch_pulse_allow_approach
        allowed_intercept_altitude_hold = (
            self.config.system_id_pitch_pulse_allow_intercept_altitude_hold
        )
        allowed_intercept_attitude_hold = (
            self.config.system_id_pitch_pulse_allow_intercept_attitude_hold
        )
        allowed_intercept_vertical_modes = {"intercept_geometric_glideslope"}
        if allowed_intercept_altitude_hold:
            allowed_intercept_vertical_modes.add("intercept_altitude_hold")
        if allowed_intercept_attitude_hold:
            allowed_intercept_vertical_modes.add("intercept_system_id_attitude_hold")
        level_intercept_diagnostic = (
            self.phase == "INTERCEPT"
            and (
                (allowed_intercept_altitude_hold
                 and self.last_guidance.get("vertical_guidance_mode") == "intercept_altitude_hold")
                or attitude_hold_diagnostic
            )
        )
        arm_min_distance_m = self.config.system_id_pitch_pulse_min_distance_m
        arm_max_distance_m = self.config.system_id_pitch_pulse_max_distance_m
        stability_min_distance_m = (
            self.config.system_id_pitch_pulse_stability_min_distance_m
            if self.config.system_id_pitch_pulse_stability_window_enabled
            else arm_min_distance_m
        )
        stability_max_distance_m = (
            self.config.system_id_pitch_pulse_stability_max_distance_m
            if self.config.system_id_pitch_pulse_stability_window_enabled
            else arm_max_distance_m
        )
        if self.phase != "INTERCEPT" and not (allowed_approach and self.phase == "APPROACH"):
            reason = "phase"
        elif (
            self.phase == "INTERCEPT"
            and self.last_guidance.get("vertical_guidance_mode") not in allowed_intercept_vertical_modes
        ):
            reason = "vertical_guidance"
        elif self.phase == "APPROACH" and self.last_guidance.get(
            "vertical_guidance_mode"
        ) != "glideslope_vs_hold_blended_geometry":
            reason = "vertical_guidance"
        elif valid_weight_on_wheels:
            reason = "weight_on_wheels"
        # The XPPython UDP state packet currently has no authoritative
        # stall/overspeed warning bits.  The identification envelope below
        # therefore uses the live IAS bounds; warning bits will become an
        # additional fail-closed gate when the packet contract carries them.
        elif not math.isfinite(state.vertical_speed_mps):
            reason = "vertical_speed_nonfinite"
        elif abs(state.vertical_speed_mps) > max(0.0, self.config.system_id_pitch_pulse_max_abs_vs_mps):
            reason = "vertical_speed"
        elif not math.isfinite(state.indicated_airspeed_mps):
            reason = "ias_nonfinite"
        elif state.indicated_airspeed_mps < self.config.system_id_pitch_pulse_min_ias_mps:
            reason = "ias_low"
        elif state.indicated_airspeed_mps > self.config.system_id_pitch_pulse_max_ias_mps:
            reason = "ias_high"
        elif not math.isfinite(state.distance_to_threshold_m):
            reason = "distance_nonfinite"
        elif arm_min_distance_m > arm_max_distance_m:
            reason = "arm_distance_config"
        elif stability_min_distance_m > stability_max_distance_m:
            reason = "stability_distance_config"
        elif self._system_id_pitch_pulse_stage == "idle" and state.distance_to_threshold_m < stability_min_distance_m:
            reason = "stability_distance_low"
        elif self._system_id_pitch_pulse_stage == "idle" and state.distance_to_threshold_m > stability_max_distance_m:
            reason = "stability_distance_high"
        # Once the bounded one-shot has begun, permit it to finish across an
        # explicit lower edge while retaining every other instantaneous safety
        # gate. Existing profiles retain historical behaviour because both
        # stability bounds and the completion floor default to their existing
        # arm-window values.
        elif self._system_id_pitch_pulse_stage != "idle" and state.distance_to_threshold_m < min(
            arm_min_distance_m,
            max(0.0, self.config.system_id_pitch_pulse_completion_min_distance_m),
        ):
            reason = "distance_low"
        elif self._system_id_pitch_pulse_stage != "idle" and state.distance_to_threshold_m > arm_max_distance_m:
            reason = "distance_high"
        elif (
            math.isfinite(self.config.system_id_pitch_pulse_max_abs_glideslope_dots)
            and not math.isfinite(state.glideslope_deviation_dots)
        ):
            reason = "glideslope_nonfinite"
        elif (
            math.isfinite(self.config.system_id_pitch_pulse_max_abs_glideslope_dots)
            and abs(state.glideslope_deviation_dots)
            > max(0.0, self.config.system_id_pitch_pulse_max_abs_glideslope_dots)
        ):
            reason = "glideslope_error"
        elif direct_yoke_pulse and not math.isfinite(state.yoke_pitch_ratio):
            reason = "yoke_feedback_nonfinite"
        elif not level_intercept_diagnostic and not math.isfinite(geometric_error_m):
            reason = "geometric_error_nonfinite"
        elif not level_intercept_diagnostic and abs(geometric_error_m) > max(
            0.0, self.config.system_id_pitch_pulse_max_abs_geometric_error_m
        ):
            reason = "geometric_error"
        # Trajectory-relative stationarity is an admission criterion, not a
        # mid-pulse constraint. It must hold throughout prehold as well: that
        # window freezes the baseline demand immediately before the pulse, so
        # accepting a rate excursion there would invalidate the operating
        # point. A bounded pitch step itself is expected to change VS
        # acceleration and pitch rate. The absolute IAS, VS, distance,
        # geometric-error, and guidance safety envelopes remain active for
        # every pulse tick.
        elif (
            self._system_id_pitch_pulse_stage in {"idle", "prehold"}
            and self.config.system_id_pitch_pulse_require_quasi_stationary
        ):
            stationarity_limits = (
                self.config.system_id_pitch_pulse_max_abs_target_vs_error_mps,
                self.config.system_id_pitch_pulse_max_abs_vs_accel_mps2,
                self.config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s,
            )
            if not all(math.isfinite(limit) and limit >= 0.0 for limit in stationarity_limits):
                reason = "quasi_stationary_config"
            elif not math.isfinite(self._system_id_pitch_pulse_target_vs_error_mps):
                reason = "target_vs_nonfinite"
            elif (
                abs(self._system_id_pitch_pulse_target_vs_error_mps)
                > self.config.system_id_pitch_pulse_max_abs_target_vs_error_mps
            ):
                reason = "target_vs_error"
            elif not math.isfinite(self._system_id_pitch_pulse_vertical_accel_mps2):
                reason = "vertical_accel_nonfinite"
            elif (
                abs(self._system_id_pitch_pulse_vertical_accel_mps2)
                > self.config.system_id_pitch_pulse_max_abs_vs_accel_mps2
            ):
                reason = "vertical_accel"
            elif not math.isfinite(state.q_deg_s):
                reason = "pitch_rate_nonfinite"
            elif abs(state.q_deg_s) > self.config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s:
                reason = "pitch_rate"
            elif (
                not level_intercept_diagnostic
                and
                math.isfinite(self.config.system_id_pitch_pulse_max_abs_geometric_error_rate_mps)
                and not math.isfinite(self._system_id_pitch_pulse_geometric_error_rate_mps)
            ):
                reason = "geometric_error_rate_nonfinite"
            elif (
                not level_intercept_diagnostic
                and
                math.isfinite(self.config.system_id_pitch_pulse_max_abs_geometric_error_rate_mps)
                and
                abs(self._system_id_pitch_pulse_geometric_error_rate_mps)
                > self.config.system_id_pitch_pulse_max_abs_geometric_error_rate_mps
            ):
                reason = "geometric_error_rate"
        # The desired-versus-applied check validates that the aircraft has
        # caught up before arming the excitation.  Once the pulse begins, the
        # baseline demand is deliberately held, so comparing it to the normal
        # evolving PID demand would incorrectly abort the measurement.
        elif (
            self._system_id_pitch_pulse_stage == "idle"
            and not direct_yoke_pulse
            and math.isfinite(
                self.config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg
            )
        ):
            if base_pitch_cmd_deg is None or not math.isfinite(base_pitch_cmd_deg):
                reason = "pitch_tracking_nonfinite"
            elif self._last_pitch_cmd_deg is None or not math.isfinite(
                self._last_pitch_cmd_deg
            ):
                reason = "pitch_tracking_nonfinite"
            else:
                self._system_id_pitch_pulse_base_tracking_error_deg = (
                    base_pitch_cmd_deg - self._last_pitch_cmd_deg
                )
                if abs(self._system_id_pitch_pulse_base_tracking_error_deg) > max(
                    0.0,
                    self.config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg,
                ):
                    reason = "pitch_tracking"
        if reason == "stable" and any(guidance_active(name) for name in guard_keys):
            reason = "safety_guard"

        if reason != "stable":
            self._system_id_pitch_pulse_stable_elapsed_s = 0.0
            # No excitation has begun in prehold. Return to idle instead of
            # accepting a stale dwell or recording an interrupted pulse.
            if self._system_id_pitch_pulse_stage == "prehold":
                self._system_id_pitch_pulse_stage = "idle"
                self._system_id_pitch_pulse_hold_window_active = False
                self._system_id_pitch_pulse_hold_pre_elapsed_s = 0.0
                self._system_id_pitch_pulse_base_command_deg = None
                return 0.0, False, "prehold_reset"
            # A test excitation is only meaningful and safe as one continuous
            # bounded interval.  Do not resume it after an envelope violation.
            if self._system_id_pitch_pulse_stage != "idle":
                self._system_id_pitch_pulse_completed = True
                self._system_id_pitch_pulse_stage = "interrupted"
                self._system_id_pitch_pulse_hold_window_active = False
                return 0.0, False, "interrupted"
            return 0.0, False, reason

        if direct_yoke_pulse:
            max_ratio = clamp(self.config.system_id_direct_yoke_pulse_max_abs_ratio, 0.0, 0.10)
            amplitude_deg = clamp(
                self.config.system_id_direct_yoke_pulse_amplitude_ratio,
                -max_ratio,
                max_ratio,
            )
        else:
            amplitude_deg = clamp(
                self.config.system_id_pitch_pulse_amplitude_deg,
                -self.config.max_pitch_command_deg,
                self.config.max_pitch_command_deg,
            )
        duration_s = max(0.0, self.config.system_id_pitch_pulse_duration_s)
        zero_input_control = bool(
            (
                (
                    direct_yoke_pulse
                    and self.config.system_id_direct_yoke_zero_control_enabled
                )
                or (
                    not direct_yoke_pulse
                    and self.config.system_id_pitch_zero_control_enabled
                )
            )
            and abs(amplitude_deg) <= 1e-9
        )
        if (abs(amplitude_deg) <= 1e-9 and not zero_input_control) or duration_s <= 0.0:
            self._system_id_pitch_pulse_completed = True
            return 0.0, False, "invalid_config"

        if self._system_id_pitch_pulse_stage == "idle":
            self._system_id_pitch_pulse_stable_elapsed_s += max(0.0, dt_s)
            required_stable_s = max(0.0, self.config.system_id_pitch_pulse_required_stable_s)
            if self._system_id_pitch_pulse_stable_elapsed_s < required_stable_s:
                return 0.0, False, "dwell"

            # The stability dwell may have accumulated in a wider pre-arm
            # envelope, but the actual perturbation is still released only
            # inside the declared narrow operating-point window.
            if state.distance_to_threshold_m < self.config.system_id_pitch_pulse_min_distance_m:
                return 0.0, False, "arm_distance_low"
            if state.distance_to_threshold_m > self.config.system_id_pitch_pulse_max_distance_m:
                return 0.0, False, "arm_distance_high"

            pre_s = max(0.0, self.config.system_id_pitch_pulse_hold_pre_s)
            post_s = max(0.0, self.config.system_id_pitch_pulse_hold_post_s)
            if (pre_s > 0.0 or post_s > 0.0) and not self.config.system_id_pitch_pulse_hold_base_demand_enabled:
                self._system_id_pitch_pulse_completed = True
                return 0.0, False, "hold_window_requires_base_hold"
            if pre_s > 0.0 or post_s > 0.0:
                if base_pitch_cmd_deg is None or not math.isfinite(base_pitch_cmd_deg):
                    self._system_id_pitch_pulse_completed = True
                    return 0.0, False, "hold_base_nonfinite"
                self._system_id_pitch_pulse_base_command_deg = base_pitch_cmd_deg
                self._system_id_pitch_pulse_hold_window_active = True
                if pre_s > 0.0:
                    self._system_id_pitch_pulse_stage = "prehold"
                else:
                    self._system_id_pitch_pulse_stage = "pulse"
            else:
                self._system_id_pitch_pulse_stage = "pulse"
            if direct_yoke_pulse:
                max_ratio = clamp(self.config.system_id_direct_yoke_pulse_max_abs_ratio, 0.0, 0.10)
                self._system_id_direct_yoke_base_ratio = clamp(
                    state.yoke_pitch_ratio,
                    -max_ratio,
                    max_ratio,
                )

        if self._system_id_pitch_pulse_stage == "prehold":
            self._system_id_pitch_pulse_hold_window_active = True
            self._system_id_pitch_pulse_hold_pre_elapsed_s += max(0.0, dt_s)
            if self._system_id_pitch_pulse_hold_pre_elapsed_s < max(
                0.0, self.config.system_id_pitch_pulse_hold_pre_s
            ):
                return 0.0, False, "prehold"
            self._system_id_pitch_pulse_stage = "pulse"

        if self._system_id_pitch_pulse_stage == "pulse":
            self._system_id_pitch_pulse_hold_window_active = bool(
                self.config.system_id_pitch_pulse_hold_base_demand_enabled
            )
            self._system_id_pitch_pulse_elapsed_s += max(0.0, dt_s)
            if self._system_id_pitch_pulse_elapsed_s <= duration_s:
                return amplitude_deg, True, "active"
            if self.config.system_id_pitch_pulse_hold_post_s > 0.0:
                self._system_id_pitch_pulse_stage = "posthold"
                self._system_id_pitch_pulse_hold_window_active = True
                return 0.0, False, "posthold"
            self._system_id_pitch_pulse_completed = True
            self._system_id_pitch_pulse_stage = "complete"
            self._system_id_pitch_pulse_hold_window_active = False
            return 0.0, False, "complete"

        if self._system_id_pitch_pulse_stage == "posthold":
            self._system_id_pitch_pulse_hold_window_active = True
            self._system_id_pitch_pulse_hold_post_elapsed_s += max(0.0, dt_s)
            if self._system_id_pitch_pulse_hold_post_elapsed_s < max(
                0.0, self.config.system_id_pitch_pulse_hold_post_s
            ):
                return 0.0, False, "posthold"
            self._system_id_pitch_pulse_completed = True
            self._system_id_pitch_pulse_stage = "complete"
            self._system_id_pitch_pulse_hold_window_active = False
            return 0.0, False, "complete"

        self._system_id_pitch_pulse_completed = True
        self._system_id_pitch_pulse_hold_window_active = False
        return 0.0, False, "complete"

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
        crosswind_mps_for_guidance = self._crosswind_for_guidance(state.crosswind_mps, dt_s)
        (
            vertical_accel_damping_deg,
            vertical_accel_raw_mps2,
            vertical_accel_filtered_mps2,
        ) = self._vertical_accel_damping(state, dt_s)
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

        # A block-down gear failure is not an approach-quality variation.  It
        # must stop the landing attempt before the normal approach law can
        # continue toward touchdown.  The active fault bit is transmitted by
        # the bridge in the ISMP header and copied onto ``SimulatorState`` by
        # ``run_controller`` below.
        if (
            self.phase != "ROLLOUT"
            and self.config.abort_on_gear_misconfig
            and bool(state.fault_flags & FAULT_BITS["gear_misconfig"])
        ):
            self.phase = "ABORT"
            self._abort_reason = "gear_misconfig"

        if (
            self.phase != "ROLLOUT"
            and self.config.abort_on_stabilizer_jam
            and bool(state.fault_flags & FAULT_BITS["stabilizer_jam"])
        ):
            self.phase = "ABORT"
            self._abort_reason = "stabilizer_jam"

        (
            geometric_profile_ready,
            reference_altitude_m,
            geometric_altitude_error_m,
            nominal_profile_vs_mps,
            profile_vs_correction_mps,
        ) = self._geometric_profile(state)
        geometric_profile_bias_m, geometric_profile_final_bias_progress = (
            self._effective_geometric_profile_bias_m(max(state.distance_to_threshold_m, 0.0))
            if math.isfinite(state.distance_to_threshold_m)
            else (self.config.geometric_profile_altitude_bias_m, 0.0)
        )
        unbiased_geometric_altitude_error_m = (
            geometric_altitude_error_m - geometric_profile_bias_m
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
        target_heading_capture_ok = (
            not math.isfinite(self.config.intercept_target_heading_arm_deg)
            or (
                self._last_lateral_target_heading_error_deg is not None
                and math.isfinite(self._last_lateral_target_heading_error_deg)
                and abs(self._last_lateral_target_heading_error_deg)
                <= self.config.intercept_target_heading_arm_deg
            )
        )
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
        # A valid LOC signal alone can become small while the aircraft is still
        # materially displaced from the runway axis.  An opted-in lateral gate
        # applies to both radio-LOC and geometric capture paths so the final
        # vertical law cannot take over at a shallow radio deviation but a
        # large physical cross-track error.  Infinity preserves legacy
        # profiles exactly.
        physical_lateral_capture_ok = (
            not math.isfinite(self.config.intercept_lateral_arm_m)
            or (
                math.isfinite(state.lateral_deviation_m)
                and abs(state.lateral_deviation_m) <= self.config.intercept_lateral_arm_m
            )
        )
        localizer_signal_captured = (
            localizer_signal_valid
            and abs(state.localizer_deviation_dots) <= self.config.intercept_localizer_arm_dots
            and heading_capture_ok
            and target_heading_capture_ok
            and lateral_capture_ok
            and physical_lateral_capture_ok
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
            and target_heading_capture_ok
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
        blend_alignment_required = (
            self.config.intercept_approach_vertical_blend_distance_m > 0.0
            and (
                math.isfinite(self.config.intercept_approach_vertical_blend_max_vs_error_mps)
                or math.isfinite(
                    self.config.intercept_approach_vertical_blend_max_geometric_error_m
                )
            )
        )
        blend_vs_aligned = (
            not math.isfinite(self.config.intercept_approach_vertical_blend_max_vs_error_mps)
            or (
                math.isfinite(state.vertical_speed_mps)
                and abs(
                    state.vertical_speed_mps
                    - clamp(
                        nominal_profile_vs_mps + profile_vs_correction_mps,
                        -self.config.max_glideslope_descent_mps,
                        self.config.max_glideslope_climb_mps,
                    )
                ) <= max(0.0, self.config.intercept_approach_vertical_blend_max_vs_error_mps)
            )
        )
        blend_geometric_aligned = (
            not math.isfinite(
                self.config.intercept_approach_vertical_blend_max_geometric_error_m
            )
            or (
                geometric_profile_ready
                and math.isfinite(geometric_altitude_error_m)
                and abs(geometric_altitude_error_m)
                <= max(
                    0.0,
                    self.config.intercept_approach_vertical_blend_max_geometric_error_m,
                )
            )
        )
        if not blend_alignment_required:
            self._intercept_approach_vertical_blend_armed = True
        elif blend_vs_aligned and blend_geometric_aligned:
            # Once the temporary capture line has converged in both rate and
            # altitude, keep the optional handoff armed through small later
            # excursions. Entering it while still high above the geometry
            # lets the final VS law and capture law demand opposite pitch.
            self._intercept_approach_vertical_blend_armed = True
        # A configured vertical blend needs the same release gate as a
        # non-zero capture line. Otherwise a valid LOC/GS can switch to
        # APPROACH before reaching the blend window, making the smooth
        # handoff below unreachable for zero-offset intercepts.
        intercept_capture_release_required = (
            (
                abs(active_intercept_capture_offset_m) > 1e-6
                and active_intercept_capture_start_distance_m
                and active_intercept_capture_start_distance_m
                > self.config.intercept_capture_release_distance_m
            )
            or (
                self.config.intercept_approach_vertical_blend_distance_m > 0.0
                and self.config.intercept_capture_release_distance_m > 0.0
            )
        )
        intercept_capture_release_ready = (
            not intercept_capture_release_required
            or (
                math.isfinite(state.distance_to_threshold_m)
                and state.distance_to_threshold_m <= self.config.intercept_capture_release_distance_m
                and (
                    not blend_alignment_required
                    or self._intercept_approach_vertical_blend_armed
                )
            )
        )
        intercept_governor_capture_target_vs_mps = math.nan
        intercept_governor_vs_stable_for_approach = True
        if (
            self.config.intercept_geometric_vs_governor_enabled
            and self.config.intercept_geometric_vs_governor_hold_approach_until_vs_stable
            and geometric_profile_ready
            and math.isfinite(state.vertical_speed_mps)
        ):
            intercept_governor_capture_target_vs_mps = (
                nominal_profile_vs_mps + profile_vs_correction_mps
            )
            if (
                math.isfinite(self.config.intercept_geometric_vs_governor_max_descent_mps)
                and self.config.intercept_geometric_vs_governor_max_descent_mps > 0.0
            ):
                intercept_governor_capture_target_vs_mps = max(
                    intercept_governor_capture_target_vs_mps,
                    -self.config.intercept_geometric_vs_governor_max_descent_mps,
                )
            intercept_governor_vs_stable_for_approach = state.vertical_speed_mps >= (
                intercept_governor_capture_target_vs_mps
                - max(0.0, self.config.intercept_geometric_vs_governor_approach_vs_margin_mps)
            )
        if (
            self.phase == "INTERCEPT"
            and localizer_captured
            and glideslope_ready
            and intercept_capture_release_ready
            and intercept_governor_vs_stable_for_approach
        ):
            self.phase = "APPROACH"
            # Preserve the previously applied demand as the reference for an
            # optional output-side handoff. Capturing a valid ILS signal can
            # otherwise replace the capture law with a multi-degree raw
            # pitch demand in a single controller tick.
            self._approach_vertical_handoff_started_sim_time_s = state.sim_time_s
            self._approach_vertical_handoff_start_pitch_cmd_deg = self._last_pitch_cmd_deg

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
        unstable_heading_crab_correction_deg = 0.0
        unstable_heading_error_effective_deg = state.heading_error_deg
        if (
            self.config.unstable_approach_heading_crab_compensation_enabled
            and math.isfinite(state.heading_error_deg)
            and math.isfinite(crosswind_mps_for_guidance)
        ):
            crab_airspeed_mps = state.indicated_airspeed_mps
            if not math.isfinite(crab_airspeed_mps) or abs(crab_airspeed_mps) <= 1.0:
                crab_airspeed_mps = state.ground_speed_mps
            if math.isfinite(crab_airspeed_mps) and abs(crab_airspeed_mps) > 1.0:
                unstable_heading_crab_correction_deg = math.degrees(
                    math.asin(
                        clamp(
                            crosswind_mps_for_guidance / abs(crab_airspeed_mps),
                            -0.95,
                            0.95,
                        )
                    )
                )
                unstable_heading_error_effective_deg = angle_diff_deg(
                    state.heading_error_deg,
                    unstable_heading_crab_correction_deg,
                )
        unstable_reasons: list[str] = []
        converging_lateral_recovery_active = (
            inside_unstable_gate
            and self.config.unstable_approach_allow_converging_lateral_recovery
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m
            >= self.config.unstable_approach_recovery_min_distance_m
            and math.isfinite(state.lateral_deviation_m)
            and abs(state.lateral_deviation_m)
            <= self.config.unstable_approach_recovery_max_lateral_m
            and math.isfinite(lateral_closure_rate_mps)
            and lateral_closure_rate_mps
            >= self.config.unstable_approach_recovery_min_closure_rate_mps
        )
        heading_target_recovery_error_deg = math.nan
        heading_target_recovery_improvement_deg_s = math.nan
        converging_heading_target_recovery_active = False
        if (
            inside_unstable_gate
            and self.config.unstable_approach_allow_converging_heading_target_recovery
            and self._last_lateral_target_heading_deg is not None
            and math.isfinite(self._last_lateral_target_heading_deg)
            and math.isfinite(state.yaw_deg)
        ):
            heading_target_recovery_error_deg = angle_diff_deg(
                self._last_lateral_target_heading_deg,
                state.yaw_deg,
            )
            if (
                self._last_lateral_target_heading_error_deg is not None
                and math.isfinite(self._last_lateral_target_heading_error_deg)
                and dt_s > 0.0
            ):
                heading_target_recovery_improvement_deg_s = (
                    abs(self._last_lateral_target_heading_error_deg)
                    - abs(heading_target_recovery_error_deg)
                ) / dt_s
            converging_heading_target_recovery_active = (
                math.isfinite(state.distance_to_threshold_m)
                and state.distance_to_threshold_m
                >= self.config.unstable_approach_heading_target_recovery_min_distance_m
                and math.isfinite(state.lateral_deviation_m)
                and abs(state.lateral_deviation_m)
                <= self.config.unstable_approach_heading_target_recovery_max_lateral_m
                and math.isfinite(heading_target_recovery_error_deg)
                and abs(heading_target_recovery_error_deg)
                <= self.config.unstable_approach_heading_target_recovery_max_error_deg
                and math.isfinite(heading_target_recovery_improvement_deg_s)
                and heading_target_recovery_improvement_deg_s
                >= self.config.unstable_approach_heading_target_recovery_min_improvement_deg_s
            )
        if inside_unstable_gate:
            if (
                math.isfinite(state.lateral_deviation_m)
                and abs(state.lateral_deviation_m) > self.config.unstable_approach_max_lateral_m
                and not converging_lateral_recovery_active
            ):
                unstable_reasons.append("lateral_deviation")
            if (
                math.isfinite(unstable_heading_error_effective_deg)
                and abs(unstable_heading_error_effective_deg)
                > self.config.unstable_approach_max_heading_error_deg
                and not converging_lateral_recovery_active
                and not converging_heading_target_recovery_active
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
                "unstable_heading_error_raw_deg": state.heading_error_deg,
                "unstable_heading_crab_correction_deg": unstable_heading_crab_correction_deg,
                "unstable_heading_error_effective_deg": unstable_heading_error_effective_deg,
                "crosswind_guidance_raw_mps": state.crosswind_mps,
                "crosswind_guidance_filtered_mps": crosswind_mps_for_guidance,
                "crosswind_guidance_filter_tau_s": self.config.drift_compensation_crosswind_filter_tau_s,
                "converging_lateral_recovery_active": float(converging_lateral_recovery_active),
                "converging_heading_target_recovery_active": float(
                    converging_heading_target_recovery_active
                ),
                "heading_target_recovery_error_deg": heading_target_recovery_error_deg,
                "heading_target_recovery_improvement_deg_s": (
                    heading_target_recovery_improvement_deg_s
                ),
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
        if not intercept_geometry_active:
            self._intercept_geometric_governed_vs_mps = None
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
        if self.phase != "APPROACH":
            self._approach_vs_lead_previous_vertical_speed_mps = None
            self._approach_governed_target_vs_mps = None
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
                    (
                        intercept_capture_target_vs_mps
                        if above_capture_active
                        else math.nan
                    ),
                    vertical_accel_damping_deg,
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
                    "intercept_approach_vertical_blend_armed": float(
                        self._intercept_approach_vertical_blend_armed
                    ),
                    "intercept_approach_vertical_blend_weight": intercept_approach_vertical_blend_weight,
                    "intercept_approach_vertical_blend_target_vs_mps": (
                        intercept_approach_vertical_blend_target_vs_mps
                    ),
                    "intercept_approach_vertical_blend_pitch_cmd_deg": (
                        intercept_approach_vertical_blend_pitch_cmd_deg
                    ),
                    "vertical_accel_raw_mps2": vertical_accel_raw_mps2,
                    "vertical_accel_filtered_mps2": vertical_accel_filtered_mps2,
                    "vertical_accel_damping_deg": vertical_accel_damping_deg,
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
                requested_geometric_target_vs_mps = target_vs_mps
                (
                    target_vs_mps,
                    intercept_geometric_vs_governor_active,
                    intercept_geometric_vs_governor_rate_limited,
                ) = self._govern_intercept_geometric_target_vs(target_vs_mps, dt_s)
                (
                    governed_geometric_altitude_error_m,
                    intercept_geometric_vs_governor_altitude_error_scale,
                    intercept_geometric_vs_governor_oversink_mps,
                ) = self._govern_intercept_geometric_altitude_error(
                    geometric_altitude_error_m,
                    target_vs_mps,
                    state.vertical_speed_mps,
                )
                intercept_geometric_pitch_altitude_error_m = governed_geometric_altitude_error_m
                high_path_error_limit_m = self.config.intercept_geometric_high_path_error_limit_m
                intercept_geometric_high_path_error_limited = False
                if (
                    math.isfinite(high_path_error_limit_m)
                    and high_path_error_limit_m > 0.0
                    and intercept_geometric_pitch_altitude_error_m < -high_path_error_limit_m
                ):
                    # Negative geometric error means the aircraft is above the
                    # reference. Keep the target-VS profile authoritative for
                    # descent, while bounding only the redundant position term.
                    intercept_geometric_pitch_altitude_error_m = -high_path_error_limit_m
                    intercept_geometric_high_path_error_limited = True
                vertical_speed_error_mps = target_vs_mps - state.vertical_speed_mps
                intercept_vertical_damping_deg = (
                    -self.config.pitch_attitude_damping_gain * state.pitch_deg
                    - self.config.pitch_rate_damping_gain * state.q_deg_s
                    if self.config.intercept_vertical_damping_enabled
                    else 0.0
                )
                pitch_cmd_deg = clamp(
                    self.config.altitude_hold_kp * intercept_geometric_pitch_altitude_error_m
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
                    target_vs_mps if above_capture_active else math.nan,
                    vertical_accel_damping_deg,
                )
                if intercept_approach_vertical_blend_active:
                    pitch_cmd_deg += intercept_approach_vertical_blend_weight * (
                        intercept_approach_vertical_blend_pitch_cmd_deg - pitch_cmd_deg
                    )
                intercept_geometric_oversink_guard_reference_vs_mps = target_vs_mps
                if (
                    math.isfinite(self.config.intercept_geometric_oversink_guard_max_descent_mps)
                    and self.config.intercept_geometric_oversink_guard_max_descent_mps > 0.0
                ):
                    intercept_geometric_oversink_guard_reference_vs_mps = max(
                        target_vs_mps,
                        -self.config.intercept_geometric_oversink_guard_max_descent_mps,
                    )
                geometric_oversink_excess_mps = max(
                    0.0,
                    intercept_geometric_oversink_guard_reference_vs_mps - state.vertical_speed_mps
                    - max(0.0, self.config.intercept_geometric_oversink_guard_margin_mps),
                )
                intercept_geometric_oversink_guard_pitch_floor_deg = 0.0
                intercept_geometric_oversink_guard_active = (
                    self.config.intercept_geometric_oversink_guard_enabled
                    and math.isfinite(state.vertical_speed_mps)
                    and geometric_oversink_excess_mps > 0.0
                )
                if intercept_geometric_oversink_guard_active:
                    # Arrest only the excess sink. The floor decays as the
                    # actual vertical speed returns to the commanded profile.
                    intercept_geometric_oversink_guard_pitch_floor_deg = clamp(
                        self.config.intercept_geometric_oversink_guard_gain_deg_per_mps
                        * geometric_oversink_excess_mps
                        - self.config.intercept_geometric_oversink_guard_pitch_rate_damping_gain
                        * max(0.0, state.q_deg_s),
                        0.0,
                        max(0.0, self.config.intercept_geometric_oversink_guard_max_pitch_deg),
                    )
                    pitch_cmd_deg = max(
                        pitch_cmd_deg,
                        intercept_geometric_oversink_guard_pitch_floor_deg,
                    )
                self.last_guidance = {
                    "vertical_guidance_mode": "intercept_geometric_glideslope",
                    "reference_altitude_m": reference_altitude_m,
                    "geometric_altitude_error_m": geometric_altitude_error_m,
                    "intercept_geometric_vs_governor_altitude_error_m": (
                        governed_geometric_altitude_error_m
                    ),
                    "intercept_geometric_pitch_altitude_error_m": (
                        intercept_geometric_pitch_altitude_error_m
                    ),
                    "intercept_geometric_high_path_error_limit_m": high_path_error_limit_m,
                    "intercept_geometric_high_path_error_limited": float(
                        intercept_geometric_high_path_error_limited
                    ),
                    "geometric_nominal_vs_mps": nominal_profile_vs_mps,
                    "intercept_geometric_vs_governor_requested_vs_mps": (
                        requested_geometric_target_vs_mps
                    ),
                    "geometric_target_vs_mps": target_vs_mps,
                    "geometric_vs_error_mps": vertical_speed_error_mps,
                    "intercept_geometric_vs_governor_active": float(
                        intercept_geometric_vs_governor_active
                    ),
                    "intercept_geometric_vs_governor_rate_limited": float(
                        intercept_geometric_vs_governor_rate_limited
                    ),
                    "intercept_geometric_vs_governor_oversink_mps": (
                        intercept_geometric_vs_governor_oversink_mps
                    ),
                    "intercept_geometric_vs_governor_altitude_error_scale": (
                        intercept_geometric_vs_governor_altitude_error_scale
                    ),
                    "intercept_geometric_vs_governor_hold_approach": float(
                        self.config.intercept_geometric_vs_governor_hold_approach_until_vs_stable
                    ),
                    "intercept_geometric_vs_governor_vs_stable_for_approach": float(
                        intercept_governor_vs_stable_for_approach
                    ),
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
                    "vertical_accel_raw_mps2": vertical_accel_raw_mps2,
                    "vertical_accel_filtered_mps2": vertical_accel_filtered_mps2,
                    "vertical_accel_damping_deg": vertical_accel_damping_deg,
                    "intercept_geometric_oversink_guard_active": float(
                        intercept_geometric_oversink_guard_active
                    ),
                    "intercept_geometric_oversink_guard_excess_mps": geometric_oversink_excess_mps,
                    "intercept_geometric_oversink_guard_reference_vs_mps": (
                        intercept_geometric_oversink_guard_reference_vs_mps
                    ),
                    "intercept_geometric_oversink_guard_pitch_floor_deg": (
                        intercept_geometric_oversink_guard_pitch_floor_deg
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
                if self.config.system_id_pitch_pulse_allow_intercept_attitude_hold:
                    pitch_cmd_deg = clamp(
                        state.pitch_deg,
                        -self.config.max_pitch_command_deg,
                        self.config.max_pitch_command_deg,
                    )
                    self.last_guidance = {
                        "vertical_guidance_mode": "intercept_system_id_attitude_hold",
                        "intercept_target_vs_proxy_mps": state.vertical_speed_mps,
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
            if math.isfinite(self.config.flare_min_pitch_command_deg):
                pitch_cmd_deg = max(pitch_cmd_deg, self.config.flare_min_pitch_command_deg)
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
                "flare_min_pitch_command_deg": self.config.flare_min_pitch_command_deg,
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
            (
                gs_error_correction_mps,
                gs_error_gain,
                gs_shaped_error_dots,
                gs_filtered_error_dots,
                gs_error_filter_active,
            ) = (
                self._glideslope_vs_error_correction_mps(state, dt_s)
            )
            ils_target_vs_mps = nominal_descent_mps - gs_error_correction_mps
            if geometric_profile_ready:
                geometric_target_vs_mps = nominal_profile_vs_mps + profile_vs_correction_mps
                (
                    ils_blend,
                    low_path_geometry_blend_guard_active,
                    low_path_geometry_blend_guard_progress,
                ) = self._effective_geometric_profile_ils_blend(
                    geometric_profile_ready,
                    geometric_altitude_error_m,
                    state.distance_to_threshold_m,
                )
                (
                    ils_blend,
                    high_path_geometry_blend_guard_active,
                    high_path_geometry_blend_guard_progress,
                ) = self._effective_high_path_geometry_ils_blend(
                    ils_blend,
                    geometric_profile_ready,
                    geometric_altitude_error_m,
                    ils_target_vs_mps,
                    geometric_target_vs_mps,
                )
                (
                    scheduled_ils_blend,
                    final_ils_blend_schedule_active,
                    final_ils_blend_schedule_progress,
                ) = self._scheduled_geometric_profile_ils_blend(
                    state.distance_to_threshold_m
                )
                target_vs_mps = (ils_blend * ils_target_vs_mps) + ((1.0 - ils_blend) * geometric_target_vs_mps)
                vertical_guidance_mode = "glideslope_vs_hold_blended_geometry"
            else:
                geometric_target_vs_mps = math.nan
                ils_blend = math.nan
                scheduled_ils_blend = math.nan
                final_ils_blend_schedule_active = False
                final_ils_blend_schedule_progress = 0.0
                low_path_geometry_blend_guard_active = False
                low_path_geometry_blend_guard_progress = 0.0
                high_path_geometry_blend_guard_active = False
                high_path_geometry_blend_guard_progress = 0.0
                target_vs_mps = ils_target_vs_mps
                vertical_guidance_mode = "glideslope_vs_hold"
            final_guard_active = self._final_below_profile_guard_active(state, geometric_altitude_error_m)
            if final_guard_active:
                target_vs_mps = max(target_vs_mps, self.config.final_below_profile_min_vs_mps)
                vertical_guidance_mode = f"{vertical_guidance_mode}_final_guard"
            above_guard_active = self._final_above_profile_guard_active(state, geometric_altitude_error_m)
            if above_guard_active:
                blend_width_m = self.config.final_above_profile_guard_blend_width_m
                if math.isfinite(blend_width_m) and blend_width_m > 0.0:
                    high_path_excess_m = max(
                        0.0,
                        -geometric_altitude_error_m - self.config.final_above_profile_guard_error_m,
                    )
                    blend = clamp(high_path_excess_m / blend_width_m, 0.0, 1.0)
                    guarded_target_vs_mps = target_vs_mps + blend * (
                        self.config.final_above_profile_target_vs_mps - target_vs_mps
                    )
                    target_vs_mps = min(target_vs_mps, guarded_target_vs_mps)
                else:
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
            requested_target_vs_mps = pitch_cmd_deg
            target_vs_mps, approach_target_vs_governor_active = self._govern_approach_target_vs(
                requested_target_vs_mps, dt_s
            )
            effective_glideslope_vs_gain = self._effective_glideslope_vs_gain(
                state, geometric_altitude_error_m, target_vs_mps
            )
            (
                glideslope_vs_error_gain_scale,
                glideslope_vs_error_abs_mps,
                glideslope_vs_error_gain_schedule_active,
            ) = self._glideslope_vs_error_gain_scale(state, target_vs_mps)
            (
                approach_vs_predicted_mps,
                approach_vs_vertical_accel_mps2,
                approach_vs_lead_correction_mps,
            ) = self._approach_vs_lead_prediction(state, dt_s)
            (
                approach_vs_feedback_mps,
                approach_vs_filtered_mps,
                approach_vs_feedback_oversink_bypass_active,
                approach_vs_feedback_oversink_raw_weight,
            ) = self._approach_vs_feedback_measurement(
                approach_vs_predicted_mps,
                target_vs_mps,
                dt_s,
            )
            (
                approach_vs_integral_correction_deg,
                approach_vs_integral_error_m,
                approach_vs_integral_active,
            ) = self._approach_vs_integral_correction(state, target_vs_mps, dt_s)
            pitch_cmd_deg = (
                self.config.approach_pitch_base_deg
                + effective_glideslope_vs_gain * (target_vs_mps - approach_vs_feedback_mps)
                - self.config.pitch_attitude_damping_gain * state.pitch_deg
                - self.config.pitch_rate_damping_gain * state.q_deg_s
                + vertical_accel_damping_deg
                + high_path_recovery_pitch_assist_deg
                + approach_vs_integral_correction_deg
            )
            (
                pitch_cmd_deg,
                approach_vertical_handoff_active,
                approach_vertical_handoff_weight,
                approach_vertical_handoff_elapsed_s,
            ) = self._apply_approach_vertical_handoff(pitch_cmd_deg, state)
            approach_oversink_reference_vs_mps = target_vs_mps
            approach_oversink_excess_mps = max(
                0.0,
                approach_oversink_reference_vs_mps
                - state.vertical_speed_mps
                - max(0.0, self.config.approach_geometric_oversink_guard_margin_mps),
            )
            approach_oversink_guard_active = (
                self.config.approach_geometric_oversink_guard_enabled
                and self.config.approach_geometric_oversink_guard_distance_m > 0.0
                and math.isfinite(state.distance_to_threshold_m)
                and state.distance_to_threshold_m
                <= self.config.approach_geometric_oversink_guard_distance_m
                and math.isfinite(geometric_altitude_error_m)
                and geometric_altitude_error_m
                <= -abs(self.config.approach_geometric_oversink_guard_high_path_error_m)
                and math.isfinite(state.vertical_speed_mps)
                and approach_oversink_excess_mps > 0.0
            )
            approach_oversink_guard_pitch_floor_deg = 0.0
            if approach_oversink_guard_active:
                # The ordinary PID remains the primary loop. This floor is a
                # narrow arrest-only shield for a delayed aircraft response.
                approach_oversink_guard_pitch_floor_deg = clamp(
                    self.config.approach_geometric_oversink_guard_gain_deg_per_mps
                    * approach_oversink_excess_mps
                    - self.config.approach_geometric_oversink_guard_pitch_rate_damping_gain
                    * max(0.0, state.q_deg_s),
                    0.0,
                    max(0.0, self.config.approach_geometric_oversink_guard_max_pitch_deg),
                )
                pitch_cmd_deg = max(pitch_cmd_deg, approach_oversink_guard_pitch_floor_deg)
            self.last_guidance = {
                "vertical_guidance_mode": vertical_guidance_mode,
                "reference_altitude_m": reference_altitude_m,
                "geometric_altitude_error_m": geometric_altitude_error_m,
                "glideslope_nominal_descent_mps": nominal_descent_mps,
                "glideslope_ils_target_vs_mps": ils_target_vs_mps,
                "glideslope_geometric_target_vs_mps": geometric_target_vs_mps,
                "glideslope_ils_blend_configured": self.config.geometric_profile_ils_blend,
                "glideslope_ils_blend_effective": ils_blend,
                "glideslope_ils_blend_scheduled": scheduled_ils_blend,
                "glideslope_ils_final_blend_configured": self.config.geometric_profile_ils_final_blend,
                "glideslope_ils_final_blend_schedule_active": float(final_ils_blend_schedule_active),
                "glideslope_ils_final_blend_schedule_progress": final_ils_blend_schedule_progress,
                "low_path_geometry_blend_guard_active": float(low_path_geometry_blend_guard_active),
                "low_path_geometry_blend_guard_progress": low_path_geometry_blend_guard_progress,
                "high_path_geometry_blend_guard_active": float(high_path_geometry_blend_guard_active),
                "high_path_geometry_blend_guard_progress": high_path_geometry_blend_guard_progress,
                "glideslope_raw_error_dots": state.glideslope_deviation_dots,
                "glideslope_filtered_error_dots": gs_filtered_error_dots,
                "glideslope_error_filter_active": float(gs_error_filter_active),
                "glideslope_error_filter_tau_s": self.config.glideslope_error_filter_tau_s,
                "glideslope_vertical_sign": self.config.glideslope_vertical_sign,
                "glideslope_shaped_error_dots": gs_shaped_error_dots,
                "glideslope_vs_error_gain_active": gs_error_gain,
                "glideslope_vs_error_correction_mps": gs_error_correction_mps,
                "glideslope_vs_gain_effective": effective_glideslope_vs_gain,
                "glideslope_vs_gain_error_schedule_active": float(
                    glideslope_vs_error_gain_schedule_active
                ),
                "glideslope_vs_gain_error_abs_mps": glideslope_vs_error_abs_mps,
                "glideslope_vs_gain_error_scale": glideslope_vs_error_gain_scale,
                "glideslope_vs_error_deadband_dots": self.config.glideslope_error_deadband_dots,
                "approach_target_vs_requested_mps": requested_target_vs_mps,
                "approach_target_vs_governor_enabled": float(
                    self.config.approach_target_vs_governor_enabled
                ),
                "approach_target_vs_governor_active": float(approach_target_vs_governor_active),
                "glideslope_target_vs_mps": target_vs_mps,
                "glideslope_vs_error_mps": target_vs_mps - approach_vs_feedback_mps,
                "glideslope_vs_raw_error_mps": target_vs_mps - state.vertical_speed_mps,
                "approach_vs_lead_enabled": float(self.config.approach_vs_lead_enabled),
                "approach_vs_predicted_mps": approach_vs_predicted_mps,
                "approach_vs_feedback_filter_enabled": float(
                    self.config.approach_vs_feedback_filter_enabled
                ),
                "approach_vs_feedback_filter_tau_s": (
                    self.config.approach_vs_feedback_filter_tau_s
                ),
                "approach_vs_feedback_filter_oversink_blend_width_mps": (
                    self.config.approach_vs_feedback_filter_oversink_blend_width_mps
                ),
                "approach_vs_feedback_filtered_mps": approach_vs_filtered_mps,
                "approach_vs_feedback_mps": approach_vs_feedback_mps,
                "approach_vs_feedback_oversink_bypass_active": float(
                    approach_vs_feedback_oversink_bypass_active
                ),
                "approach_vs_feedback_oversink_raw_weight": (
                    approach_vs_feedback_oversink_raw_weight
                ),
                "approach_vs_vertical_accel_mps2": approach_vs_vertical_accel_mps2,
                "approach_vs_lead_correction_mps": approach_vs_lead_correction_mps,
                "approach_vs_integral_active": float(approach_vs_integral_active),
                "approach_vs_integral_error_m": approach_vs_integral_error_m,
                "approach_vs_integral_correction_deg": approach_vs_integral_correction_deg,
                "approach_geometric_oversink_guard_active": float(approach_oversink_guard_active),
                "approach_geometric_oversink_guard_excess_mps": approach_oversink_excess_mps,
                "approach_geometric_oversink_guard_reference_vs_mps": approach_oversink_reference_vs_mps,
                "approach_geometric_oversink_guard_pitch_floor_deg": (
                    approach_oversink_guard_pitch_floor_deg
                ),
                "approach_vertical_handoff_enabled": float(
                    self.config.approach_vertical_handoff_enabled
                ),
                "approach_vertical_handoff_active": float(approach_vertical_handoff_active),
                "approach_vertical_handoff_weight": approach_vertical_handoff_weight,
                "approach_vertical_handoff_elapsed_s": approach_vertical_handoff_elapsed_s,
                "approach_vertical_handoff_duration_s": (
                    self.config.approach_vertical_handoff_duration_s
                ),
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
                "vertical_accel_raw_mps2": vertical_accel_raw_mps2,
                "vertical_accel_filtered_mps2": vertical_accel_filtered_mps2,
                "vertical_accel_damping_gain_deg_per_mps2": (
                    self.config.vertical_accel_damping_gain_deg_per_mps2
                ),
                "vertical_accel_damping_deg": vertical_accel_damping_deg,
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
        drift_compensation_geometric_wind_feedforward_active = False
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
        lateral_predictive_brake_active = False
        lateral_predictive_brake_reason = "disabled"
        lateral_predictive_brake_time_to_axis_s = math.nan
        lateral_predictive_brake_strength = 0.0
        lateral_predictive_brake_pre_intercept_deg = math.nan
        lateral_predictive_brake_intercept_deg = math.nan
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
        final_axis_heading_crab_correction_deg = 0.0
        heading_error_for_final_axis_deg = heading_error_for_course_hold_deg
        if (
            self.config.final_axis_convergence_heading_crab_compensation_enabled
            and math.isfinite(heading_error_for_final_axis_deg)
            and math.isfinite(crosswind_mps_for_guidance)
        ):
            final_axis_airspeed_mps = state.indicated_airspeed_mps
            if not math.isfinite(final_axis_airspeed_mps) or abs(final_axis_airspeed_mps) <= 1.0:
                final_axis_airspeed_mps = state.ground_speed_mps
            if math.isfinite(final_axis_airspeed_mps) and abs(final_axis_airspeed_mps) > 1.0:
                final_axis_heading_crab_correction_deg = math.degrees(
                    math.asin(
                        clamp(
                            crosswind_mps_for_guidance / abs(final_axis_airspeed_mps),
                            -0.95,
                            0.95,
                        )
                    )
                )
                heading_error_for_final_axis_deg = angle_diff_deg(
                    heading_error_for_final_axis_deg,
                    final_axis_heading_crab_correction_deg,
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
            and math.isfinite(heading_error_for_final_axis_deg)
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
                and abs(heading_error_for_final_axis_deg)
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
                and abs(heading_error_for_final_axis_deg)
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
                    or abs(heading_error_for_final_axis_deg)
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
            if (
                large_offset_lateral_active
                and not self.config.large_offset_lateral_final_axis_handoff_enabled
            ):
                final_axis_convergence_reason = "large_offset_active"
            elif (
                abs_lateral_m < self.config.final_axis_convergence_min_lateral_m
                and not final_axis_convergence_centerline_latched
            ):
                final_axis_convergence_reason = "small_lateral_gate"
            elif abs_lateral_m > self.config.final_axis_convergence_max_lateral_m:
                final_axis_convergence_reason = "lateral_gate"
            elif abs(heading_error_for_final_axis_deg) > self.config.final_axis_convergence_heading_error_deg:
                heading_gate_override_ready = (
                    self.config.final_axis_convergence_heading_gate_override_distance_m > 0.0
                    and state.distance_to_threshold_m
                    <= self.config.final_axis_convergence_heading_gate_override_distance_m
                    and abs_lateral_m
                    >= self.config.final_axis_convergence_heading_gate_override_min_lateral_m
                    and abs(heading_error_for_final_axis_deg)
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
                    and abs(heading_error_for_final_axis_deg)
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
            and math.isfinite(heading_error_for_final_axis_deg)
            and abs(heading_error_for_final_axis_deg)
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
            abs_crosswind_mps = (
                abs(crosswind_mps_for_guidance)
                if math.isfinite(crosswind_mps_for_guidance)
                else math.nan
            )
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
                                    (
                                        crosswind_mps_for_guidance
                                        if math.isfinite(crosswind_mps_for_guidance)
                                        else 0.0
                                    )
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
                        * (
                            crosswind_mps_for_guidance
                            if math.isfinite(crosswind_mps_for_guidance)
                            else 0.0
                        )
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
                geometric_wind_feedforward = (
                    self.config.drift_compensation_geometric_wind_feedforward_enabled
                    and geometric_lateral_active
                    and not final_axis_convergence_active
                    and math.isfinite(intercept_angle)
                    and math.isfinite(drift_compensation_crosswind_correction_deg)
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
                elif geometric_wind_feedforward:
                    drift_compensation_intercept_angle_deg = clamp(
                        intercept_angle + drift_compensation_crosswind_correction_deg,
                        -self.config.max_intercept_angle_deg,
                        self.config.max_intercept_angle_deg,
                    )
                    intercept_angle = drift_compensation_intercept_angle_deg
                    # The geometric term is a desired ground-track angle;
                    # crab is a body-heading feed-forward. Blending them
                    # would weaken both during a large-offset intercept.
                    lateral_guidance_source = "geometric_wind_feedforward"
                    drift_compensation_reason = "geometric_wind_feedforward"
                    drift_compensation_active = True
                    drift_compensation_geometric_wind_feedforward_active = True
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
                    * (
                        crosswind_mps_for_guidance
                        if math.isfinite(crosswind_mps_for_guidance)
                        else 0.0
                    )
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
        lateral_predictive_brake_ready = (
            self.config.lateral_predictive_brake_enabled
            and self.phase in {"INTERCEPT", "APPROACH"}
            and math.isfinite(state.distance_to_threshold_m)
            and self.config.lateral_predictive_brake_min_distance_m
            <= state.distance_to_threshold_m
            <= self.config.lateral_predictive_brake_max_distance_m
            and math.isfinite(final_lateral_error_m)
            and self.config.lateral_predictive_brake_min_lateral_m
            <= abs(final_lateral_error_m)
            <= self.config.lateral_predictive_brake_max_lateral_m
        )
        if lateral_predictive_brake_ready:
            lateral_predictive_brake_reason = "not_closing"
            lateral_predictive_brake_pre_intercept_deg = intercept_angle
            (
                lateral_predictive_brake_intercept_deg,
                lateral_predictive_brake_strength,
                lateral_predictive_brake_time_to_axis_s,
            ) = predictive_lateral_brake(
                intercept_angle,
                final_lateral_error_m,
                lateral_closure_rate_mps,
                geometric_lateral_sign=self.config.geometric_lateral_sign,
                horizon_s=self.config.lateral_predictive_brake_horizon_s,
                full_strength_time_s=self.config.lateral_predictive_brake_full_strength_time_s,
                max_brake_intercept_deg=self.config.lateral_predictive_brake_max_intercept_deg,
            )
            if lateral_predictive_brake_time_to_axis_s is None:
                lateral_predictive_brake_time_to_axis_s = math.nan
            elif lateral_predictive_brake_strength > 0.0:
                intercept_angle = lateral_predictive_brake_intercept_deg
                lateral_guidance_source = "predictive_lateral_brake"
                lateral_predictive_brake_active = True
                lateral_predictive_brake_reason = "active"
            else:
                lateral_predictive_brake_reason = "outside_horizon_or_already_braking"
        elif self.config.lateral_predictive_brake_enabled:
            lateral_predictive_brake_reason = "state_gate"
        target_heading_deg = (state.runway_heading_deg + intercept_angle) % 360.0
        target_heading_error_deg = angle_diff_deg(target_heading_deg, state.yaw_deg)
        self._last_lateral_target_heading_deg = target_heading_deg
        self._last_lateral_target_heading_error_deg = target_heading_error_deg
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
                "final_axis_convergence_heading_error_for_gate_deg": (
                    heading_error_for_final_axis_deg
                ),
                "final_axis_convergence_heading_crab_correction_deg": (
                    final_axis_heading_crab_correction_deg
                ),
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
                "unstable_heading_error_raw_deg": state.heading_error_deg,
                "unstable_heading_crab_correction_deg": unstable_heading_crab_correction_deg,
                "unstable_heading_error_effective_deg": unstable_heading_error_effective_deg,
                "crosswind_guidance_raw_mps": state.crosswind_mps,
                "crosswind_guidance_filtered_mps": crosswind_mps_for_guidance,
                "crosswind_guidance_filter_tau_s": self.config.drift_compensation_crosswind_filter_tau_s,
                "converging_lateral_recovery_active": float(converging_lateral_recovery_active),
                "converging_heading_target_recovery_active": float(
                    converging_heading_target_recovery_active
                ),
                "heading_target_recovery_error_deg": heading_target_recovery_error_deg,
                "heading_target_recovery_improvement_deg_s": (
                    heading_target_recovery_improvement_deg_s
                ),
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
                "geometric_profile_bias_m": geometric_profile_bias_m,
                "geometric_profile_final_bias_progress": geometric_profile_final_bias_progress,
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
                "drift_compensation_geometric_wind_feedforward_active": float(
                    drift_compensation_geometric_wind_feedforward_active
                ),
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
                "lateral_predictive_brake_active": float(lateral_predictive_brake_active),
                "lateral_predictive_brake_reason": lateral_predictive_brake_reason,
                "lateral_predictive_brake_time_to_axis_s": lateral_predictive_brake_time_to_axis_s,
                "lateral_predictive_brake_strength": lateral_predictive_brake_strength,
                "lateral_predictive_brake_pre_intercept_deg": lateral_predictive_brake_pre_intercept_deg,
                "lateral_predictive_brake_intercept_deg": lateral_predictive_brake_intercept_deg,
                "large_offset_lateral_active": float(large_offset_lateral_active),
                "large_offset_lateral_overshoot_active": float(large_offset_lateral_overshoot_active),
                "large_offset_lateral_initial_sign": self._large_offset_initial_sign,
                "large_offset_lateral_scale": large_offset_lateral_scale,
                "large_offset_lateral_lookahead_m": large_offset_lateral_lookahead_m,
                "lateral_roll_limit_deg": lateral_roll_limit_deg,
                    "phase_gate_localizer_signal_valid": float(localizer_signal_valid),
                    "phase_gate_physical_lateral_captured": float(
                        physical_lateral_capture_ok
                    ),
                "phase_gate_localizer_signal_captured": float(localizer_signal_captured),
                "phase_gate_target_heading_captured": float(target_heading_capture_ok),
                "phase_gate_target_heading_arm_deg": self.config.intercept_target_heading_arm_deg,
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
        pitch_before_system_id_deg = pitch_cmd_deg
        system_id_pitch_delta_deg, system_id_pitch_pulse_active, system_id_pitch_pulse_reason = (
            self._system_id_pitch_pulse(
                state,
                dt_s,
                valid_weight_on_wheels,
                pitch_before_system_id_deg,
                geometric_error_m_current=geometric_altitude_error_m,
                target_vs_mps_current=(
                    target_vs_mps if self.phase == "APPROACH" else None
                ),
            )
        )
        system_id_base_demand_held = False
        system_id_hold_window_active = self._system_id_pitch_pulse_hold_window_active
        system_id_direct_yoke_window_requested = bool(
            self.config.system_id_direct_yoke_pulse_enabled
            and (system_id_pitch_pulse_active or system_id_hold_window_active)
        )
        if (
            (system_id_pitch_pulse_active or system_id_hold_window_active)
            and math.isfinite(pitch_cmd_deg)
            and not system_id_direct_yoke_window_requested
        ):
            if self.config.system_id_pitch_pulse_hold_base_demand_enabled:
                if self._system_id_pitch_pulse_base_command_deg is None:
                    self._system_id_pitch_pulse_base_command_deg = pitch_before_system_id_deg
                pitch_cmd_deg = self._system_id_pitch_pulse_base_command_deg
                system_id_base_demand_held = True
            if system_id_pitch_pulse_active:
                pitch_cmd_deg += system_id_pitch_delta_deg
        self.last_guidance.update(
            {
                "system_id_pitch_pulse_enabled": float(
                    self.config.system_id_pitch_pulse_enabled
                ),
                "system_id_pitch_pulse_active": float(system_id_pitch_pulse_active),
                "system_id_pitch_pulse_reason": system_id_pitch_pulse_reason,
                "system_id_pitch_pulse_delta_deg": (
                    system_id_pitch_delta_deg if system_id_pitch_pulse_active else 0.0
                ),
                "system_id_pitch_pulse_stable_elapsed_s": (
                    self._system_id_pitch_pulse_stable_elapsed_s
                ),
                "system_id_pitch_pulse_elapsed_s": self._system_id_pitch_pulse_elapsed_s,
                "system_id_pitch_pulse_completed": float(
                    self._system_id_pitch_pulse_completed
                ),
                "pitch_pre_system_id_cmd_deg": pitch_before_system_id_deg,
                "system_id_pitch_pulse_hold_base_demand_enabled": float(
                    self.config.system_id_pitch_pulse_hold_base_demand_enabled
                ),
                "system_id_pitch_pulse_allow_approach": float(
                    self.config.system_id_pitch_pulse_allow_approach
                ),
                "system_id_pitch_pulse_arm_min_distance_m": (
                    self.config.system_id_pitch_pulse_min_distance_m
                ),
                "system_id_pitch_pulse_arm_max_distance_m": (
                    self.config.system_id_pitch_pulse_max_distance_m
                ),
                "system_id_pitch_pulse_stability_min_distance_m": (
                    self.config.system_id_pitch_pulse_stability_min_distance_m
                ),
                "system_id_pitch_pulse_stability_max_distance_m": (
                    self.config.system_id_pitch_pulse_stability_max_distance_m
                ),
                "system_id_pitch_pulse_stability_window_enabled": float(
                    self.config.system_id_pitch_pulse_stability_window_enabled
                ),
                "system_id_pitch_pulse_completion_min_distance_m": min(
                    self.config.system_id_pitch_pulse_min_distance_m,
                    max(0.0, self.config.system_id_pitch_pulse_completion_min_distance_m),
                ),
                "system_id_pitch_pulse_max_abs_glideslope_dots": (
                    self.config.system_id_pitch_pulse_max_abs_glideslope_dots
                ),
                "system_id_pitch_pulse_allow_intercept_altitude_hold": float(
                    self.config.system_id_pitch_pulse_allow_intercept_altitude_hold
                ),
                "system_id_pitch_pulse_base_demand_held": float(system_id_base_demand_held),
                "system_id_pitch_pulse_base_command_deg": self._system_id_pitch_pulse_base_command_deg,
                "system_id_pitch_pulse_experiment_stage": self._system_id_pitch_pulse_stage,
                "system_id_pitch_pulse_hold_window_active": float(system_id_hold_window_active),
                "system_id_pitch_pulse_hold_pre_elapsed_s": (
                    self._system_id_pitch_pulse_hold_pre_elapsed_s
                ),
                "system_id_pitch_pulse_hold_post_elapsed_s": (
                    self._system_id_pitch_pulse_hold_post_elapsed_s
                ),
                "system_id_pitch_pulse_hold_pre_s": self.config.system_id_pitch_pulse_hold_pre_s,
                "system_id_pitch_pulse_hold_post_s": self.config.system_id_pitch_pulse_hold_post_s,
                "system_id_pitch_pulse_base_tracking_error_deg": (
                    self._system_id_pitch_pulse_base_tracking_error_deg
                ),
                "system_id_pitch_pulse_max_abs_base_command_tracking_error_deg": (
                    self.config.system_id_pitch_pulse_max_abs_base_command_tracking_error_deg
                ),
                "system_id_pitch_pulse_require_quasi_stationary": float(
                    self.config.system_id_pitch_pulse_require_quasi_stationary
                ),
                "system_id_pitch_pulse_stationary_use_measured_vs": float(
                    self.config.system_id_pitch_pulse_stationary_use_measured_vs
                ),
                "system_id_pitch_pulse_target_vs_mps": self._system_id_pitch_pulse_target_vs_mps,
                "system_id_pitch_pulse_target_vs_error_mps": (
                    self._system_id_pitch_pulse_target_vs_error_mps
                ),
                "system_id_pitch_pulse_guidance_vs_error_mps": (
                    self._system_id_pitch_pulse_guidance_vs_error_mps
                ),
                "system_id_pitch_pulse_vertical_accel_mps2": (
                    self._system_id_pitch_pulse_vertical_accel_mps2
                ),
                "system_id_pitch_pulse_geometric_error_rate_mps": (
                    self._system_id_pitch_pulse_geometric_error_rate_mps
                ),
                "system_id_pitch_pulse_max_abs_target_vs_error_mps": (
                    self.config.system_id_pitch_pulse_max_abs_target_vs_error_mps
                ),
                "system_id_pitch_pulse_max_abs_vs_accel_mps2": (
                    self.config.system_id_pitch_pulse_max_abs_vs_accel_mps2
                ),
                "system_id_pitch_pulse_max_abs_geometric_error_rate_mps": (
                    self.config.system_id_pitch_pulse_max_abs_geometric_error_rate_mps
                ),
                "system_id_pitch_pulse_max_abs_pitch_rate_deg_s": (
                    self.config.system_id_pitch_pulse_max_abs_pitch_rate_deg_s
                ),
                "system_id_direct_yoke_pulse_enabled": float(
                    self.config.system_id_direct_yoke_pulse_enabled
                ),
                "system_id_direct_yoke_pulse_window_requested": float(
                    system_id_direct_yoke_window_requested
                ),
                "system_id_direct_yoke_pulse_amplitude_ratio": (
                    self.config.system_id_direct_yoke_pulse_amplitude_ratio
                ),
                "system_id_direct_yoke_pulse_max_abs_ratio": (
                    self.config.system_id_direct_yoke_pulse_max_abs_ratio
                ),
                "system_id_direct_yoke_base_ratio": self._system_id_direct_yoke_base_ratio,
            }
        )
        final_pitch_relax_active = self._final_pitch_relax_active(state, geometric_altitude_error_m)
        final_pitch_relax_rate_deg_s = self.config.max_pitch_command_rate_deg_s
        approach_pitch_rate_limit_active = (
            self.phase == "APPROACH"
            and math.isfinite(self.config.approach_max_pitch_command_rate_deg_s)
            and self.config.approach_max_pitch_command_rate_deg_s >= 0.0
        )
        if approach_pitch_rate_limit_active:
            final_pitch_relax_rate_deg_s = min(
                final_pitch_relax_rate_deg_s,
                self.config.approach_max_pitch_command_rate_deg_s,
            )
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
        if (
            bool(float(self.last_guidance.get("intercept_geometric_oversink_guard_active", 0.0)))
            and self.config.intercept_geometric_oversink_guard_pitch_rate_deg_s > 0.0
        ):
            # A safety floor that is slower than the ongoing nose-down command
            # arrives too late to prevent the sink it was meant to arrest.
            final_pitch_relax_rate_deg_s = max(
                final_pitch_relax_rate_deg_s,
                self.config.intercept_geometric_oversink_guard_pitch_rate_deg_s,
            )
        if (
            bool(float(self.last_guidance.get("approach_geometric_oversink_guard_active", 0.0)))
            and self.config.approach_geometric_oversink_guard_pitch_rate_deg_s > 0.0
        ):
            final_pitch_relax_rate_deg_s = max(
                final_pitch_relax_rate_deg_s,
                self.config.approach_geometric_oversink_guard_pitch_rate_deg_s,
            )
        high_path_recovery_nose_down_rate_active = False
        flare_pitch_recovery_rate_active = False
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
        if (
            self.phase == "FLARE"
            and self.config.flare_pitch_recovery_rate_deg_s > 0.0
            and self._last_pitch_cmd_deg is not None
            and math.isfinite(pitch_cmd_deg)
            and pitch_cmd_deg > self._last_pitch_cmd_deg
        ):
            # At flare entry, recover from the preceding descent command soon
            # enough to round out. This only accelerates a nose-up transition.
            final_pitch_relax_rate_deg_s = max(
                final_pitch_relax_rate_deg_s,
                self.config.flare_pitch_recovery_rate_deg_s,
            )
            flare_pitch_recovery_rate_active = True
        self.last_guidance["final_pitch_relax_active"] = float(final_pitch_relax_active)
        self.last_guidance["final_pitch_relax_rate_deg_s"] = final_pitch_relax_rate_deg_s
        self.last_guidance["approach_pitch_rate_limit_active"] = float(
            approach_pitch_rate_limit_active
        )
        self.last_guidance["flare_pitch_recovery_rate_active"] = float(flare_pitch_recovery_rate_active)
        self.last_guidance["flare_pitch_recovery_rate_deg_s"] = (
            self.config.flare_pitch_recovery_rate_deg_s if flare_pitch_recovery_rate_active else 0.0
        )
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
        (
            speed_target_mps,
            final_speed_schedule_active,
            final_speed_schedule_progress,
        ) = self._scheduled_speed_target_mps(state)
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
        self.last_guidance["speed_target_mps"] = speed_target_mps
        self.last_guidance["speed_error_mps"] = speed_error_mps
        self.last_guidance["speed_pid_output"] = speed_pid_output
        self.last_guidance["final_speed_schedule_active"] = float(final_speed_schedule_active)
        self.last_guidance["final_speed_schedule_progress"] = final_speed_schedule_progress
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

        system_id_energy_hold_window_active = bool(
            system_id_pitch_pulse_active
            or (
                self.config.system_id_energy_hold_include_pulse_hold_window
                and system_id_hold_window_active
            )
        )
        system_id_energy_hold_requested = False
        system_id_energy_hold_reason = "disabled"
        system_id_energy_hold_target = self.config.system_id_energy_hold_throttle_norm
        altitude_priority_throttle = clamp(
            self.config.altitude_priority_min_throttle,
            self.config.throttle_min,
            self.config.throttle_max,
        )
        system_id_energy_hold_altitude_priority_compatible = bool(
            altitude_priority
            and self.config.system_id_energy_hold_allow_altitude_priority_match
            and math.isfinite(system_id_energy_hold_target)
            and abs(
                clamp(
                    system_id_energy_hold_target,
                    self.config.throttle_min,
                    self.config.throttle_max,
                )
                - altitude_priority_throttle
            )
            <= 1e-9
        )
        if self.config.system_id_energy_hold_enabled:
            if not system_id_energy_hold_window_active:
                system_id_energy_hold_reason = "diagnostic_window_inactive"
            elif altitude_priority and not system_id_energy_hold_altitude_priority_compatible:
                system_id_energy_hold_reason = "altitude_priority"
            elif not math.isfinite(system_id_energy_hold_target):
                system_id_energy_hold_reason = "target_nonfinite"
            else:
                system_id_energy_hold_requested = True
                system_id_energy_hold_reason = (
                    "requested_altitude_priority_match"
                    if system_id_energy_hold_altitude_priority_compatible
                    else "requested"
                )
                throttle_cmd = clamp(
                    system_id_energy_hold_target,
                    self.config.throttle_min,
                    self.config.throttle_max,
                )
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
            and not bool(float(self.last_guidance.get("intercept_geometric_oversink_guard_active", 0.0)))
            and not bool(float(self.last_guidance.get("approach_geometric_oversink_guard_active", 0.0)))
        )
        energy_guard_reason = "off"
        if above_profile_energy_guard_active:
            above_profile_energy_guard_active, energy_guard_reason = self._above_profile_energy_guard_active(
                state,
                above_profile_energy_guard_error_m,
                energy_projected_error_m,
            )
        system_id_energy_hold_geometry_conflict_waived = False
        if (
            above_profile_energy_guard_active
            and self._system_id_energy_hold_may_waive_geometry_guard(
                state,
                geometric_altitude_error_m,
                diagnostic_window_active=system_id_energy_hold_window_active,
                energy_hold_requested=system_id_energy_hold_requested,
            )
        ):
            above_profile_energy_guard_active = False
            energy_guard_reason = "diagnostic_ils_centered_geometry_conflict_waived"
            system_id_energy_hold_geometry_conflict_waived = True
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
        self.last_guidance["system_id_energy_hold_geometry_conflict_waived"] = float(
            system_id_energy_hold_geometry_conflict_waived
        )
        self.last_guidance["system_id_energy_hold_geometric_conflict_m"] = (
            abs(geometric_altitude_error_m)
            if math.isfinite(geometric_altitude_error_m)
            else math.nan
        )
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
        system_id_energy_hold_delivered = bool(
            system_id_energy_hold_requested
            and not low_ias_guard_active
            and not above_profile_energy_guard_active
            and self.phase not in {"FLARE", "ROLLOUT"}
            and math.isfinite(throttle_cmd)
            and math.isfinite(system_id_energy_hold_target)
            and abs(throttle_cmd - clamp(
                system_id_energy_hold_target,
                self.config.throttle_min,
                self.config.throttle_max,
            )) <= 1e-9
            and math.isfinite(airbrake_cmd_mm)
            and abs(airbrake_cmd_mm) <= 1e-9
        )
        if system_id_energy_hold_requested and not system_id_energy_hold_delivered:
            system_id_energy_hold_reason = "safety_override"
        self.last_guidance["system_id_energy_hold_enabled"] = float(
            self.config.system_id_energy_hold_enabled
        )
        self.last_guidance["system_id_energy_hold_include_pulse_hold_window"] = float(
            self.config.system_id_energy_hold_include_pulse_hold_window
        )
        self.last_guidance["system_id_energy_hold_altitude_priority_compatible"] = float(
            system_id_energy_hold_altitude_priority_compatible
        )
        self.last_guidance["system_id_energy_hold_window_active"] = float(
            system_id_energy_hold_window_active
        )
        self.last_guidance["system_id_energy_hold_requested"] = float(system_id_energy_hold_requested)
        self.last_guidance["system_id_energy_hold_delivered"] = float(system_id_energy_hold_delivered)
        self.last_guidance["system_id_energy_hold_reason"] = system_id_energy_hold_reason
        self.last_guidance["system_id_energy_hold_target_throttle_norm"] = system_id_energy_hold_target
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

        observed_weak_engine: str | None = None
        observed_command_scale: float | None = None
        observed_active = False
        observed_reason = "not_configured"
        observed_source = "not_configured"
        if (
            self.config.engine_asymmetry_throttle_compensation_enabled
            and self.config.engine_asymmetry_weak_engine.strip().lower() == "auto"
            and self.phase in {"INTERCEPT", "APPROACH"}
        ):
            (
                observed_weak_engine,
                observed_command_scale,
                observed_active,
                observed_reason,
            ) = engine_asymmetry_fault_status_estimate(
                state.fault_flags,
                state.engine_left_status,
                state.engine_right_status,
                self.config,
            )
            if observed_active:
                observed_source = "fault_status"
            elif bool(state.fault_flags & FAULT_BITS["engine_asymmetry"]):
                (
                    observed_weak_engine,
                    observed_command_scale,
                    observed_active,
                    observed_reason,
                ) = self._engine_asymmetry_observer.update(
                    left_thrust_norm=state.engine_left_thrust_norm,
                    right_thrust_norm=state.engine_right_thrust_norm,
                    previous_left_command_norm=self._last_throttle_left_norm,
                    previous_right_command_norm=self._last_throttle_right_norm,
                )
                observed_source = "thrust_observer"

        throttle_left_norm, throttle_right_norm, engine_asymmetry_throttle_compensation_active, engine_asymmetry_throttle_compensation_reason = (
            engine_asymmetry_throttle_pair(
                throttle_cmd,
                self.config,
                active=self.phase in {"INTERCEPT", "APPROACH"},
                observed_weak_engine=observed_weak_engine,
                observed_command_scale=observed_command_scale,
            )
        )
        self._last_throttle_left_norm = throttle_left_norm
        self._last_throttle_right_norm = throttle_right_norm
        self.last_guidance["engine_asymmetry_throttle_compensation_active"] = float(
            engine_asymmetry_throttle_compensation_active
        )
        self.last_guidance["engine_asymmetry_throttle_compensation_reason"] = (
            engine_asymmetry_throttle_compensation_reason
        )
        self.last_guidance["throttle_left_norm"] = throttle_left_norm
        self.last_guidance["throttle_right_norm"] = throttle_right_norm
        self.last_guidance["engine_asymmetry_auto_observer_active"] = float(observed_active)
        self.last_guidance["engine_asymmetry_auto_observer_reason"] = observed_reason
        self.last_guidance["engine_asymmetry_auto_observer_source"] = observed_source
        self.last_guidance["engine_asymmetry_auto_observer_scale"] = (
            observed_command_scale if observed_command_scale is not None else math.nan
        )
        self.last_guidance["engine_asymmetry_auto_observer_observations"] = float(
            self._engine_asymmetry_observer.observations
        )

        control_mode = 1
        elevator_output = pitch_cmd_deg
        direct_yoke_final_guard_inhibited = False
        direct_yoke_pulse_applied = False
        direct_yoke_target_ratio = math.nan
        if system_id_direct_yoke_window_requested:
            direct_yoke_final_guard_inhibited = bool(
                low_ias_guard_active
                or bool(float(self.last_guidance.get("final_below_profile_guard_active", 0.0)))
                or bool(float(self.last_guidance.get("intercept_capture_sink_guard_active", 0.0)))
                or bool(float(self.last_guidance.get("intercept_geometric_oversink_guard_active", 0.0)))
                or bool(float(self.last_guidance.get("approach_geometric_oversink_guard_active", 0.0)))
            )
            base_ratio = self._system_id_direct_yoke_base_ratio
            max_ratio = clamp(self.config.system_id_direct_yoke_pulse_max_abs_ratio, 0.0, 0.10)
            if (
                not direct_yoke_final_guard_inhibited
                and base_ratio is not None
                and math.isfinite(base_ratio)
            ):
                direct_yoke_target_ratio = clamp(
                    base_ratio + (system_id_pitch_delta_deg if system_id_pitch_pulse_active else 0.0),
                    -max_ratio,
                    max_ratio,
                )
                elevator_output = direct_yoke_target_ratio
                control_mode = CONTROL_MODE_MANUAL_TEST
                direct_yoke_pulse_applied = True
        self.last_guidance.update(
            {
                "system_id_direct_yoke_pulse_applied": float(direct_yoke_pulse_applied),
                "system_id_direct_yoke_pulse_delta_ratio": (
                    system_id_pitch_delta_deg if direct_yoke_pulse_applied else 0.0
                ),
                # The manual-test path holds a sidestick-ratio baseline, not
                # the normal pitch-target demand.  Keep this distinct so the
                # system-identification analyzer can validate the real input.
                "system_id_direct_yoke_base_held": float(
                    system_id_direct_yoke_window_requested
                    and direct_yoke_pulse_applied
                    and not direct_yoke_final_guard_inhibited
                ),
                "system_id_direct_yoke_final_guard_inhibited": float(
                    direct_yoke_final_guard_inhibited
                ),
                "system_id_direct_yoke_target_ratio": direct_yoke_target_ratio,
                "system_id_direct_yoke_control_mode": control_mode,
            }
        )

        control_valid_mask = 0
        if math.isfinite(elevator_output):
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
            control_mode=control_mode,
            elevator_cmd_g=elevator_output,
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
                floor_target_pitch = state.pitch_deg + lead_deg
                floor_attitude_cap_deg = (
                    config.startup_command_stabilize_sink_pitch_floor_max_attitude_deg
                )
                if math.isfinite(floor_attitude_cap_deg):
                    floor_target_pitch = min(floor_target_pitch, floor_attitude_cap_deg)
                target_pitch = max(target_pitch, floor_target_pitch)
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


def _json_safe(value: Any) -> Any:
    """Make a strict JSON value without mutating the live controller state."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


MODE_WARNING_ABORT = 1 << 0
MODE_WARNING_GUIDANCE_INVALID = 1 << 1
MODE_WARNING_FAULT_ACTIVE = 1 << 2
MODE_WARNING_SPEED_OUT_OF_BAND = 1 << 3


def build_mode_indication(
    *,
    state: SimulatorState,
    command: ControlCommand | None,
    phase: str,
    config: ControllerConfig,
) -> ModeIndication:
    """Project the live approach state into the external mode protocol.

    The indication is intentionally observational: its values never feed back
    into the PID loop.  This lets an external stand monitor capture, tracking
    and quality without changing the frozen baseline command surface.
    """
    localizer_valid = math.isfinite(state.localizer_deviation_dots)
    glideslope_valid = math.isfinite(state.glideslope_deviation_dots)
    speed_valid = math.isfinite(state.indicated_airspeed_mps)
    lateral_valid = math.isfinite(state.lateral_deviation_m)
    heading_valid = math.isfinite(state.heading_error_deg)

    loc_capture = (
        localizer_valid
        and abs(state.localizer_deviation_dots) <= config.intercept_localizer_arm_dots
    )
    gs_capture = (
        glideslope_valid
        and abs(state.glideslope_deviation_dots) <= config.intercept_glideslope_arm_dots
    )
    final_phase = phase in {"APPROACH", "FLARE", "ROLLOUT"}
    loc_track = final_phase and localizer_valid and abs(state.localizer_deviation_dots) <= 0.5
    gs_track = final_phase and glideslope_valid and abs(state.glideslope_deviation_dots) <= 0.5
    speed_error_mps = (
        state.indicated_airspeed_mps - config.speed_target_mps
        if speed_valid and math.isfinite(config.speed_target_mps)
        else math.nan
    )

    warning_flags = 0
    if phase == "ABORT":
        warning_flags |= MODE_WARNING_ABORT
    if not (localizer_valid and glideslope_valid and speed_valid):
        warning_flags |= MODE_WARNING_GUIDANCE_INVALID
    if state.fault_flags:
        warning_flags |= MODE_WARNING_FAULT_ACTIVE
    if math.isfinite(speed_error_mps) and abs(speed_error_mps) > 5.14444:
        warning_flags |= MODE_WARNING_SPEED_OUT_OF_BAND

    return ModeIndication(
        mode_ii_ready=int(
            phase not in {"ABORT"}
            and localizer_valid
            and glideslope_valid
            and speed_valid
            and lateral_valid
            and heading_valid
        ),
        mode_loc_capture=int(loc_capture),
        mode_loc_track=int(loc_track),
        mode_gs_capture=int(gs_capture),
        mode_gs_track=int(gs_track),
        mode_flare=int(phase == "FLARE"),
        mode_align=int(phase == "INTERCEPT" and loc_capture),
        mode_rollout=int(phase == "ROLLOUT"),
        mode_taxi=0,
        mode_speed=int(speed_valid),
        mode_thrust=int(
            command is not None
            and math.isfinite(command.throttle_left_norm)
            and math.isfinite(command.throttle_right_norm)
        ),
        warning_flags=warning_flags,
        quality_lateral_error_m=state.lateral_deviation_m,
        quality_heading_error_deg=state.heading_error_deg,
        quality_speed_error_mps=speed_error_mps,
    )


def mode_indication_record(indication: ModeIndication) -> dict[str, Any]:
    """Return the mode message in the same field form used by JSONL logs."""
    return {
        name: getattr(indication, name)
        for name in indication.__dataclass_fields__
        if name != "FORMAT"
    }


def controller_tick_record(
    *,
    packet_sequence: int,
    state: SimulatorState,
    command: ControlCommand,
    controller: CascadedApproachController,
) -> dict[str, Any]:
    """Build one exact controller tick for offline identification and replay."""
    return _json_safe(
        {
            "schema_version": 1,
            "packet_sequence": packet_sequence,
            "sim_time_s": state.sim_time_s,
            "phase": controller.phase,
            "state": {
                name: getattr(state, name)
                for name in state.__dataclass_fields__
                if name != "FORMAT"
            },
            "command": {
                name: getattr(command, name)
                for name in command.__dataclass_fields__
                if name != "FORMAT"
            },
            "guidance": dict(controller.last_guidance),
            "mode_indication": mode_indication_record(
                build_mode_indication(
                    state=state,
                    command=command,
                    phase=controller.phase,
                    config=controller.config,
                )
            ),
        }
    )


def run_controller(
    config_path: str | Path,
    *,
    telemetry_jsonl: str | Path | None = None,
    stop_event: Event | None = None,
    log_to_console: bool = True,
) -> None:
    config = load_config(config_path)
    controller = CascadedApproachController(config)

    state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    state_sock.bind((config.state_bind_ip, config.state_bind_port))
    state_sock.settimeout(1.0)

    command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (config.command_target_ip, config.command_target_port)
    mode_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    mode_target = (config.mode_target_ip, config.mode_target_port)
    mode_sequence = (time.monotonic_ns() // 1_000_000) & 0xFFFFFFFF
    last_print_time = 0.0
    print_interval_s = 1.0 / max(config.console_rate_hz, 0.1)
    telemetry_writer = None
    if telemetry_jsonl is not None:
        telemetry_path = Path(telemetry_jsonl)
        telemetry_path.parent.mkdir(parents=True, exist_ok=True)
        telemetry_writer = telemetry_path.open("w", encoding="utf-8", buffering=1)
    startup_arm_distance_m = config.startup_command_arm_distance_m
    startup_commands_armed = startup_arm_distance_m is None
    startup_arm_tolerance_m = max(config.startup_command_arm_distance_tolerance_m, 0.0)
    startup_arm_hold_s = max(config.startup_command_arm_hold_s, 0.0)
    startup_command_inhibit_s = max(config.startup_command_inhibit_s, 0.0)
    startup_arm_seen_at: float | None = None
    startup_handoff_stable_at: float | None = None
    last_startup_command: ControlCommand | None = None

    if log_to_console:
        print(
            f"Listening for SimulatorStatePacket on {config.state_bind_ip}:{config.state_bind_port}; "
            f"commands {'enabled' if config.send_commands else 'disabled'} -> {target[0]}:{target[1]}; "
            f"mode indications {'enabled' if config.send_mode_indications else 'disabled'} -> "
            f"{mode_target[0]}:{mode_target[1]}"
        )

    def send_mode_indication(
        state: SimulatorState,
        command: ControlCommand | None,
        phase: str,
    ) -> None:
        nonlocal mode_sequence
        if not config.send_mode_indications:
            return
        mode_sequence = (mode_sequence + 1) & 0xFFFFFFFF
        indication = build_mode_indication(
            state=state,
            command=command,
            phase=phase,
            config=config,
        )
        mode_sock.sendto(
            pack_packet(
                MSG_MODE_INDICATION,
                indication.pack_payload(),
                mode_sequence,
                config.source_id,
            ),
            mode_target,
        )

    while stop_event is None or not stop_event.is_set():
        try:
            packet, addr = state_sock.recvfrom(2048)
            message_type, sequence, _source_id, packet_flags, payload = unpack_packet_with_flags(packet)
            if message_type != MSG_SIMULATOR_STATE:
                continue
            state = SimulatorState.from_payload(payload)
            state.fault_flags = packet_flags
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

                    if log_to_console and now - last_print_time >= print_interval_s:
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
                    send_mode_indication(state, startup_command, phase)
                    continue

                # Do not carry PID/phase memory from the aircraft state that
                # existed before the runner teleported to this scenario.
                controller = CascadedApproachController(config)
                if last_startup_command is not None:
                    controller.prime_startup_handoff(last_startup_command, state)
                startup_commands_armed = True
            command = controller.update(state)
            if telemetry_writer is not None:
                telemetry_writer.write(
                    json.dumps(
                        controller_tick_record(
                            packet_sequence=sequence,
                            state=state,
                            command=command,
                            controller=controller,
                        ),
                        ensure_ascii=False,
                        allow_nan=False,
                        separators=(",", ":"),
                    )
                    + "\n"
                )
            now = time.monotonic()
            if log_to_console and now - last_print_time >= print_interval_s:
                last_print_time = now
                print(
                    "seq={seq:06d} phase={phase} src={src} vdef={vdef:+.3f} hdef={hdef:+.3f} "
                    "pitch_cmd={pitch:+.3f} roll_cmd={roll:+.3f} rudder_cmd={rudder:+.3f} thr={thr:.2f} airbr={airbr:.1f} "
                    "sbr_cmd={sbr:.2f} abr={abr} "
                    "vg={vg} fg={fg:.0f} lig={lig:.0f} apc={apc:.0f} apct={apct:+.1f} "
                    "hpra={hpra:.0f} hpre={hpre:+.2f} hppa={hppa:+.2f} hprol={hprol:.0f} hprr={hprr:.0f} vbl={vbl:.0f} vblw={vblw:.2f} "
                    "ice={ice:+.1f}m ico={ico:+.1f}m icvs={icvs:+.1f} icvl={icvl:+.2f} icva={icva:+.2f} icvp={icvp:+.1f} icxd={icxd:+.1f} ivd={ivd:+.2f} icsg={icsg:.0f} isgp={isgp:+.2f} igosg={igosg:.0f} igose={igose:+.2f} igosr={igosr:+.2f} igosp={igosp:+.2f} igvg={igvg:.0f} igvr={igvr:+.2f} igvt={igvt:+.2f} igvl={igvl:.0f} igvo={igvo:+.2f} igve={igve:+.1f} igvs={igvs:.2f} igvh={igvh:.0f} igvc={igvc:.0f} siden={siden:.0f} sida={sida:.0f} sidr={sidr} sidp={sidp:+.2f} sids={sids:.1f} side={side:+.1f} sidc={sidc:.0f} "
                    "gssign={gssign:+.0f} gsgain={gsgain:.2f} gseff={gseff:.2f} gsea={gsea:.0f} gsae={gsae:.2f} gses={gses:.2f} gsefa={gsefa:.0f} gsef={gsef:+.3f} gseft={gseft:.2f} gserr={gserr:+.3f} gscorr={gscorr:+.2f} "
                    "gsvt={gsvt:+.2f} gsvils={gsvils:+.2f} gsvgeo={gsvgeo:+.2f} gsbc={gsbc:.2f} gsbe={gsbe:.2f} lpg={lpg:.0f} lpgp={lpgp:.2f} hpg={hpg:.0f} hpgp={hpgp:.2f} "
                    "vsi={vsi:.0f} vsie={vsie:+.2f} vsic={vsic:+.2f} "
                    "varaw={varaw:+.3f} vaf={vaf:+.3f} vad={vad:+.3f} praw={praw:+.3f} "
                    "agosg={agosg:.0f} agose={agose:+.2f} agosr={agosr:+.2f} agosp={agosp:+.2f} "
                    "rpd={rpd:.0f} rpe={rpe:+.0f}m rpt={rpt:+.1f} eg={eg} egr={egr:+.1f} egp={egp:+.0f}m "
                    "ref={ref:.0f}m gref={gref:.0f}m gerr={gerr:+.0f}m gpb={gpb:+.1f}m gpfp={gpfp:.2f} "
                    "lg={lg} li={li:+.1f} lti={lti:+.1f} gli={gli:+.1f} glk={glk:.0f} "
                    "dca={dca:.0f} dcr={dcr} dkg={dkg:.3f} dcl={dcl:+.2f} dcc={dcc:+.2f} dct={dct:+.2f} dci={dci:+.2f} "
                    "fch={fch:.0f} fchr={fchr} fchc={fchc:+.1f} fchb={fchb:.2f} "
                    "fax={fax:.0f} faxr={faxr} faxc={faxc:+.1f} faxb={faxb:.2f} faxp={faxp:+.1f} "
                    "faxlat={faxlat:+.1f} faxl={faxl:.0f} faxlr={faxlr} faxlc={faxlc:.0f} "
                    "faxcr={faxcr:+.2f} uhr={uhr:+.2f} uhc={uhc:+.2f} uhe={uhe:+.2f} "
                    "cwr={cwr:+.2f} cwf={cwf:+.2f} ucr={ucr:.0f} faxboost={faxboost:.0f} "
                    "fah={fah:.0f} fahr={fahr} fahc={fahc:+.1f} fahb={fahb:.2f} fahnc={fahnc:.0f} "
                    "fahx={fahx:.0f} fahxr={fahxr} fahxd={fahxd:+.1f} "
                    "fahp={fahp:.0f} fahpr={fahpr} fahpd={fahpd:+.1f} "
                    "flr={flr:.0f} flrs={flrs:.2f} fpr={fpr:.0f} frr={frr:.0f} frrr={frrr:.2f} flp={flp:+.2f} "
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
                        igosg=float(
                            controller.last_guidance.get(
                                "intercept_geometric_oversink_guard_active", 0.0
                            )
                        ),
                        igose=float(
                            controller.last_guidance.get(
                                "intercept_geometric_oversink_guard_excess_mps", math.nan
                            )
                        ),
                        igosr=float(
                            controller.last_guidance.get(
                                "intercept_geometric_oversink_guard_reference_vs_mps", math.nan
                            )
                        ),
                        igosp=float(
                            controller.last_guidance.get(
                                "intercept_geometric_oversink_guard_pitch_floor_deg", math.nan
                            )
                        ),
                        igvg=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_active", 0.0
                            )
                        ),
                        igvr=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_requested_vs_mps", math.nan
                            )
                        ),
                        igvt=float(
                            controller.last_guidance.get("geometric_target_vs_mps", math.nan)
                        ),
                        igvl=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_rate_limited", 0.0
                            )
                        ),
                        igvo=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_oversink_mps", math.nan
                            )
                        ),
                        igve=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_altitude_error_m", math.nan
                            )
                        ),
                        igvs=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_altitude_error_scale", math.nan
                            )
                        ),
                        igvh=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_hold_approach", 0.0
                            )
                        ),
                        igvc=float(
                            controller.last_guidance.get(
                                "intercept_geometric_vs_governor_vs_stable_for_approach", 0.0
                            )
                        ),
                        siden=float(controller.last_guidance.get("system_id_pitch_pulse_enabled", 0.0)),
                        sida=float(controller.last_guidance.get("system_id_pitch_pulse_active", 0.0)),
                        sidr=controller.last_guidance.get("system_id_pitch_pulse_reason", "disabled"),
                        sidp=float(controller.last_guidance.get("system_id_pitch_pulse_delta_deg", 0.0)),
                        sids=float(
                            controller.last_guidance.get(
                                "system_id_pitch_pulse_stable_elapsed_s", 0.0
                            )
                        ),
                        side=float(
                            controller.last_guidance.get("system_id_pitch_pulse_elapsed_s", 0.0)
                        ),
                        sidc=float(controller.last_guidance.get("system_id_pitch_pulse_completed", 0.0)),
                        gssign=float(controller.last_guidance.get("glideslope_vertical_sign", math.nan)),
                        gsgain=float(controller.last_guidance.get("glideslope_vs_error_gain_active", math.nan)),
                        gseff=float(controller.last_guidance.get("glideslope_vs_gain_effective", math.nan)),
                        gsea=float(
                            controller.last_guidance.get(
                                "glideslope_vs_gain_error_schedule_active", 0.0
                            )
                        ),
                        gsae=float(
                            controller.last_guidance.get(
                                "glideslope_vs_gain_error_abs_mps", math.nan
                            )
                        ),
                        gses=float(
                            controller.last_guidance.get(
                                "glideslope_vs_gain_error_scale", 1.0
                            )
                        ),
                        gsefa=float(
                            controller.last_guidance.get(
                                "glideslope_error_filter_active", 0.0
                            )
                        ),
                        gsef=float(
                            controller.last_guidance.get(
                                "glideslope_filtered_error_dots", math.nan
                            )
                        ),
                        gseft=float(
                            controller.last_guidance.get(
                                "glideslope_error_filter_tau_s", math.nan
                            )
                        ),
                        gserr=float(controller.last_guidance.get("glideslope_shaped_error_dots", math.nan)),
                        gscorr=float(controller.last_guidance.get("glideslope_vs_error_correction_mps", math.nan)),
                        gsvt=float(controller.last_guidance.get("glideslope_target_vs_mps", math.nan)),
                        gsvils=float(controller.last_guidance.get("glideslope_ils_target_vs_mps", math.nan)),
                        gsvgeo=float(controller.last_guidance.get("glideslope_geometric_target_vs_mps", math.nan)),
                        gsbc=float(controller.last_guidance.get("glideslope_ils_blend_configured", math.nan)),
                        gsbe=float(controller.last_guidance.get("glideslope_ils_blend_effective", math.nan)),
                        lpg=float(controller.last_guidance.get("low_path_geometry_blend_guard_active", 0.0)),
                        lpgp=float(controller.last_guidance.get("low_path_geometry_blend_guard_progress", 0.0)),
                        hpg=float(controller.last_guidance.get("high_path_geometry_blend_guard_active", 0.0)),
                        hpgp=float(controller.last_guidance.get("high_path_geometry_blend_guard_progress", 0.0)),
                        vsi=float(controller.last_guidance.get("approach_vs_integral_active", 0.0)),
                        vsie=float(controller.last_guidance.get("approach_vs_integral_error_m", 0.0)),
                        vsic=float(controller.last_guidance.get("approach_vs_integral_correction_deg", 0.0)),
                        varaw=float(controller.last_guidance.get("vertical_accel_raw_mps2", math.nan)),
                        vaf=float(controller.last_guidance.get("vertical_accel_filtered_mps2", math.nan)),
                        vad=float(controller.last_guidance.get("vertical_accel_damping_deg", math.nan)),
                        praw=float(controller.last_guidance.get("pitch_raw_cmd_deg", math.nan)),
                        agosg=float(
                            controller.last_guidance.get("approach_geometric_oversink_guard_active", 0.0)
                        ),
                        agose=float(
                            controller.last_guidance.get("approach_geometric_oversink_guard_excess_mps", math.nan)
                        ),
                        agosr=float(
                            controller.last_guidance.get("approach_geometric_oversink_guard_reference_vs_mps", math.nan)
                        ),
                        agosp=float(
                            controller.last_guidance.get("approach_geometric_oversink_guard_pitch_floor_deg", math.nan)
                        ),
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
                        gpb=float(controller.last_guidance.get("geometric_profile_bias_m", math.nan)),
                        gpfp=float(
                            controller.last_guidance.get("geometric_profile_final_bias_progress", math.nan)
                        ),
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
                        uhr=float(
                            controller.last_guidance.get(
                                "unstable_heading_error_raw_deg",
                                math.nan,
                            )
                        ),
                        uhc=float(
                            controller.last_guidance.get(
                                "unstable_heading_crab_correction_deg",
                                math.nan,
                            )
                        ),
                        uhe=float(
                            controller.last_guidance.get(
                                "unstable_heading_error_effective_deg",
                                math.nan,
                            )
                        ),
                        cwr=float(
                            controller.last_guidance.get(
                                "crosswind_guidance_raw_mps",
                                math.nan,
                            )
                        ),
                        cwf=float(
                            controller.last_guidance.get(
                                "crosswind_guidance_filtered_mps",
                                math.nan,
                            )
                        ),
                        ucr=float(
                            controller.last_guidance.get(
                                "converging_lateral_recovery_active",
                                0.0,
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
                        fahnc=float(
                            controller.last_guidance.get("final_axis_hold_near_centerline_active", 0.0)
                        ),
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
                        frr=float(controller.last_guidance.get("flare_pitch_recovery_rate_active", 0.0)),
                        frrr=float(controller.last_guidance.get("flare_pitch_recovery_rate_deg_s", 0.0)),
                        flp=float(controller.last_guidance.get("flare_min_pitch_command_deg", math.nan)),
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
            send_mode_indication(state, command, controller.phase)
        except KeyboardInterrupt:
            break
        except socket.timeout:
            if log_to_console:
                print("waiting for X-Plane telemetry...")
        except Exception as exc:
            if log_to_console:
                print(f"controller warning: {exc}")
    if telemetry_writer is not None:
        telemetry_writer.close()
    command_sock.close()
    mode_sock.close()
    state_sock.close()
