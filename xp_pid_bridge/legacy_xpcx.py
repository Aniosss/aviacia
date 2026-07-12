from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any

from .approach import KT_TO_MPS, angle_diff_deg, clamp
from .contracts import ApproachCommand, ApproachState, ReferenceState, ScenarioConfig
from .glideslope_controller import ControllerConfig
from .packets import ControlCommand, SimulatorState


@dataclass(slots=True)
class LegacyXpcxDiagnostics:
    localizer_captured: bool
    glideslope_ready: bool
    phase_gate_failed: tuple[str, ...]
    phase_gate_localizer_dots_ok: bool
    phase_gate_heading_ok: bool
    phase_gate_lateral_ok: bool
    phase_gate_distance_ok: bool
    phase_gate_glideslope_ok: bool
    altitude_error_m: float
    target_heading_deg: float
    target_heading_error_deg: float
    speed_feedback_mps: float
    speed_error_mps: float
    overspeed_mps: float
    flap_cmd: float

    def as_dict(self) -> dict[str, Any]:
        return {
            "localizer_captured": self.localizer_captured,
            "glideslope_ready": self.glideslope_ready,
            "phase_gate_failed": list(self.phase_gate_failed),
            "phase_gate_localizer_dots_ok": self.phase_gate_localizer_dots_ok,
            "phase_gate_heading_ok": self.phase_gate_heading_ok,
            "phase_gate_lateral_ok": self.phase_gate_lateral_ok,
            "phase_gate_distance_ok": self.phase_gate_distance_ok,
            "phase_gate_glideslope_ok": self.phase_gate_glideslope_ok,
            "altitude_error_m": self.altitude_error_m,
            "target_heading_deg": self.target_heading_deg,
            "target_heading_error_deg": self.target_heading_error_deg,
            "speed_feedback_mps": self.speed_feedback_mps,
            "speed_error_mps": self.speed_error_mps,
            "overspeed_mps": self.overspeed_mps,
            "flap_cmd": self.flap_cmd,
        }


@dataclass(slots=True)
class SmoothLateralDirector:
    heading_gain: float = 0.72
    roll_damping: float = 0.45
    roll_rate_damping: float = 0.18
    max_intercept_bank_deg: float = 9.0
    max_final_bank_deg: float = 6.0
    command_rate_limit_deg_s: float = 3.5
    lookahead_distance_ratio: float = 0.12
    lookahead_min_m: float = 1200.0
    lookahead_max_m: float = 4200.0
    localizer_blend_dots: float = 0.65
    runway_capture_lateral_m: float = 220.0
    approach_localizer_blend_dots: float = 1.20
    approach_runway_capture_lateral_m: float = 450.0
    approach_localizer_deg_per_dot: float = 16.0
    approach_localizer_max_correction_deg: float = 12.0
    approach_lateral_lookahead_m: float = 3000.0
    approach_lateral_max_correction_deg: float = 6.0
    approach_geometry_max_correction_deg: float = 8.0
    approach_course_taper_start_m: float = 8500.0
    approach_course_taper_end_m: float = 2500.0
    approach_path_following_enabled: bool = False
    approach_path_lookahead_ratio: float = 0.35
    approach_path_lookahead_min_m: float = 1200.0
    approach_path_lookahead_max_m: float = 4200.0
    approach_path_max_correction_deg: float = 7.0
    approach_path_lateral_sign: float = -1.0
    approach_path_localizer_trim_deg_per_dot: float = 1.0
    approach_path_localizer_trim_max_deg: float = 1.5
    approach_path_localizer_trim_sign: float = 1.0
    final_centerline_deadband_m: float = 4.0
    final_centerline_capture_distance_m: float = 6500.0
    final_lateral_lookahead_m: float = 3200.0
    final_lateral_max_correction_deg: float = 3.5
    course_blend_lateral_m: float = 260.0
    large_offset_capture_enabled: bool = False
    large_offset_capture_lateral_m: float = 900.0
    large_offset_release_lateral_m: float = 180.0
    large_offset_release_heading_error_deg: float = 6.0
    large_offset_release_localizer_dots: float = 0.45
    large_offset_lookahead_ratio: float = 0.18
    large_offset_lookahead_min_m: float = 1800.0
    large_offset_lookahead_max_m: float = 5200.0
    large_offset_max_correction_deg: float = 18.0
    large_offset_bank_scale: float = 0.80
    large_offset_overshoot_scale: float = 0.35
    intercept_lookahead_to_gate: bool = False
    align_capture_lateral_m: float = 70.0
    align_capture_localizer_dots: float = 0.20
    align_release_lateral_m: float = 180.0
    align_max_distance_m: float = math.inf
    align_localizer_deg_per_dot: float = 4.0
    align_max_correction_deg: float = 4.0
    align_lateral_lookahead_m: float = 6000.0
    align_max_lateral_correction_deg: float = 4.0
    _align_latched: bool = False
    _large_offset_latched: bool = False
    _large_offset_initial_sign: float = 0.0
    _last_roll_cmd_deg: float = 0.0
    _last_lateral_deviation_m: float | None = None
    _last_time_s: float | None = None

    def update(
        self,
        phase: str,
        state: ApproachState,
        legacy_roll_cmd_deg: float,
        config: ControllerConfig,
    ) -> tuple[float, dict[str, float | str]]:
        dt_s = 0.05
        if self._last_time_s is not None:
            dt_s = clamp(state.sim_time_s - self._last_time_s, 0.05, 1.5)
        self._last_time_s = state.sim_time_s

        large_offset_active = False
        large_offset_overshoot_active = False
        large_offset_scale = 1.0
        large_offset_lookahead_m = math.nan
        lateral_sign = 0.0
        if math.isfinite(state.lateral_deviation_m) and abs(state.lateral_deviation_m) > 1e-6:
            lateral_sign = math.copysign(1.0, state.lateral_deviation_m)
        runway_heading_error_deg = angle_diff_deg(state.runway_heading_deg, state.yaw_deg)
        localizer_abs = abs(state.localizer_deviation_dots) if math.isfinite(state.localizer_deviation_dots) else math.inf
        if (
            self.large_offset_capture_enabled
            and phase == "INTERCEPT"
            and math.isfinite(state.lateral_deviation_m)
        ):
            if abs(state.lateral_deviation_m) >= self.large_offset_capture_lateral_m:
                if not self._large_offset_latched:
                    self._large_offset_initial_sign = lateral_sign
                self._large_offset_latched = True
            release_ready = (
                abs(state.lateral_deviation_m) <= self.large_offset_release_lateral_m
                and abs(runway_heading_error_deg) <= self.large_offset_release_heading_error_deg
                and localizer_abs <= self.large_offset_release_localizer_dots
            )
            if release_ready:
                self._large_offset_latched = False
                self._large_offset_initial_sign = 0.0
            large_offset_active = self._large_offset_latched
            large_offset_overshoot_active = (
                large_offset_active
                and self._large_offset_initial_sign != 0.0
                and lateral_sign != 0.0
                and lateral_sign != self._large_offset_initial_sign
            )
            if large_offset_overshoot_active:
                large_offset_scale = clamp(self.large_offset_overshoot_scale, 0.05, 1.0)
        else:
            self._large_offset_latched = False
            self._large_offset_initial_sign = 0.0

        lookahead_ratio = self.lookahead_distance_ratio
        lookahead_min_m = self.lookahead_min_m
        lookahead_max_m = self.lookahead_max_m
        if large_offset_active:
            lookahead_ratio = self.large_offset_lookahead_ratio
            lookahead_min_m = self.large_offset_lookahead_min_m
            lookahead_max_m = self.large_offset_lookahead_max_m

        raw_lookahead_m = state.distance_to_threshold_m * lookahead_ratio
        lookahead_source = "distance_ratio"
        if (
            self.intercept_lookahead_to_gate
            and phase == "INTERCEPT"
            and not large_offset_active
            and math.isfinite(config.intercept_max_distance_m)
            and math.isfinite(state.distance_to_threshold_m)
            and state.distance_to_threshold_m > config.intercept_max_distance_m
        ):
            raw_lookahead_m = state.distance_to_threshold_m - config.intercept_max_distance_m
            lookahead_source = "final_entry_gate"
        lookahead_m = clamp(raw_lookahead_m, lookahead_min_m, lookahead_max_m)
        if large_offset_active:
            lookahead_source = "large_offset"
            large_offset_lookahead_m = lookahead_m
        geometric_limit_deg = config.max_intercept_angle_deg
        if large_offset_active:
            geometric_limit_deg = min(geometric_limit_deg, self.large_offset_max_correction_deg)
        if phase == "APPROACH":
            geometric_limit_deg = min(geometric_limit_deg, self.approach_geometry_max_correction_deg)
        geometric_intercept_deg = -math.degrees(math.atan2(state.lateral_deviation_m, lookahead_m))
        geometric_intercept_deg = clamp(geometric_intercept_deg, -geometric_limit_deg, geometric_limit_deg)
        geometric_intercept_deg *= large_offset_scale
        course_blend_weight = 1.0
        if (
            not large_offset_active
            and math.isfinite(state.lateral_deviation_m)
            and self.course_blend_lateral_m > 1.0
        ):
            course_blend_weight = clamp(abs(state.lateral_deviation_m) / self.course_blend_lateral_m, 0.0, 1.0)
            geometric_intercept_deg *= course_blend_weight
        geometric_target_heading_deg = (state.runway_heading_deg + geometric_intercept_deg) % 360.0
        guidance_source = "geometry" if course_blend_weight >= 0.999 else "geometry_course_blend"
        if large_offset_active:
            guidance_source = "large_offset_capture"
            if large_offset_overshoot_active:
                guidance_source = "large_offset_overshoot_damp"

        loc_good = (
            math.isfinite(state.localizer_deviation_dots)
            and abs(state.localizer_deviation_dots) <= self.localizer_blend_dots
            and abs(state.lateral_deviation_m) <= self.runway_capture_lateral_m
        )
        approach_loc_good = (
            phase == "APPROACH"
            and math.isfinite(state.localizer_deviation_dots)
            and math.isfinite(state.lateral_deviation_m)
            and abs(state.localizer_deviation_dots) <= self.approach_localizer_blend_dots
            and abs(state.lateral_deviation_m) <= self.approach_runway_capture_lateral_m
        )
        align_capture = (
            phase == "INTERCEPT"
            and math.isfinite(state.localizer_deviation_dots)
            and math.isfinite(state.lateral_deviation_m)
            and (
                not math.isfinite(self.align_max_distance_m)
                or not math.isfinite(state.distance_to_threshold_m)
                or state.distance_to_threshold_m <= self.align_max_distance_m
            )
            and abs(state.localizer_deviation_dots) <= self.align_capture_localizer_dots
            and abs(state.lateral_deviation_m) <= self.align_capture_lateral_m
        )
        if align_capture:
            self._align_latched = True
        if (
            phase != "INTERCEPT"
            or not math.isfinite(state.lateral_deviation_m)
            or abs(state.lateral_deviation_m) > self.align_release_lateral_m
            or (
                math.isfinite(self.align_max_distance_m)
                and math.isfinite(state.distance_to_threshold_m)
                and state.distance_to_threshold_m > self.align_max_distance_m
            )
        ):
            self._align_latched = False

        if phase == "INTERCEPT" and self._align_latched:
            loc_intercept_deg = 0.0
            if math.isfinite(state.localizer_deviation_dots):
                loc_intercept_deg = clamp(
                    self.align_localizer_deg_per_dot * state.localizer_deviation_dots,
                    -self.align_max_correction_deg,
                    self.align_max_correction_deg,
                )
            lateral_intercept_deg = 0.0
            if math.isfinite(state.lateral_deviation_m):
                lateral_intercept_deg = clamp(
                    -math.degrees(math.atan2(state.lateral_deviation_m, max(self.align_lateral_lookahead_m, 1.0))),
                    -self.align_max_lateral_correction_deg,
                    self.align_max_lateral_correction_deg,
                )
            target_heading_deg = (state.runway_heading_deg + loc_intercept_deg + lateral_intercept_deg) % 360.0
            guidance_source = "runway_align"
        elif phase == "APPROACH":
            loc_intercept_deg = 0.0
            lateral_intercept_deg = 0.0
            path_intercept_deg = 0.0
            path_localizer_trim_deg = 0.0
            path_lookahead_m = math.nan
            correction_weight = 1.0
            use_final_centerline = (
                math.isfinite(state.lateral_deviation_m)
                and abs(state.lateral_deviation_m) > self.final_centerline_deadband_m
                and (
                    not math.isfinite(state.distance_to_threshold_m)
                    or state.distance_to_threshold_m <= self.final_centerline_capture_distance_m
                )
            )
            if self.approach_path_following_enabled:
                raw_path_lookahead_m = (
                    state.distance_to_threshold_m * self.approach_path_lookahead_ratio
                    if math.isfinite(state.distance_to_threshold_m)
                    else self.approach_path_lookahead_max_m
                )
                path_lookahead_m = clamp(
                    raw_path_lookahead_m,
                    self.approach_path_lookahead_min_m,
                    self.approach_path_lookahead_max_m,
                )
                if math.isfinite(state.lateral_deviation_m):
                    path_intercept_deg = clamp(
                        self.approach_path_lateral_sign
                        * math.degrees(math.atan2(state.lateral_deviation_m, max(path_lookahead_m, 1.0))),
                        -self.approach_path_max_correction_deg,
                        self.approach_path_max_correction_deg,
                    )
                if math.isfinite(state.localizer_deviation_dots):
                    path_localizer_trim_deg = clamp(
                        self.approach_path_localizer_trim_sign
                        * self.approach_path_localizer_trim_deg_per_dot
                        * state.localizer_deviation_dots,
                        -self.approach_path_localizer_trim_max_deg,
                        self.approach_path_localizer_trim_max_deg,
                    )
                target_heading_deg = (
                    state.runway_heading_deg + path_intercept_deg + path_localizer_trim_deg
                ) % 360.0
                guidance_source = "path_following"
            elif use_final_centerline:
                lookahead_m = max(
                    self.final_lateral_lookahead_m,
                    state.distance_to_threshold_m * 0.25 if math.isfinite(state.distance_to_threshold_m) else 0.0,
                )
                lateral_intercept_deg = clamp(
                    math.degrees(math.atan2(-state.lateral_deviation_m, max(lookahead_m, 1.0))),
                    -self.final_lateral_max_correction_deg,
                    self.final_lateral_max_correction_deg,
                )
                target_heading_deg = (state.runway_heading_deg + lateral_intercept_deg) % 360.0
                guidance_source = "final_centerline"
            elif approach_loc_good:
                loc_intercept_deg = clamp(
                    self.approach_localizer_deg_per_dot * state.localizer_deviation_dots,
                    -self.approach_localizer_max_correction_deg,
                    self.approach_localizer_max_correction_deg,
                )
                if math.isfinite(state.lateral_deviation_m):
                    lateral_intercept_deg = clamp(
                        -math.degrees(math.atan2(state.lateral_deviation_m, max(self.approach_lateral_lookahead_m, 1.0))),
                        -self.approach_lateral_max_correction_deg,
                        self.approach_lateral_max_correction_deg,
                    )
                target_heading_deg = (state.runway_heading_deg + loc_intercept_deg + lateral_intercept_deg) % 360.0
                guidance_source = "localizer"
            else:
                target_heading_deg = geometric_target_heading_deg
        else:
            correction_weight = 1.0
            target_heading_deg = geometric_target_heading_deg

        heading_error_deg = angle_diff_deg(target_heading_deg, state.yaw_deg)
        max_bank = self.max_final_bank_deg if phase == "APPROACH" else self.max_intercept_bank_deg
        if large_offset_active:
            max_bank *= clamp(self.large_offset_bank_scale, 0.1, 1.0)
        if large_offset_overshoot_active:
            max_bank *= large_offset_scale
        raw_roll_cmd_deg = (
            self.heading_gain * heading_error_deg
            - self.roll_damping * state.roll_deg
            - self.roll_rate_damping * state.p_deg_s
        )
        raw_roll_cmd_deg = clamp(raw_roll_cmd_deg, -max_bank, max_bank)
        if abs(raw_roll_cmd_deg) < 0.25 and abs(heading_error_deg) < 0.6:
            raw_roll_cmd_deg = 0.0

        max_step = self.command_rate_limit_deg_s * dt_s
        roll_cmd_deg = clamp(
            raw_roll_cmd_deg,
            self._last_roll_cmd_deg - max_step,
            self._last_roll_cmd_deg + max_step,
        )
        self._last_roll_cmd_deg = roll_cmd_deg
        self._last_lateral_deviation_m = state.lateral_deviation_m if math.isfinite(state.lateral_deviation_m) else None
        return roll_cmd_deg, {
            "lateral_guidance_source": guidance_source,
            "lateral_target_heading_deg": target_heading_deg,
            "lateral_heading_error_deg": heading_error_deg,
            "geometric_target_heading_deg": geometric_target_heading_deg,
            "geometric_intercept_deg": geometric_intercept_deg,
            "geometric_limit_deg": geometric_limit_deg,
            "course_blend_weight": course_blend_weight,
            "lookahead_m": lookahead_m,
            "lookahead_source": lookahead_source,
            "large_offset_capture_active": 1.0 if large_offset_active else 0.0,
            "large_offset_overshoot_active": 1.0 if large_offset_overshoot_active else 0.0,
            "large_offset_initial_sign": self._large_offset_initial_sign,
            "large_offset_scale": large_offset_scale,
            "large_offset_lookahead_m": large_offset_lookahead_m,
            "approach_localizer_good": 1.0 if approach_loc_good else 0.0,
            "approach_course_correction_weight": correction_weight if phase == "APPROACH" and approach_loc_good else 1.0,
            "final_centerline_active": 1.0 if guidance_source == "final_centerline" else 0.0,
            "approach_path_following_active": 1.0 if guidance_source == "path_following" else 0.0,
            "approach_path_lookahead_m": path_lookahead_m if phase == "APPROACH" else math.nan,
            "approach_path_intercept_deg": path_intercept_deg if phase == "APPROACH" else 0.0,
            "approach_path_localizer_trim_deg": path_localizer_trim_deg if phase == "APPROACH" else 0.0,
            "lateral_align_latched": 1.0 if self._align_latched else 0.0,
            "lateral_align_localizer_correction_deg": loc_intercept_deg if phase == "INTERCEPT" and self._align_latched else 0.0,
            "lateral_align_lateral_correction_deg": lateral_intercept_deg if phase == "INTERCEPT" and self._align_latched else 0.0,
            "approach_lateral_correction_deg": lateral_intercept_deg if phase == "APPROACH" and approach_loc_good else 0.0,
            "legacy_roll_cmd_deg": legacy_roll_cmd_deg,
            "smooth_roll_raw_deg": raw_roll_cmd_deg,
            "smooth_roll_cmd_deg": roll_cmd_deg,
        }


def lateral_director_from_plugin_config(plugin_config: dict[str, Any]) -> SmoothLateralDirector:
    defaults = SmoothLateralDirector()
    return SmoothLateralDirector(
        heading_gain=float(plugin_config.get("smooth_lateral_heading_gain", SmoothLateralDirector.heading_gain)),
        roll_damping=float(plugin_config.get("smooth_lateral_roll_damping", SmoothLateralDirector.roll_damping)),
        roll_rate_damping=float(
            plugin_config.get("smooth_lateral_roll_rate_damping", SmoothLateralDirector.roll_rate_damping)
        ),
        max_intercept_bank_deg=float(
            plugin_config.get("smooth_lateral_max_intercept_bank_deg", SmoothLateralDirector.max_intercept_bank_deg)
        ),
        max_final_bank_deg=float(
            plugin_config.get("smooth_lateral_max_final_bank_deg", SmoothLateralDirector.max_final_bank_deg)
        ),
        command_rate_limit_deg_s=float(
            plugin_config.get("smooth_lateral_command_rate_limit_deg_s", SmoothLateralDirector.command_rate_limit_deg_s)
        ),
        lookahead_distance_ratio=float(
            plugin_config.get("smooth_lateral_lookahead_ratio", SmoothLateralDirector.lookahead_distance_ratio)
        ),
        lookahead_min_m=float(plugin_config.get("smooth_lateral_lookahead_min_m", SmoothLateralDirector.lookahead_min_m)),
        lookahead_max_m=float(plugin_config.get("smooth_lateral_lookahead_max_m", SmoothLateralDirector.lookahead_max_m)),
        localizer_blend_dots=float(
            plugin_config.get("smooth_lateral_localizer_blend_dots", SmoothLateralDirector.localizer_blend_dots)
        ),
        runway_capture_lateral_m=float(
            plugin_config.get("smooth_lateral_runway_capture_lateral_m", SmoothLateralDirector.runway_capture_lateral_m)
        ),
        approach_localizer_blend_dots=float(
            plugin_config.get(
                "smooth_lateral_approach_localizer_blend_dots",
                SmoothLateralDirector.approach_localizer_blend_dots,
            )
        ),
        approach_runway_capture_lateral_m=float(
            plugin_config.get(
                "smooth_lateral_approach_runway_capture_lateral_m",
                SmoothLateralDirector.approach_runway_capture_lateral_m,
            )
        ),
        approach_localizer_deg_per_dot=float(
            plugin_config.get(
                "smooth_lateral_approach_localizer_deg_per_dot",
                SmoothLateralDirector.approach_localizer_deg_per_dot,
            )
        ),
        approach_localizer_max_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_approach_localizer_max_correction_deg",
                SmoothLateralDirector.approach_localizer_max_correction_deg,
            )
        ),
        approach_lateral_lookahead_m=float(
            plugin_config.get(
                "smooth_lateral_approach_lateral_lookahead_m",
                SmoothLateralDirector.approach_lateral_lookahead_m,
            )
        ),
        approach_lateral_max_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_approach_lateral_max_correction_deg",
                SmoothLateralDirector.approach_lateral_max_correction_deg,
            )
        ),
        approach_geometry_max_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_approach_geometry_max_correction_deg",
                SmoothLateralDirector.approach_geometry_max_correction_deg,
            )
        ),
        approach_course_taper_start_m=float(
            plugin_config.get(
                "smooth_lateral_approach_course_taper_start_m",
                SmoothLateralDirector.approach_course_taper_start_m,
            )
        ),
        approach_course_taper_end_m=float(
            plugin_config.get(
                "smooth_lateral_approach_course_taper_end_m",
                SmoothLateralDirector.approach_course_taper_end_m,
            )
        ),
        approach_path_following_enabled=bool(
            plugin_config.get(
                "smooth_lateral_approach_path_following_enabled",
                SmoothLateralDirector.approach_path_following_enabled,
            )
        ),
        approach_path_lookahead_ratio=float(
            plugin_config.get(
                "smooth_lateral_approach_path_lookahead_ratio",
                SmoothLateralDirector.approach_path_lookahead_ratio,
            )
        ),
        approach_path_lookahead_min_m=float(
            plugin_config.get(
                "smooth_lateral_approach_path_lookahead_min_m",
                SmoothLateralDirector.approach_path_lookahead_min_m,
            )
        ),
        approach_path_lookahead_max_m=float(
            plugin_config.get(
                "smooth_lateral_approach_path_lookahead_max_m",
                SmoothLateralDirector.approach_path_lookahead_max_m,
            )
        ),
        approach_path_max_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_approach_path_max_correction_deg",
                SmoothLateralDirector.approach_path_max_correction_deg,
            )
        ),
        approach_path_lateral_sign=float(
            plugin_config.get(
                "smooth_lateral_approach_path_lateral_sign",
                SmoothLateralDirector.approach_path_lateral_sign,
            )
        ),
        approach_path_localizer_trim_deg_per_dot=float(
            plugin_config.get(
                "smooth_lateral_approach_path_localizer_trim_deg_per_dot",
                SmoothLateralDirector.approach_path_localizer_trim_deg_per_dot,
            )
        ),
        approach_path_localizer_trim_max_deg=float(
            plugin_config.get(
                "smooth_lateral_approach_path_localizer_trim_max_deg",
                SmoothLateralDirector.approach_path_localizer_trim_max_deg,
            )
        ),
        approach_path_localizer_trim_sign=float(
            plugin_config.get(
                "smooth_lateral_approach_path_localizer_trim_sign",
                SmoothLateralDirector.approach_path_localizer_trim_sign,
            )
        ),
        final_centerline_deadband_m=float(
            plugin_config.get(
                "smooth_lateral_final_centerline_deadband_m",
                SmoothLateralDirector.final_centerline_deadband_m,
            )
        ),
        final_centerline_capture_distance_m=float(
            plugin_config.get(
                "smooth_lateral_final_centerline_capture_distance_m",
                SmoothLateralDirector.final_centerline_capture_distance_m,
            )
        ),
        final_lateral_lookahead_m=float(
            plugin_config.get(
                "smooth_lateral_final_lateral_lookahead_m",
                SmoothLateralDirector.final_lateral_lookahead_m,
            )
        ),
        final_lateral_max_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_final_lateral_max_correction_deg",
                SmoothLateralDirector.final_lateral_max_correction_deg,
            )
        ),
        course_blend_lateral_m=float(
            plugin_config.get("smooth_lateral_course_blend_lateral_m", SmoothLateralDirector.course_blend_lateral_m)
        ),
        large_offset_capture_enabled=bool(
            plugin_config.get(
                "smooth_lateral_large_offset_capture_enabled",
                defaults.large_offset_capture_enabled,
            )
        ),
        large_offset_capture_lateral_m=float(
            plugin_config.get(
                "smooth_lateral_large_offset_capture_lateral_m",
                defaults.large_offset_capture_lateral_m,
            )
        ),
        large_offset_release_lateral_m=float(
            plugin_config.get(
                "smooth_lateral_large_offset_release_lateral_m",
                defaults.large_offset_release_lateral_m,
            )
        ),
        large_offset_release_heading_error_deg=float(
            plugin_config.get(
                "smooth_lateral_large_offset_release_heading_error_deg",
                defaults.large_offset_release_heading_error_deg,
            )
        ),
        large_offset_release_localizer_dots=float(
            plugin_config.get(
                "smooth_lateral_large_offset_release_localizer_dots",
                defaults.large_offset_release_localizer_dots,
            )
        ),
        large_offset_lookahead_ratio=float(
            plugin_config.get(
                "smooth_lateral_large_offset_lookahead_ratio",
                defaults.large_offset_lookahead_ratio,
            )
        ),
        large_offset_lookahead_min_m=float(
            plugin_config.get(
                "smooth_lateral_large_offset_lookahead_min_m",
                defaults.large_offset_lookahead_min_m,
            )
        ),
        large_offset_lookahead_max_m=float(
            plugin_config.get(
                "smooth_lateral_large_offset_lookahead_max_m",
                defaults.large_offset_lookahead_max_m,
            )
        ),
        large_offset_max_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_large_offset_max_correction_deg",
                defaults.large_offset_max_correction_deg,
            )
        ),
        large_offset_bank_scale=float(
            plugin_config.get(
                "smooth_lateral_large_offset_bank_scale",
                defaults.large_offset_bank_scale,
            )
        ),
        large_offset_overshoot_scale=float(
            plugin_config.get(
                "smooth_lateral_large_offset_overshoot_scale",
                defaults.large_offset_overshoot_scale,
            )
        ),
        intercept_lookahead_to_gate=bool(
            plugin_config.get(
                "smooth_lateral_intercept_lookahead_to_gate",
                SmoothLateralDirector.intercept_lookahead_to_gate,
            )
        ),
        align_capture_lateral_m=float(
            plugin_config.get("smooth_lateral_align_capture_lateral_m", SmoothLateralDirector.align_capture_lateral_m)
        ),
        align_capture_localizer_dots=float(
            plugin_config.get(
                "smooth_lateral_align_capture_localizer_dots",
                SmoothLateralDirector.align_capture_localizer_dots,
            )
        ),
        align_release_lateral_m=float(
            plugin_config.get("smooth_lateral_align_release_lateral_m", SmoothLateralDirector.align_release_lateral_m)
        ),
        align_max_distance_m=float(
            plugin_config.get("smooth_lateral_align_max_distance_m", SmoothLateralDirector.align_max_distance_m)
        ),
        align_localizer_deg_per_dot=float(
            plugin_config.get("smooth_lateral_align_localizer_deg_per_dot", SmoothLateralDirector.align_localizer_deg_per_dot)
        ),
        align_max_correction_deg=float(
            plugin_config.get("smooth_lateral_align_max_correction_deg", SmoothLateralDirector.align_max_correction_deg)
        ),
        align_lateral_lookahead_m=float(
            plugin_config.get(
                "smooth_lateral_align_lateral_lookahead_m",
                SmoothLateralDirector.align_lateral_lookahead_m,
            )
        ),
        align_max_lateral_correction_deg=float(
            plugin_config.get(
                "smooth_lateral_align_max_lateral_correction_deg",
                SmoothLateralDirector.align_max_lateral_correction_deg,
            )
        ),
    )


@dataclass(slots=True)
class SmoothCommandDirector:
    max_pitch_command_rate_deg_s: float = 2.5
    max_throttle_rate_per_s: float = 0.08
    max_speedbrake_rate_per_s: float = 0.20
    _last_pitch_cmd_deg: float | None = None
    _last_throttle_norm: float | None = None
    _last_speedbrake_ratio: float | None = None
    _last_time_s: float | None = None

    def update(
        self,
        state: ApproachState,
        legacy_command: ControlCommand,
        approach_command: ApproachCommand,
        plugin_config: dict[str, Any],
    ) -> tuple[ControlCommand, ApproachCommand, dict[str, float]]:
        dt_s = 0.05
        if self._last_time_s is not None:
            dt_s = clamp(state.sim_time_s - self._last_time_s, 0.05, 1.5)
        self._last_time_s = state.sim_time_s

        max_pitch_rate = float(plugin_config.get("max_pitch_command_rate_deg_s", self.max_pitch_command_rate_deg_s))
        max_throttle_rate = float(plugin_config.get("max_throttle_rate_per_s", self.max_throttle_rate_per_s))
        max_speedbrake_rate = float(plugin_config.get("max_speedbrake_rate_per_s", self.max_speedbrake_rate_per_s))

        raw_pitch_cmd_deg = approach_command.pitch_cmd_deg
        previous_pitch_cmd_deg = (
            self._last_pitch_cmd_deg
            if self._last_pitch_cmd_deg is not None
            else state.pitch_deg
        )
        pitch_step = max(max_pitch_rate, 0.1) * dt_s
        pitch_cmd_deg = clamp(raw_pitch_cmd_deg, previous_pitch_cmd_deg - pitch_step, previous_pitch_cmd_deg + pitch_step)

        raw_throttle_norm = approach_command.throttle_norm
        previous_throttle_norm = (
            self._last_throttle_norm
            if self._last_throttle_norm is not None
            else state.throttle_norm
        )
        throttle_step = max(max_throttle_rate, 0.01) * dt_s
        throttle_norm = clamp(raw_throttle_norm, previous_throttle_norm - throttle_step, previous_throttle_norm + throttle_step)

        raw_speedbrake_ratio = approach_command.speedbrake_ratio
        previous_speedbrake_ratio = (
            self._last_speedbrake_ratio
            if self._last_speedbrake_ratio is not None
            else state.speedbrake_ratio
        )
        speedbrake_step = max(max_speedbrake_rate, 0.01) * dt_s
        speedbrake_ratio = clamp(
            raw_speedbrake_ratio,
            previous_speedbrake_ratio - speedbrake_step,
            previous_speedbrake_ratio + speedbrake_step,
        )

        self._last_pitch_cmd_deg = pitch_cmd_deg
        self._last_throttle_norm = throttle_norm
        self._last_speedbrake_ratio = speedbrake_ratio

        smoothed_legacy = replace(
            legacy_command,
            elevator_cmd_g=pitch_cmd_deg,
            throttle_left_norm=throttle_norm,
            throttle_right_norm=throttle_norm,
            airbrake_cmd_mm=speedbrake_ratio * 55.0,
        )
        smoothed_approach = replace(
            approach_command,
            pitch_cmd_deg=pitch_cmd_deg,
            throttle_norm=throttle_norm,
            speedbrake_ratio=speedbrake_ratio,
        )
        return smoothed_legacy, smoothed_approach, {
            "smooth_raw_pitch_cmd_deg": raw_pitch_cmd_deg,
            "smooth_pitch_cmd_deg": pitch_cmd_deg,
            "smooth_raw_throttle_norm": raw_throttle_norm,
            "smooth_throttle_norm": throttle_norm,
            "smooth_raw_speedbrake_ratio": raw_speedbrake_ratio,
            "smooth_speedbrake_ratio": speedbrake_ratio,
            "smooth_pitch_command_rate_limit_deg_s": max_pitch_rate,
            "smooth_throttle_rate_limit_per_s": max_throttle_rate,
            "smooth_speedbrake_rate_limit_per_s": max_speedbrake_rate,
        }


def simulator_state_from_approach_state(state: ApproachState, scenario: ScenarioConfig) -> SimulatorState:
    wind_speed_mps = scenario.weather.wind_speed_kt * KT_TO_MPS
    wind_delta = math.radians(angle_diff_deg(scenario.weather.wind_dir_deg, scenario.approach.runway_heading_deg))
    return SimulatorState(
        sim_time_s=state.sim_time_s,
        flight_phase=0,
        weight_on_wheels=1 if state.radio_altitude_m <= 0.5 else 0,
        latitude_deg=state.latitude_deg,
        longitude_deg=state.longitude_deg,
        local_x_m=math.nan,
        local_y_m=math.nan,
        local_z_m=math.nan,
        radio_altitude_m=state.radio_altitude_m,
        baro_altitude_m=state.altitude_m,
        indicated_airspeed_mps=state.indicated_airspeed_mps,
        true_airspeed_mps=state.true_airspeed_mps,
        ground_speed_mps=state.ground_speed_mps,
        vertical_speed_mps=state.vertical_speed_mps,
        pitch_deg=state.pitch_deg,
        roll_deg=state.roll_deg,
        yaw_deg=state.yaw_deg,
        p_deg_s=state.p_deg_s,
        q_deg_s=state.q_deg_s,
        r_deg_s=state.r_deg_s,
        normal_accel_g=state.normal_accel_g,
        longitudinal_accel_mps2=math.nan,
        lateral_accel_mps2=math.nan,
        heading_error_deg=state.heading_error_deg,
        lateral_deviation_m=state.lateral_deviation_m,
        localizer_deviation_dots=state.localizer_deviation_dots,
        glideslope_deviation_dots=state.glideslope_deviation_dots,
        distance_to_threshold_m=state.distance_to_threshold_m,
        runway_heading_deg=state.runway_heading_deg,
        wind_dir_true_deg=scenario.weather.wind_dir_deg,
        wind_speed_mps=wind_speed_mps,
        crosswind_mps=wind_speed_mps * math.sin(wind_delta),
        headwind_mps=wind_speed_mps * math.cos(wind_delta),
    )


def legacy_phase_gate_diagnostics(sim_state: SimulatorState, config: ControllerConfig) -> dict[str, Any]:
    localizer_dots_ok = (
        math.isfinite(sim_state.localizer_deviation_dots)
        and abs(sim_state.localizer_deviation_dots) <= config.intercept_localizer_arm_dots
    )
    heading_ok = math.isfinite(sim_state.heading_error_deg) and abs(sim_state.heading_error_deg) <= config.intercept_heading_arm_deg
    lateral_ok = (
        not math.isfinite(config.intercept_lateral_arm_m)
        or not math.isfinite(sim_state.lateral_deviation_m)
        or abs(sim_state.lateral_deviation_m) <= config.intercept_lateral_arm_m
    )
    distance_ok = (
        not math.isfinite(config.intercept_max_distance_m)
        or not math.isfinite(sim_state.distance_to_threshold_m)
        or sim_state.distance_to_threshold_m <= config.intercept_max_distance_m
    )
    glideslope_ok = (
        math.isfinite(sim_state.glideslope_deviation_dots)
        and abs(sim_state.glideslope_deviation_dots) <= config.intercept_glideslope_arm_dots
    )
    localizer_captured = localizer_dots_ok and heading_ok and lateral_ok and distance_ok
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
        "localizer_captured": localizer_captured,
        "glideslope_ready": glideslope_ok,
        "failed": tuple(failed),
        "localizer_dots_ok": localizer_dots_ok,
        "heading_ok": heading_ok,
        "lateral_ok": lateral_ok,
        "distance_ok": distance_ok,
        "glideslope_ok": glideslope_ok,
    }


def legacy_phase_gates(sim_state: SimulatorState, config: ControllerConfig) -> tuple[bool, bool]:
    diagnostics = legacy_phase_gate_diagnostics(sim_state, config)
    localizer_captured = bool(diagnostics["localizer_captured"])
    glideslope_ready = bool(diagnostics["glideslope_ready"])
    return localizer_captured, glideslope_ready


def legacy_flaps_command(ias_mps: float, plugin_config: dict[str, Any]) -> float:
    if not plugin_config.get("managed_flaps", True):
        return math.nan
    schedule = plugin_config.get("managed_flaps_schedule", [])
    ias_kias = ias_mps / KT_TO_MPS
    for step in schedule:
        if ias_kias <= float(step.get("max_kias", 999.0)):
            return clamp(float(step.get("ratio", 0.0)), 0.0, 1.0)
    return 0.0


def managed_speed_target_mps(phase: str, state: ApproachState, plugin_config: dict[str, Any]) -> float:
    if not plugin_config.get("managed_speed_target", True):
        return math.nan
    vapp_mps = state.vapp_mps
    if not math.isfinite(vapp_mps) or vapp_mps <= 0.0:
        fallback_kt = float(plugin_config.get("fallback_vapp_kt", 140.0))
        vapp_mps = fallback_kt * KT_TO_MPS

    final_additive_kt = float(plugin_config.get("final_speed_target_additive_kt", 0.0))
    intercept_additive_kt = float(plugin_config.get("intercept_speed_target_additive_kt", 10.0))
    intercept_limit_kt = float(plugin_config.get("intercept_speed_limit_kt", 160.0))
    final_distance_m = float(plugin_config.get("final_speed_distance_m", 6500.0))
    decel_start_m = max(final_distance_m + 1.0, float(plugin_config.get("speed_decel_start_m", 11000.0)))

    final_target_mps = vapp_mps + final_additive_kt * KT_TO_MPS
    intercept_target_mps = min(
        intercept_limit_kt * KT_TO_MPS,
        vapp_mps + intercept_additive_kt * KT_TO_MPS,
    )
    distance_m = state.distance_to_threshold_m
    if phase == "APPROACH" or not math.isfinite(distance_m) or distance_m <= final_distance_m:
        return final_target_mps
    if distance_m >= decel_start_m:
        return intercept_target_mps
    ratio = (distance_m - final_distance_m) / (decel_start_m - final_distance_m)
    return final_target_mps + ratio * (intercept_target_mps - final_target_mps)


def prefinal_vertical_reference_altitude_m(
    state: ApproachState,
    scenario: ScenarioConfig,
    plugin_config: dict[str, Any],
) -> tuple[float, dict[str, float | bool]]:
    if not plugin_config.get("managed_prefinal_vertical_profile", True):
        return state.reference_altitude_m, {
            "prefinal_vertical_profile_enabled": False,
            "prefinal_vertical_reference_altitude_m": state.reference_altitude_m,
            "prefinal_vertical_target_distance_m": state.distance_to_threshold_m,
            "prefinal_vertical_lookahead_m": 0.0,
        }

    distance_m = state.distance_to_threshold_m
    if not math.isfinite(distance_m):
        return state.reference_altitude_m, {
            "prefinal_vertical_profile_enabled": True,
            "prefinal_vertical_reference_altitude_m": state.reference_altitude_m,
            "prefinal_vertical_target_distance_m": distance_m,
            "prefinal_vertical_lookahead_m": math.nan,
        }

    speed_mps = state.ground_speed_mps
    if not math.isfinite(speed_mps) or speed_mps <= 1.0:
        speed_mps = state.indicated_airspeed_mps
    if not math.isfinite(speed_mps) or speed_mps <= 1.0:
        speed_mps = 75.0

    lookahead_s = float(plugin_config.get("prefinal_vertical_lookahead_s", 12.0))
    lookahead_min_m = float(plugin_config.get("prefinal_vertical_lookahead_min_m", 350.0))
    lookahead_max_m = float(plugin_config.get("prefinal_vertical_lookahead_max_m", 1400.0))
    lookahead_m = clamp(speed_mps * lookahead_s, max(0.0, lookahead_min_m), max(lookahead_min_m, lookahead_max_m))
    target_distance_m = max(0.0, distance_m - lookahead_m)
    offset_m = float(plugin_config.get("prefinal_vertical_offset_m", 0.0))
    reference_altitude_m = scenario.approach.reference_altitude_m(target_distance_m) + offset_m
    return reference_altitude_m, {
        "prefinal_vertical_profile_enabled": True,
        "prefinal_vertical_reference_altitude_m": reference_altitude_m,
        "prefinal_vertical_target_distance_m": target_distance_m,
        "prefinal_vertical_lookahead_m": lookahead_m,
    }


def reference_from_legacy(
    phase: str,
    approach_state: ApproachState,
    sim_state: SimulatorState,
    config: ControllerConfig,
    flap_cmd: float,
) -> tuple[ReferenceState, LegacyXpcxDiagnostics]:
    phase_gate = legacy_phase_gate_diagnostics(sim_state, config)
    localizer_captured = bool(phase_gate["localizer_captured"])
    glideslope_ready = bool(phase_gate["glideslope_ready"])
    intercept_angle = clamp(
        config.localizer_intercept_deg_per_dot * sim_state.localizer_deviation_dots,
        -config.max_intercept_angle_deg,
        config.max_intercept_angle_deg,
    )
    target_heading_deg = (sim_state.runway_heading_deg + intercept_angle) % 360.0
    target_heading_error_deg = angle_diff_deg(target_heading_deg, sim_state.yaw_deg)
    altitude_error_m = config.intercept_altitude_m - sim_state.baro_altitude_m
    speed_feedback_mps = (
        sim_state.indicated_airspeed_mps
        if math.isfinite(sim_state.indicated_airspeed_mps) and sim_state.indicated_airspeed_mps > 30.0
        else sim_state.ground_speed_mps
    )
    speed_error_mps = config.speed_target_mps - speed_feedback_mps
    reference_altitude_m = config.intercept_altitude_m if phase == "INTERCEPT" else approach_state.reference_altitude_m
    vertical_error_m = reference_altitude_m - approach_state.altitude_m
    diagnostics = LegacyXpcxDiagnostics(
        localizer_captured=localizer_captured,
        glideslope_ready=glideslope_ready,
        phase_gate_failed=tuple(phase_gate["failed"]),
        phase_gate_localizer_dots_ok=bool(phase_gate["localizer_dots_ok"]),
        phase_gate_heading_ok=bool(phase_gate["heading_ok"]),
        phase_gate_lateral_ok=bool(phase_gate["lateral_ok"]),
        phase_gate_distance_ok=bool(phase_gate["distance_ok"]),
        phase_gate_glideslope_ok=bool(phase_gate["glideslope_ok"]),
        altitude_error_m=altitude_error_m,
        target_heading_deg=target_heading_deg,
        target_heading_error_deg=target_heading_error_deg,
        speed_feedback_mps=speed_feedback_mps,
        speed_error_mps=speed_error_mps,
        overspeed_mps=speed_feedback_mps - config.speed_target_mps,
        flap_cmd=flap_cmd,
    )
    return (
        ReferenceState(
            phase=phase,
            target_heading_deg=target_heading_deg,
            reference_altitude_m=reference_altitude_m,
            vertical_error_m=vertical_error_m,
            lateral_error_m=-sim_state.lateral_deviation_m,
            vapp_mps=config.speed_target_mps,
            stabilized=phase == "APPROACH" and localizer_captured and glideslope_ready,
            abort_reason=None,
        ),
        diagnostics,
    )


def approach_command_from_legacy(
    command: ControlCommand,
    config: ControllerConfig,
    flap_cmd: float,
) -> ApproachCommand:
    throttle_values = [
        value
        for value in (command.throttle_left_norm, command.throttle_right_norm)
        if math.isfinite(value)
    ]
    throttle = sum(throttle_values) / len(throttle_values) if throttle_values else math.nan
    speedbrake_ratio = command.airbrake_cmd_mm / 55.0 if math.isfinite(command.airbrake_cmd_mm) else 0.0
    return ApproachCommand(
        pitch_cmd_deg=command.elevator_cmd_g if math.isfinite(command.elevator_cmd_g) else 0.0,
        roll_cmd_deg=command.aileron_cmd_deg if math.isfinite(command.aileron_cmd_deg) else 0.0,
        throttle_norm=clamp(throttle, config.throttle_min, config.throttle_max) if math.isfinite(throttle) else 0.0,
        speedbrake_ratio=clamp(speedbrake_ratio, 0.0, 1.0),
        gear_cmd=1,
        flaps_cmd=flap_cmd if math.isfinite(flap_cmd) else 0.0,
        autothrottle_override=True,
        valid=True,
        mode="legacy_xpcx",
    )
