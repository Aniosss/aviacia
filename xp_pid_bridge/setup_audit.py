from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any

from .approach import KT_TO_MPS, angle_diff_deg, clamp
from .contracts import ApproachState, ScenarioConfig, json_safe
from .glideslope_controller import ControllerConfig
from .legacy_xpcx import (
    lateral_director_from_plugin_config,
    legacy_phase_gate_diagnostics,
    legacy_phase_gates,
    managed_speed_target_mps,
    simulator_state_from_approach_state,
)


G_MPS2 = 9.80665
LOCALIZER_DEG_PER_DOT_ESTIMATE = 2.0


@dataclass(slots=True)
class ApproachSetupAudit:
    scenario_name: str
    spawn_distance_m: float
    spawn_lateral_deviation_m: float
    spawn_heading_error_deg: float
    spawn_altitude_m: float
    spawn_vapp_kt: float
    spawn_ias_kt: float
    intercept_max_distance_m: float
    intercept_lateral_arm_m: float
    intercept_heading_arm_deg: float
    intercept_localizer_arm_dots: float
    approach_arms_at_spawn: bool
    glideslope_ready_at_spawn: bool
    intercept_buffer_distance_m: float
    intercept_buffer_lateral_m: float
    far_speed_target_kt: float
    final_speed_target_kt: float
    intercept_prediction: dict[str, Any]
    pass_setup_gate: bool
    recommendations: list[str]

    def to_dict(self) -> dict[str, Any]:
        return json_safe(asdict(self))


def _scenario_heading_deg(scenario: ScenarioConfig) -> float:
    return (
        scenario.approach.runway_heading_deg
        - math.copysign(abs(scenario.intercept_angle_deg), scenario.lateral_offset_nm or 1.0)
    ) % 360.0


def _spawn_state(scenario: ScenarioConfig) -> ApproachState:
    lat, lon, alt_m = scenario.approach.spawn_position(
        scenario.spawn_distance_nm,
        scenario.lateral_offset_nm,
        scenario.altitude_error_m,
    )
    track = scenario.approach.track_errors(lat, lon, alt_m)
    heading = _scenario_heading_deg(scenario)
    flap_config = 6 if scenario.flaps_ratio >= 0.65 else 4 if scenario.flaps_ratio >= 0.4 else 2
    vapp_kt = scenario.vapp.estimate_kt(scenario.gross_weight_kg, flap_config, 0.0)
    return ApproachState(
        sim_time_s=0.0,
        latitude_deg=lat,
        longitude_deg=lon,
        altitude_m=alt_m,
        radio_altitude_m=max(0.0, alt_m - scenario.approach.runway_elevation_m),
        indicated_airspeed_mps=scenario.initial_speed_kt * KT_TO_MPS,
        true_airspeed_mps=scenario.initial_speed_kt * KT_TO_MPS,
        ground_speed_mps=scenario.initial_speed_kt * KT_TO_MPS,
        vertical_speed_mps=0.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        yaw_deg=heading,
        p_deg_s=0.0,
        q_deg_s=0.0,
        r_deg_s=0.0,
        normal_accel_g=1.0,
        localizer_deviation_dots=0.0,
        glideslope_deviation_dots=0.0,
        distance_to_threshold_m=track["distance_to_threshold_m"],
        lateral_deviation_m=track["lateral_deviation_m"],
        reference_altitude_m=track["reference_altitude_m"],
        vertical_error_m=track["vertical_error_m"],
        runway_heading_deg=scenario.approach.runway_heading_deg,
        heading_error_deg=angle_diff_deg(heading, scenario.approach.runway_heading_deg),
        gross_weight_kg=scenario.gross_weight_kg,
        fuel_total_kg=scenario.fuel_total_kg,
        flap_ratio=scenario.flaps_ratio,
        flap_config=flap_config,
        gear_down=scenario.gear_down,
        throttle_norm=scenario.settle_throttle_norm,
        speedbrake_ratio=scenario.speedbrake_ratio,
        stall_warning=False,
        overspeed_warning=False,
        vapp_mps=vapp_kt * KT_TO_MPS,
        vapp_kt=vapp_kt,
    )


def _estimated_localizer_dots(lateral_deviation_m: float, distance_to_threshold_m: float) -> float:
    if not math.isfinite(lateral_deviation_m) or not math.isfinite(distance_to_threshold_m):
        return math.nan
    angle_deg = math.degrees(math.atan2(lateral_deviation_m, max(distance_to_threshold_m, 1.0)))
    return angle_deg / LOCALIZER_DEG_PER_DOT_ESTIMATE


def predict_intercept_geometry(
    scenario: ScenarioConfig,
    config: ControllerConfig,
    plugin_config: dict[str, Any],
    dt_s: float = 0.5,
) -> dict[str, Any]:
    state = _spawn_state(scenario)
    state.localizer_deviation_dots = _estimated_localizer_dots(
        state.lateral_deviation_m, state.distance_to_threshold_m
    )
    state.glideslope_deviation_dots = 0.0
    director = lateral_director_from_plugin_config(plugin_config)
    speed_mps = managed_speed_target_mps("INTERCEPT", state, plugin_config)
    if not math.isfinite(speed_mps) or speed_mps <= 0.0:
        speed_mps = max(scenario.initial_speed_kt * KT_TO_MPS, 1.0)

    max_seconds = max(90.0, state.distance_to_threshold_m / max(speed_mps, 1.0) + 90.0)
    elapsed_s = 0.0
    records = 0
    gate_record: dict[str, Any] | None = None
    closest_record: dict[str, Any] | None = None
    closest_score = math.inf
    max_bank_deg = 0.0
    max_roll_rate_deg_s = 0.0
    previous_bank_deg = 0.0

    while elapsed_s <= max_seconds and state.distance_to_threshold_m > 80.0:
        sim_state = simulator_state_from_approach_state(state, scenario)
        gate = legacy_phase_gate_diagnostics(sim_state, config)
        failed = list(gate["failed"])
        score = (
            max(abs(state.lateral_deviation_m) - config.intercept_lateral_arm_m, 0.0) / max(config.intercept_lateral_arm_m, 1.0)
            + max(abs(state.heading_error_deg) - config.intercept_heading_arm_deg, 0.0)
            / max(config.intercept_heading_arm_deg, 1.0)
            + max(state.distance_to_threshold_m - config.intercept_max_distance_m, 0.0)
            / max(config.intercept_max_distance_m, 1.0)
        )
        snapshot = {
            "time_s": elapsed_s,
            "distance_to_threshold_m": state.distance_to_threshold_m,
            "lateral_deviation_m": state.lateral_deviation_m,
            "heading_error_deg": state.heading_error_deg,
            "localizer_deviation_dots": state.localizer_deviation_dots,
            "failed": failed,
        }
        if score < closest_score:
            closest_score = score
            closest_record = snapshot
        if bool(gate["localizer_captured"]) and bool(gate["glideslope_ready"]):
            gate_record = snapshot
            break

        roll_cmd_deg, _diag = director.update("INTERCEPT", state, 0.0, config)
        bank_deg = clamp(
            roll_cmd_deg,
            -float(plugin_config.get("smooth_lateral_max_intercept_bank_deg", 10.0)),
            float(plugin_config.get("smooth_lateral_max_intercept_bank_deg", 10.0)),
        )
        roll_rate_deg_s = (bank_deg - previous_bank_deg) / dt_s
        previous_bank_deg = bank_deg
        max_bank_deg = max(max_bank_deg, abs(bank_deg))
        max_roll_rate_deg_s = max(max_roll_rate_deg_s, abs(roll_rate_deg_s))

        turn_rate_deg_s = math.degrees(G_MPS2 * math.tan(math.radians(bank_deg)) / speed_mps)
        yaw_deg = (state.yaw_deg + turn_rate_deg_s * dt_s) % 360.0
        heading_error_deg = angle_diff_deg(yaw_deg, scenario.approach.runway_heading_deg)
        distance_to_threshold_m = max(0.0, state.distance_to_threshold_m - speed_mps * math.cos(math.radians(heading_error_deg)) * dt_s)
        lateral_deviation_m = state.lateral_deviation_m + speed_mps * math.sin(math.radians(heading_error_deg)) * dt_s
        state = ApproachState(
            **{
                **asdict(state),
                "sim_time_s": state.sim_time_s + dt_s,
                "yaw_deg": yaw_deg,
                "roll_deg": bank_deg,
                "p_deg_s": roll_rate_deg_s,
                "distance_to_threshold_m": distance_to_threshold_m,
                "lateral_deviation_m": lateral_deviation_m,
                "heading_error_deg": heading_error_deg,
                "localizer_deviation_dots": _estimated_localizer_dots(lateral_deviation_m, distance_to_threshold_m),
            }
        )
        elapsed_s += dt_s
        records += 1

    return json_safe(
        {
            "model": "point_mass_lateral_intercept_v1",
            "assumptions": [
                "constant managed intercept speed",
                "bank follows SmoothLateralDirector roll command",
                "glideslope validity assumed ready; prediction focuses on lateral/final-entry geometry",
                f"estimated localizer scale {LOCALIZER_DEG_PER_DOT_ESTIMATE:.1f} deg/dot",
            ],
            "speed_kt": speed_mps / KT_TO_MPS,
            "dt_s": dt_s,
            "records": records,
            "gate_reached": gate_record is not None,
            "gate_record": gate_record,
            "closest_record": closest_record,
            "max_bank_deg": max_bank_deg,
            "max_roll_rate_deg_s": max_roll_rate_deg_s,
            "passenger_smooth_bank_pass": max_bank_deg <= 10.0,
            "passenger_smooth_roll_rate_pass": max_roll_rate_deg_s <= 5.0,
        }
    )


def audit_legacy_xpcx_setup(
    scenario: ScenarioConfig,
    config: ControllerConfig,
    plugin_config: dict[str, Any],
) -> ApproachSetupAudit:
    state = _spawn_state(scenario)
    sim_state = simulator_state_from_approach_state(state, scenario)
    approach_arms_at_spawn, glideslope_ready_at_spawn = legacy_phase_gates(sim_state, config)
    far_speed_target_kt = managed_speed_target_mps("INTERCEPT", state, plugin_config) / KT_TO_MPS
    final_state = _spawn_state(scenario)
    final_state.distance_to_threshold_m = float(plugin_config.get("final_speed_distance_m", 6500.0))
    final_speed_target_kt = managed_speed_target_mps("APPROACH", final_state, plugin_config) / KT_TO_MPS

    intercept_buffer_distance_m = state.distance_to_threshold_m - config.intercept_max_distance_m
    intercept_buffer_lateral_m = abs(state.lateral_deviation_m) - config.intercept_lateral_arm_m
    intercept_prediction = predict_intercept_geometry(scenario, config, plugin_config)
    recommendations: list[str] = []
    if approach_arms_at_spawn:
        recommendations.append(
            "Final/APPROACH can arm immediately at spawn. Tighten intercept gates or spawn farther/off-axis enough for an intercept phase."
        )
    if not math.isfinite(config.intercept_max_distance_m):
        recommendations.append("intercept_max_distance_m is not finite; add a distance gate so GS tracking cannot start too far out.")
    elif intercept_buffer_distance_m < 1500.0:
        recommendations.append("Spawn has little distance buffer before final gate; spawn farther out for a calmer passenger-like intercept.")
    if not math.isfinite(config.intercept_lateral_arm_m):
        recommendations.append("intercept_lateral_arm_m is not finite; add a lateral gate so final tracking starts only near centerline.")
    elif intercept_buffer_lateral_m < 150.0:
        recommendations.append("Spawn lateral offset is close to the final-entry lateral gate; use a clearer intercept offset or stricter gate.")
    if abs(state.heading_error_deg) <= config.intercept_heading_arm_deg + 1.0:
        recommendations.append("Spawn heading is already near the final-entry heading gate; keep distance/lateral gates active.")
    if abs(scenario.initial_speed_kt - far_speed_target_kt) > 15.0:
        recommendations.append("Initial speed is far from managed intercept speed target; adjust spawn speed or speed schedule.")
    if abs(final_speed_target_kt - state.vapp_kt) > 1.0:
        recommendations.append("Final managed speed target is not VAPP; check final_speed_target_additive_kt.")
    if not intercept_prediction.get("gate_reached", False):
        closest = intercept_prediction.get("closest_record") or {}
        recommendations.append(
            "Offline intercept prediction does not reach final-entry gate. Spawn farther/shallower or tune "
            f"lateral lookahead; closest dist={closest.get('distance_to_threshold_m')}m "
            f"lat={closest.get('lateral_deviation_m')}m hdg={closest.get('heading_error_deg')}deg."
        )
    if not intercept_prediction.get("passenger_smooth_bank_pass", False):
        recommendations.append("Offline intercept prediction exceeds 10 deg bank; reduce intercept angle or lateral gain.")
    if not intercept_prediction.get("passenger_smooth_roll_rate_pass", False):
        recommendations.append("Offline intercept prediction exceeds 5 deg/s roll-rate; lower lateral command rate.")

    pass_setup_gate = (
        not approach_arms_at_spawn
        and math.isfinite(config.intercept_max_distance_m)
        and math.isfinite(config.intercept_lateral_arm_m)
        and intercept_buffer_distance_m >= 1500.0
        and intercept_buffer_lateral_m >= 150.0
        and abs(final_speed_target_kt - state.vapp_kt) <= 1.0
        and bool(intercept_prediction.get("gate_reached", False))
        and bool(intercept_prediction.get("passenger_smooth_bank_pass", False))
        and bool(intercept_prediction.get("passenger_smooth_roll_rate_pass", False))
    )
    if not recommendations:
        recommendations.append("Setup gate looks sane; next validation should be a live X-Plane run and generated report.md.")

    return ApproachSetupAudit(
        scenario_name=scenario.name,
        spawn_distance_m=state.distance_to_threshold_m,
        spawn_lateral_deviation_m=state.lateral_deviation_m,
        spawn_heading_error_deg=state.heading_error_deg,
        spawn_altitude_m=state.altitude_m,
        spawn_vapp_kt=state.vapp_kt,
        spawn_ias_kt=scenario.initial_speed_kt,
        intercept_max_distance_m=config.intercept_max_distance_m,
        intercept_lateral_arm_m=config.intercept_lateral_arm_m,
        intercept_heading_arm_deg=config.intercept_heading_arm_deg,
        intercept_localizer_arm_dots=config.intercept_localizer_arm_dots,
        approach_arms_at_spawn=approach_arms_at_spawn,
        glideslope_ready_at_spawn=glideslope_ready_at_spawn,
        intercept_buffer_distance_m=intercept_buffer_distance_m,
        intercept_buffer_lateral_m=intercept_buffer_lateral_m,
        far_speed_target_kt=far_speed_target_kt,
        final_speed_target_kt=final_speed_target_kt,
        intercept_prediction=intercept_prediction,
        pass_setup_gate=pass_setup_gate,
        recommendations=recommendations,
    )
