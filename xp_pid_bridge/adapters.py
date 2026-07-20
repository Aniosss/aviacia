from __future__ import annotations

import importlib
import datetime as dt
import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

from .approach import KT_TO_MPS, MPS_TO_KT, angle_diff_deg, clamp, local_tangent_offsets_m
from .contracts import ApproachCommand, ApproachState, FaultProfile, ScenarioConfig


DEFAULT_DREFS = {
    "latitude_deg": "sim/flightmodel/position/latitude",
    "longitude_deg": "sim/flightmodel/position/longitude",
    "altitude_m": "sim/flightmodel/position/elevation",
    "radio_altitude_ft": "sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot",
    "indicated_airspeed_kias": "sim/flightmodel/position/indicated_airspeed",
    "true_airspeed_mps": "sim/flightmodel2/position/true_airspeed",
    "ground_speed_mps": "sim/flightmodel/position/groundspeed",
    "vertical_speed_mps": "sim/flightmodel/position/vh_ind",
    "pitch_deg": "sim/flightmodel/position/true_theta",
    "roll_deg": "sim/flightmodel/position/true_phi",
    "yaw_deg": "sim/flightmodel/position/true_psi",
    "p_deg_s": "sim/flightmodel/position/P",
    "q_deg_s": "sim/flightmodel/position/Q",
    "r_deg_s": "sim/flightmodel/position/R",
    "normal_accel_g": "sim/flightmodel/forces/g_nrml",
    "alpha_deg": "sim/flightmodel/position/alpha",
    "hsi_hdef_dots": "sim/cockpit2/radios/indicators/hsi_hdef_dots_pilot",
    "hsi_vdef_dots": "sim/cockpit2/radios/indicators/hsi_vdef_dots_pilot",
    "nav1_hdef_dots": "sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot",
    "nav1_vdef_dots": "sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot",
    "hsi_flag_glideslope": "sim/cockpit2/radios/indicators/hsi_flag_glideslope_pilot",
    "nav1_flag_glideslope": "sim/cockpit2/radios/indicators/nav1_flag_glideslope",
    "nav1_cdi": "sim/cockpit/radios/nav1_CDI",
    "nav1_slope_deg": "sim/cockpit/radios/nav1_slope_degt",
    "hsi_dme_nm": "sim/cockpit2/radios/indicators/hsi_dme_distance_nm_pilot",
    "gross_weight_kg": "sim/cockpit2/radios/indicators/fms_gross_weight",
    "fuel_total_kg": "sim/flightmodel/weight/m_fuel_total",
    "flap_ratio": "sim/cockpit2/controls/flap_system_deploy_ratio",
    "flap_config": "sim/cockpit2/controls/flap_config",
    "gear_handle": "sim/cockpit/switches/gear_handle_status",
    "throttle_ratio_all": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "throttle_jet_rev_ratio_all": "sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all",
    "thrust_reverser_deploy_ratio_0": "sim/flightmodel2/engines/thrust_reverser_deploy_ratio[0]",
    "thrust_reverser_deploy_ratio_1": "sim/flightmodel2/engines/thrust_reverser_deploy_ratio[1]",
    "reverser_deployed": "sim/cockpit2/annunciators/reverser_deployed",
    "throttle_used_ratio": "sim/flightmodel2/engines/throttle_used_ratio",
    "throttle_used_ratio_0": "sim/flightmodel2/engines/throttle_used_ratio[0]",
    "throttle_used_ratio_1": "sim/flightmodel2/engines/throttle_used_ratio[1]",
    "engine_n1_percent": "sim/cockpit2/engine/indicators/N1_percent",
    "engine_n1_percent_0": "sim/cockpit2/engine/indicators/N1_percent[0]",
    "engine_n1_percent_1": "sim/cockpit2/engine/indicators/N1_percent[1]",
    "engine_running_0": "sim/flightmodel/engine/ENGN_running[0]",
    "engine_running_1": "sim/flightmodel/engine/ENGN_running[1]",
    "engine_burning_fuel_0": "sim/flightmodel2/engines/engine_is_burning_fuel[0]",
    "engine_burning_fuel_1": "sim/flightmodel2/engines/engine_is_burning_fuel[1]",
    "engine_thrust_n": "sim/cockpit2/engine/indicators/thrust_n",
    "engine_thrust_n_0": "sim/cockpit2/engine/indicators/thrust_n[0]",
    "engine_thrust_n_1": "sim/cockpit2/engine/indicators/thrust_n[1]",
    "autothrottle_on": "sim/cockpit2/autopilot/autothrottle_on",
    "autothrottle_arm": "sim/cockpit2/autopilot/autothrottle_arm",
    "speedbrake_ratio": "sim/cockpit2/controls/speedbrake_ratio",
    "stall_warning": "sim/cockpit2/annunciators/stall_warning",
    "stall_warning_flightmodel": "sim/flightmodel/failures/stallwarning",
    "overspeed_warning": "sim/flightmodel/failures/over_vne",
    "master_warning": "sim/cockpit/warnings/annunciators/master_warning",
    "master_caution": "sim/cockpit/warnings/annunciators/master_caution",
    "glideslope_warning": "sim/cockpit/warnings/annunciators/glideslope",
}


CONTROL_DREFS = {
    "nav1_freq_hz": "sim/cockpit/radios/nav1_freq_hz",
    "nav1_freq_hz_cockpit2": "sim/cockpit2/radios/actuators/nav1_frequency_hz",
    "nav1_left_frequency_hz": "sim/cockpit2/radios/actuators/nav1_left_frequency_hz",
    "nav1_right_frequency_hz": "sim/cockpit2/radios/actuators/nav1_right_frequency_hz",
    "nav1_obs_degm": "sim/cockpit/radios/nav1_obs_degm",
    "nav1_obs_degm2": "sim/cockpit/radios/nav1_obs_degm2",
    "nav1_obs_degt": "sim/cockpit/radios/nav1_obs_degt",
    "nav1_course_degm": "sim/cockpit/radios/nav1_course_degm",
    "nav1_course_degm2": "sim/cockpit/radios/nav1_course_degm2",
    "nav1_obs_deg_mag_pilot": "sim/cockpit2/radios/actuators/nav1_obs_deg_mag_pilot",
    "nav1_obs_deg_mag_copilot": "sim/cockpit2/radios/actuators/nav1_obs_deg_mag_copilot",
    "nav1_course_deg_mag_pilot": "sim/cockpit2/radios/actuators/nav1_course_deg_mag_pilot",
    "nav1_course_deg_mag_copilot": "sim/cockpit2/radios/actuators/nav1_course_deg_mag_copilot",
    "hsi_obs_deg_mag_pilot": "sim/cockpit2/radios/actuators/hsi_obs_deg_mag_pilot",
    "hsi_obs_deg_mag_copilot": "sim/cockpit2/radios/actuators/hsi_obs_deg_mag_copilot",
    "hsi_selector": "sim/cockpit/switches/HSI_selector",
    "hsi_selector2": "sim/cockpit/switches/HSI_selector2",
    "dme_mode": "sim/cockpit2/radios/actuators/DME_mode",
    "nav1_dme_hold": "sim/cockpit2/radios/actuators/nav_dme_hold[0]",
    "autopilot_heading": "sim/cockpit/autopilot/heading",
    "autopilot_heading_mag": "sim/cockpit/autopilot/heading_mag",
    "autopilot_airspeed": "sim/cockpit/autopilot/airspeed",
    "autothrottle_enabled": "sim/cockpit2/autopilot/autothrottle_enabled",
    "override_joystick": "sim/operation/override/override_joystick",
    "override_joystick_pitch": "sim/operation/override/override_joystick_pitch",
    "override_joystick_roll": "sim/operation/override/override_joystick_roll",
    "override_joystick_heading": "sim/operation/override/override_joystick_heading",
    "override_throttles": "sim/operation/override/override_throttles",
    "override_mixture": "sim/operation/override/override_mixture",
    "override_fuel_system": "sim/operation/override/override_fuel_system",
    "engine_thro_0": "sim/flightmodel/engine/ENGN_thro[0]",
    "engine_thro_1": "sim/flightmodel/engine/ENGN_thro[1]",
    "engine_thro_use_0": "sim/flightmodel/engine/ENGN_thro_use[0]",
    "engine_thro_use_1": "sim/flightmodel/engine/ENGN_thro_use[1]",
    "engine_mixture_0": "sim/flightmodel/engine/ENGN_mixt[0]",
    "engine_mixture_1": "sim/flightmodel/engine/ENGN_mixt[1]",
    "throttle_ratio_all": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "throttle_jet_rev_ratio_all": "sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all",
    "reverse_lockout_0": "sim/cockpit2/engine/actuators/reverse_lockout[0]",
    "reverse_lockout_1": "sim/cockpit2/engine/actuators/reverse_lockout[1]",
    "prop_mode_0": "sim/cockpit2/engine/actuators/prop_mode[0]",
    "prop_mode_1": "sim/cockpit2/engine/actuators/prop_mode[1]",
    "backup_throttle_0": "sim/cockpit2/engine/actuators/backup_throttle_ratio[0]",
    "backup_throttle_1": "sim/cockpit2/engine/actuators/backup_throttle_ratio[1]",
    "mixture_ratio_all": "sim/cockpit2/engine/actuators/mixture_ratio_all",
    "battery_on": "sim/cockpit/electrical/battery_on",
    "battery_0": "sim/cockpit2/electrical/battery_on[0]",
    "battery_1": "sim/cockpit2/electrical/battery_on[1]",
    "generator_0": "sim/cockpit2/electrical/generator_on[0]",
    "generator_1": "sim/cockpit2/electrical/generator_on[1]",
    "igniter_0": "sim/cockpit2/engine/actuators/igniter_on[0]",
    "igniter_1": "sim/cockpit2/engine/actuators/igniter_on[1]",
    "auto_ignite_0": "sim/cockpit2/engine/actuators/auto_ignite_on[0]",
    "auto_ignite_1": "sim/cockpit2/engine/actuators/auto_ignite_on[1]",
    "ignition_0": "sim/cockpit2/engine/actuators/ignition_on[0]",
    "ignition_1": "sim/cockpit2/engine/actuators/ignition_on[1]",
    "fuel_pump_0": "sim/cockpit2/engine/actuators/fuel_pump_on[0]",
    "fuel_pump_1": "sim/cockpit2/engine/actuators/fuel_pump_on[1]",
    "fuel_tank_selector": "sim/cockpit2/fuel/fuel_tank_selector",
    "fuel_tank_selector_left": "sim/cockpit2/fuel/fuel_tank_selector_left",
    "fuel_tank_selector_right": "sim/cockpit2/fuel/fuel_tank_selector_right",
    "fuel_crossfeed_selector": "sim/cockpit2/fuel/fuel_crossfeed_selector",
    "fuel_totalizer_init_kg": "sim/cockpit2/fuel/fuel_totalizer_init_kg",
    "fuel_totalizer_sum_kg": "sim/cockpit2/fuel/fuel_totalizer_sum_kg",
    "fuel_tank_0": "sim/flightmodel/weight/m_fuel[0]",
    "fuel_tank_1": "sim/flightmodel/weight/m_fuel[1]",
    "fuel_tank_2": "sim/flightmodel/weight/m_fuel[2]",
    "fuel_tank_3": "sim/flightmodel/weight/m_fuel[3]",
    "fuel_tank_4": "sim/flightmodel/weight/m_fuel[4]",
    "fuel_tank_5": "sim/flightmodel/weight/m_fuel[5]",
    "fuel_tank_6": "sim/flightmodel/weight/m_fuel[6]",
    "fuel_tank_7": "sim/flightmodel/weight/m_fuel[7]",
    "fuel_tank_8": "sim/flightmodel/weight/m_fuel[8]",
    "fuel_tank_pump_0": "sim/cockpit2/fuel/fuel_tank_pump_on[0]",
    "fuel_tank_pump_1": "sim/cockpit2/fuel/fuel_tank_pump_on[1]",
    "fuel_tank_pump_2": "sim/cockpit2/fuel/fuel_tank_pump_on[2]",
    "fuel_tank_pump_3": "sim/cockpit2/fuel/fuel_tank_pump_on[3]",
    "fuel_tank_pump_4": "sim/cockpit2/fuel/fuel_tank_pump_on[4]",
    "fuel_tank_pump_5": "sim/cockpit2/fuel/fuel_tank_pump_on[5]",
    "fuel_tank_pump_6": "sim/cockpit2/fuel/fuel_tank_pump_on[6]",
    "fuel_tank_pump_7": "sim/cockpit2/fuel/fuel_tank_pump_on[7]",
    "fuel_tank_pump_8": "sim/cockpit2/fuel/fuel_tank_pump_on[8]",
    "starter_fuel_flow_0": "sim/cockpit2/engine/actuators/starter_fuel_flow_ratio[0]",
    "starter_fuel_flow_1": "sim/cockpit2/engine/actuators/starter_fuel_flow_ratio[1]",
    "fuel_flow_before_mixture_0": "sim/flightmodel2/engines/has_fuel_flow_before_mixture[0]",
    "fuel_flow_before_mixture_1": "sim/flightmodel2/engines/has_fuel_flow_before_mixture[1]",
    "engine_running_0": "sim/flightmodel/engine/ENGN_running[0]",
    "engine_running_1": "sim/flightmodel/engine/ENGN_running[1]",
    "parkbrake": "sim/flightmodel/controls/parkbrake",
    "parking_brake_ratio": "sim/cockpit2/controls/parking_brake_ratio",
    "left_brake_ratio": "sim/cockpit2/controls/left_brake_ratio",
    "right_brake_ratio": "sim/cockpit2/controls/right_brake_ratio",
    "wheel_brake_ratio": "sim/cockpit2/controls/wheel_brake_ratio",
    "flap_handle_request_ratio": "sim/cockpit2/controls/flap_handle_request_ratio",
    "flap_request": "sim/flightmodel/controls/flaprqst",
    "flap_system_deploy_ratio": "sim/cockpit2/controls/flap_system_deploy_ratio",
    "flap1_deploy_ratio": "sim/flightmodel2/controls/flap1_deploy_ratio",
    "flap2_deploy_ratio": "sim/flightmodel2/controls/flap2_deploy_ratio",
    "slat1_deploy_ratio": "sim/flightmodel2/controls/slat1_deploy_ratio",
    "slat2_deploy_ratio": "sim/flightmodel2/controls/slat2_deploy_ratio",
    "speedbrake_ratio": "sim/cockpit2/controls/speedbrake_ratio",
    "override_planepath_0": "sim/operation/override/override_planepath[0]",
    "yoke_roll_ratio": "sim/cockpit2/controls/yoke_roll_ratio",
    "yoke_pitch_ratio": "sim/cockpit2/controls/yoke_pitch_ratio",
    "yoke_heading_ratio": "sim/cockpit2/controls/yoke_heading_ratio",
    "theta": "sim/flightmodel/position/theta",
    "phi": "sim/flightmodel/position/phi",
    "psi": "sim/flightmodel/position/psi",
    "local_vx": "sim/flightmodel/position/local_vx",
    "local_vy": "sim/flightmodel/position/local_vy",
    "local_vz": "sim/flightmodel/position/local_vz",
    "indicated_airspeed_kias": "sim/flightmodel/position/indicated_airspeed",
    "p_deg_s": "sim/flightmodel/position/P",
    "q_deg_s": "sim/flightmodel/position/Q",
    "r_deg_s": "sim/flightmodel/position/R",
}


FAULT_DREFS = {
    "stabilizer_bias": "sim/flightmodel/controls/hstab1_elv1def",
    "loc_invalid": "sim/operation/failures/rel_nav1",
    "gs_invalid": "sim/operation/failures/rel_gs",
    "engine_fail_left": "sim/operation/failures/rel_engfai0",
    "engine_fail_right": "sim/operation/failures/rel_engfai1",
}


@dataclass(slots=True)
class AdapterTiming:
    read_ms: float = 0.0
    write_ms: float = 0.0
    last_error: str | None = None


class SimulatorAdapter(ABC):
    timing: AdapterTiming

    @abstractmethod
    def read_state(self, scenario: ScenarioConfig) -> ApproachState:
        raise NotImplementedError

    @abstractmethod
    def apply_command(self, command: ApproachCommand) -> None:
        raise NotImplementedError

    @abstractmethod
    def load_scenario(self, scenario: ScenarioConfig) -> None:
        raise NotImplementedError

    @abstractmethod
    def inject_fault(self, faults: FaultProfile) -> None:
        raise NotImplementedError

    @abstractmethod
    def release_controls(self) -> None:
        raise NotImplementedError


def _first_scalar(value: Any, default: float = math.nan) -> float:
    if value is None:
        return default
    if isinstance(value, dict):
        return _first_scalar(value.get("value"), default)
    if isinstance(value, (list, tuple)):
        if not value:
            return default
        return _first_scalar(value[0], default)
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _import_xpcx_class() -> type:
    candidates = [
        ("XPlaneConnectX", "XPlaneConnectX"),
        ("xplaneconnectx", "XPlaneConnectX"),
        ("Python3.XPlaneConnectX", "XPlaneConnectX"),
    ]
    for module_name, class_name in candidates:
        try:
            module = importlib.import_module(module_name)
            return getattr(module, class_name)
        except (ImportError, AttributeError):
            continue
    raise ImportError(
        "XPlaneConnectX is not importable. Install/copy its Python3 client or pass an injected client."
    )


@dataclass
class XPlaneConnectXAdapter(SimulatorAdapter):
    ip: str = "127.0.0.1"
    port: int = 49000
    client: Any | None = None
    use_subscriptions: bool = True
    drefs: dict[str, str] = field(default_factory=lambda: dict(DEFAULT_DREFS))
    control_drefs: dict[str, str] = field(default_factory=lambda: dict(CONTROL_DREFS))
    timing: AdapterTiming = field(default_factory=AdapterTiming)
    _subscribed: bool = False
    _subscription_epoch: dt.datetime | None = None
    _active_faults: FaultProfile = field(default_factory=FaultProfile)
    _last_track: dict[str, float] | None = None
    _last_position: tuple[float, float] | None = None
    _last_track_time_s: float | None = None
    _last_hdef_dots: float = 0.0
    _last_vdef_dots: float = 0.0
    _last_normal_accel_g: float = 1.0
    _last_pitch_deg: float = 0.0
    _last_roll_deg: float = 0.0

    def __post_init__(self) -> None:
        if self.client is None:
            xpcx_class = _import_xpcx_class()
            self.client = xpcx_class(ip=self.ip, port=self.port)

    def subscribe(self) -> None:
        if not self.use_subscriptions:
            self.timing.last_error = "subscribeDREFs disabled; using synchronous getDREF fallback"
            return
        if self._subscribed or not hasattr(self.client, "subscribeDREFs"):
            return
        try:
            self.client.subscribeDREFs([(dref, 20) for dref in self.drefs.values()], timeout=4.0)
            self._subscribed = True
        except Exception as exc:
            self.timing.last_error = f"subscribeDREFs failed; falling back to getDREF(s): {exc}"
            self._subscribed = False

    def read_state(self, scenario: ScenarioConfig) -> ApproachState:
        start = time.monotonic()
        raw = self._read_drefs()
        now_s = time.monotonic()
        profile = scenario.approach
        lat = raw["latitude_deg"]
        lon = raw["longitude_deg"]
        altitude_m = raw["altitude_m"]
        track = profile.track_errors(lat, lon, altitude_m)

        hdef = self._stable_deflection_dots(raw, "hsi_hdef_dots", "nav1_hdef_dots", "_last_hdef_dots")
        vdef = self._stable_deflection_dots(raw, "hsi_vdef_dots", "nav1_vdef_dots", "_last_vdef_dots")
        normal_accel_g = self._stable_normal_accel_g(raw)
        pitch_deg = self._stable_attitude_deg(raw, "pitch_deg", "_last_pitch_deg", -30.0, 30.0)
        roll_deg = self._stable_attitude_deg(raw, "roll_deg", "_last_roll_deg", -45.0, 45.0)
        ias_mps = raw["indicated_airspeed_kias"] * KT_TO_MPS
        if (
            not math.isfinite(ias_mps)
            or not math.isfinite(raw["true_airspeed_mps"])
            or abs(ias_mps - raw["true_airspeed_mps"]) > 30.0
        ):
            ias_mps = raw["true_airspeed_mps"]
        dme_distance_m = raw["hsi_dme_nm"] * 1852.0 if math.isfinite(raw["hsi_dme_nm"]) else math.nan
        raw["hsi_dme_distance_m"] = dme_distance_m
        track = self._reject_position_spike(raw, track, profile, now_s)
        raw["geometric_distance_to_threshold_m"] = track["distance_to_threshold_m"]
        headwind_mps = scenario.weather.wind_speed_kt * KT_TO_MPS * math.cos(
            math.radians((scenario.weather.wind_dir_deg - profile.runway_heading_deg + 180.0) % 360.0 - 180.0)
        )
        flap_config = self._effective_flap_config(raw["flap_config"], raw["flap_ratio"])
        gross_weight_kg = raw["gross_weight_kg"]
        if not math.isfinite(gross_weight_kg) or gross_weight_kg <= 0.0:
            gross_weight_kg = scenario.gross_weight_kg
            raw["gross_weight_kg_effective"] = gross_weight_kg
        vapp_kt = scenario.vapp.estimate_kt(gross_weight_kg, flap_config, headwind_mps)
        self.timing.read_ms = (time.monotonic() - start) * 1000.0
        return ApproachState(
            sim_time_s=now_s,
            latitude_deg=lat,
            longitude_deg=lon,
            altitude_m=altitude_m,
            radio_altitude_m=raw["radio_altitude_ft"] * 0.3048,
            indicated_airspeed_mps=ias_mps,
            true_airspeed_mps=raw["true_airspeed_mps"],
            ground_speed_mps=raw["ground_speed_mps"],
            vertical_speed_mps=raw["vertical_speed_mps"],
            pitch_deg=pitch_deg,
            roll_deg=roll_deg,
            yaw_deg=raw["yaw_deg"],
            p_deg_s=raw["p_deg_s"],
            q_deg_s=raw["q_deg_s"],
            r_deg_s=raw["r_deg_s"],
            normal_accel_g=normal_accel_g,
            localizer_deviation_dots=hdef,
            glideslope_deviation_dots=vdef,
            distance_to_threshold_m=track["distance_to_threshold_m"],
            lateral_deviation_m=track["lateral_deviation_m"],
            reference_altitude_m=track["reference_altitude_m"],
            vertical_error_m=track["vertical_error_m"],
            runway_heading_deg=profile.runway_heading_deg,
            heading_error_deg=(raw["yaw_deg"] - profile.runway_heading_deg + 180.0) % 360.0 - 180.0,
            gross_weight_kg=gross_weight_kg,
            fuel_total_kg=raw["fuel_total_kg"],
            flap_ratio=raw["flap_ratio"],
            flap_config=flap_config,
            gear_down=raw["gear_handle"] >= 0.5,
            throttle_norm=raw["throttle_ratio_all"],
            speedbrake_ratio=raw["speedbrake_ratio"],
            stall_warning=raw["stall_warning"] > 0.5,
            overspeed_warning=raw["overspeed_warning"] > 0.5,
            vapp_mps=vapp_kt * KT_TO_MPS,
            vapp_kt=vapp_kt,
            fault_flags=scenario.faults.flags(),
            raw=raw,
        )

    def _stable_deflection_dots(
        self,
        raw: dict[str, float],
        primary_key: str,
        fallback_key: str,
        last_attr: str,
    ) -> float:
        raw[f"{primary_key}_spike_rejected"] = 0.0
        raw[f"{fallback_key}_spike_rejected"] = 0.0
        primary = raw.get(primary_key, math.nan)
        fallback = raw.get(fallback_key, math.nan)
        for key, value in ((primary_key, primary), (fallback_key, fallback)):
            if math.isfinite(value) and abs(value) <= 2.5:
                setattr(self, last_attr, value)
                return value
            if math.isfinite(value):
                raw[f"{key}_spike_rejected"] = 1.0
                raw[f"{key}_spike_original"] = value
        last_value = float(getattr(self, last_attr))
        return clamp(last_value, -2.5, 2.5)

    def _stable_normal_accel_g(self, raw: dict[str, float]) -> float:
        raw["normal_accel_spike_rejected"] = 0.0
        normal_accel_g = raw.get("normal_accel_g", math.nan)
        if math.isfinite(normal_accel_g) and -3.0 <= normal_accel_g <= 5.0:
            self._last_normal_accel_g = normal_accel_g
            return normal_accel_g
        raw["normal_accel_spike_rejected"] = 1.0
        raw["normal_accel_spike_original"] = normal_accel_g
        return self._last_normal_accel_g

    def _stable_attitude_deg(
        self,
        raw: dict[str, float],
        key: str,
        last_attr: str,
        min_deg: float,
        max_deg: float,
    ) -> float:
        flag_key = f"{key}_spike_rejected"
        raw[flag_key] = 0.0
        value = raw.get(key, math.nan)
        if math.isfinite(value) and min_deg <= value <= max_deg:
            setattr(self, last_attr, value)
            return value
        raw[flag_key] = 1.0
        raw[f"{key}_spike_original"] = value
        return float(getattr(self, last_attr))

    def _reject_position_spike(
        self,
        raw: dict[str, float],
        track: dict[str, float],
        profile: Any,
        now_s: float,
    ) -> dict[str, float]:
        lat = raw["latitude_deg"]
        lon = raw["longitude_deg"]
        raw["position_spike_rejected"] = 0.0
        if (
            self._last_position is not None
            and self._last_track is not None
            and self._last_track_time_s is not None
            and math.isfinite(lat)
            and math.isfinite(lon)
        ):
            last_lat, last_lon = self._last_position
            east_m, north_m = local_tangent_offsets_m(lat, lon, last_lat, last_lon)
            jump_m = math.hypot(east_m, north_m)
            dt_s = max(0.05, min(now_s - self._last_track_time_s, 3.0))
            speed_mps = raw.get("ground_speed_mps", math.nan)
            plausible_jump_m = max(3000.0, (speed_mps if math.isfinite(speed_mps) else 100.0) * dt_s * 8.0)
            dme_distance_m = raw.get("hsi_dme_distance_m", math.nan)
            dme_supports_previous_region = (
                math.isfinite(dme_distance_m)
                and math.isfinite(self._last_track.get("distance_to_threshold_m", math.nan))
                and abs(dme_distance_m - self._last_track["distance_to_threshold_m"]) <= 8000.0
            )
            if jump_m > plausible_jump_m and dme_supports_previous_region:
                distance_m = max(
                    0.0,
                    self._last_track["distance_to_threshold_m"]
                    - max(speed_mps if math.isfinite(speed_mps) else 0.0, 0.0) * dt_s,
                )
                lateral_m = self._last_track["lateral_deviation_m"]
                reference_altitude_m = profile.reference_altitude_m(distance_m)
                raw["position_spike_rejected"] = 1.0
                raw["position_spike_jump_m"] = jump_m
                raw["position_spike_original_latitude_deg"] = lat
                raw["position_spike_original_longitude_deg"] = lon
                track = {
                    "distance_to_threshold_m": distance_m,
                    "lateral_deviation_m": lateral_m,
                    "reference_altitude_m": reference_altitude_m,
                    "vertical_error_m": reference_altitude_m - raw["altitude_m"],
                }
            else:
                self._last_position = (lat, lon)
                self._last_track = dict(track)
                self._last_track_time_s = now_s
                return track

        if raw["position_spike_rejected"] == 0.0:
            self._last_position = (lat, lon)
        self._last_track = dict(track)
        self._last_track_time_s = now_s
        return track

    def _read_drefs(self) -> dict[str, float]:
        last_exc: Exception | None = None
        for attempt in range(3):
            try:
                return self._read_drefs_once()
            except (TimeoutError, OSError) as exc:
                last_exc = exc
                self.timing.last_error = f"XPCX DREF read retry {attempt + 1}/3 after {type(exc).__name__}: {exc}"
                time.sleep(0.05 * (attempt + 1))
        assert last_exc is not None
        raise last_exc

    def _read_drefs_once(self) -> dict[str, float]:
        names = list(self.drefs)
        refs = [self.drefs[name] for name in names]
        values: list[Any]
        if self._subscribed and hasattr(self.client, "current_dref_values") and self.client.current_dref_values:
            current = self.client.current_dref_values
            values = [
                self._fresh_subscription_value(current.get(ref, math.nan)) if isinstance(current, dict) else math.nan
                for ref in refs
            ]
            if hasattr(self.client, "getDREF") and any(_first_scalar(value, math.nan) != _first_scalar(value, math.nan) for value in values):
                values = [
                    self.client.getDREF(ref) if _first_scalar(value, math.nan) != _first_scalar(value, math.nan) else value
                    for ref, value in zip(refs, values)
                ]
        elif hasattr(self.client, "getDREFs"):
            values = self.client.getDREFs(refs)
        elif hasattr(self.client, "getDREF"):
            values = [self.client.getDREF(ref) for ref in refs]
        else:
            raise RuntimeError("XPlaneConnectX client does not expose getDREF(s)")
        return {name: _first_scalar(value) for name, value in zip(names, values)}

    def _read_drefs_sync(self) -> dict[str, float]:
        last_exc: Exception | None = None
        for attempt in range(3):
            try:
                return self._read_drefs_sync_once()
            except (TimeoutError, OSError) as exc:
                last_exc = exc
                self.timing.last_error = f"XPCX sync DREF read retry {attempt + 1}/3 after {type(exc).__name__}: {exc}"
                time.sleep(0.05 * (attempt + 1))
        assert last_exc is not None
        raise last_exc

    def _read_drefs_sync_once(self) -> dict[str, float]:
        names = list(self.drefs)
        refs = [self.drefs[name] for name in names]
        if hasattr(self.client, "getDREFs"):
            values = self.client.getDREFs(refs)
        elif hasattr(self.client, "getDREF"):
            values = [self.client.getDREF(ref) for ref in refs]
        else:
            raise RuntimeError("XPlaneConnectX client does not expose getDREF(s)")
        return {name: _first_scalar(value) for name, value in zip(names, values)}

    def _fresh_subscription_value(self, value: Any) -> Any:
        return value

    def _effective_flap_config(self, raw_flap_config: float, flap_ratio: float) -> int:
        if math.isfinite(raw_flap_config) and 0.0 <= raw_flap_config <= 7.0:
            return int(raw_flap_config)
        if math.isfinite(flap_ratio):
            if flap_ratio >= 0.9:
                return 7
            elif flap_ratio >= 0.65:
                return 6
            elif flap_ratio >= 0.4:
                return 4
            elif flap_ratio >= 0.15:
                return 2
            return 0
        return 0

    def apply_command(self, command: ApproachCommand) -> None:
        start = time.monotonic()
        control_effectiveness = 1.0
        if "control_degradation" in self._active_faults.enabled:
            control_effectiveness = max(0.0, min(1.0, self._active_faults.control_effectiveness))
        roll_effectiveness = control_effectiveness * max(0.0, min(1.0, self._active_faults.roll_effectiveness))
        pitch_effectiveness = control_effectiveness * max(0.0, min(1.0, self._active_faults.pitch_effectiveness))
        roll_cmd_deg = command.roll_cmd_deg * roll_effectiveness
        pitch_cmd_deg = command.pitch_cmd_deg * pitch_effectiveness
        if "stabilizer_bias" in self._active_faults.enabled:
            pitch_cmd_deg += self._active_faults.stabilizer_bias_deg
        if "stabilizer_jam" in self._active_faults.enabled:
            pitch_cmd_deg = self._active_faults.stabilizer_jam_position_deg
        self._send_dref("override_joystick", 1.0)
        self._send_dref("override_joystick_pitch", 1.0)
        self._send_dref("override_joystick_roll", 1.0)
        self._send_dref("override_joystick_heading", 1.0)
        if command.autothrottle_override:
            self._send_dref("autothrottle_enabled", -1.0)
            self._send_dref("override_throttles", 1.0)
        if hasattr(self.client, "sendCTRL"):
            self.client.sendCTRL(
                lat_control=roll_cmd_deg / 25.0,
                lon_control=pitch_cmd_deg / 15.0,
                rudder_control=0.0,
                throttle=0.0,
                gear=command.gear_cmd,
                flaps=command.flaps_cmd,
                speedbrakes=command.speedbrake_ratio,
                park_brake=0.0,
            )
        else:
            raise RuntimeError("XPlaneConnectX client does not expose sendCTRL")
        if command.autothrottle_override:
            self._apply_throttle(command.throttle_norm)
        self._set_flaps(command.flaps_cmd)
        self._send_dref("speedbrake_ratio", command.speedbrake_ratio)
        self.timing.write_ms = (time.monotonic() - start) * 1000.0

    def _apply_throttle(self, throttle_norm: float) -> None:
        throttle = max(0.0, min(1.0, throttle_norm))
        left_throttle = throttle
        right_throttle = throttle
        if "engine_asymmetry" in self._active_faults.enabled:
            ratio = max(0.0, 1.0 - self._active_faults.engine_asymmetry_ratio)
            if self._active_faults.engine_asymmetry_side == "right":
                right_throttle *= ratio
            else:
                left_throttle *= ratio
        left_throttle *= max(0.0, min(1.0, self._active_faults.engine_left_scale))
        right_throttle *= max(0.0, min(1.0, self._active_faults.engine_right_scale))
        if "engine_fail_left" in self._active_faults.enabled:
            left_throttle = 0.0
        if "engine_fail_right" in self._active_faults.enabled:
            right_throttle = 0.0
        aggregate = max(left_throttle, right_throttle)
        self._send_dref("throttle_ratio_all", aggregate)
        self._send_dref("throttle_jet_rev_ratio_all", aggregate)
        self._send_dref("reverse_lockout_0", 2.0)
        self._send_dref("reverse_lockout_1", 2.0)
        self._send_dref("prop_mode_0", 1.0)
        self._send_dref("prop_mode_1", 1.0)
        for name in ("engine_thro_0", "engine_thro_use_0", "backup_throttle_0"):
            self._send_dref(name, left_throttle)
        for name in ("engine_thro_1", "engine_thro_use_1", "backup_throttle_1"):
            self._send_dref(name, right_throttle)

    def _send_dref(self, name: str, value: float) -> None:
        ref = self.control_drefs.get(name)
        if ref is None:
            return
        if hasattr(self.client, "sendDREF"):
            self.client.sendDREF(ref, value)

    def load_scenario(self, scenario: ScenarioConfig) -> None:
        if scenario.require_engines_ready_before_load and not self._current_engines_are_ready(min_n1_percent=20.0):
            raise RuntimeError(
                "Scenario requires an already-running aircraft before replay load. "
                "Start/reload the A330 in X-Plane with both engines running, then run "
                "`python .\\scripts\\check_xpcx_ready.py` and retry when it prints READY."
            )
        lat, lon, alt_m, heading = self._scenario_pose(scenario)
        self._set_fuel(scenario.fuel_total_kg)
        if not self._current_engines_are_ready(min_n1_percent=20.0):
            self._recover_aircraft()
        if hasattr(self.client, "pauseSIM"):
            self.client.pauseSIM(True)
        self._subscription_epoch = dt.datetime.now()
        self._neutralize_controls(scenario.flaps_ratio, scenario.settle_throttle_norm)
        self._set_fuel(scenario.fuel_total_kg)
        self._tune_approach_nav(scenario, heading)
        self._place_aircraft(lat, lon, alt_m, heading, scenario.initial_speed_kt)
        self._set_flaps(scenario.flaps_ratio)
        self._force_flap_deploy(scenario.flaps_ratio)
        self._send_dref("speedbrake_ratio", scenario.speedbrake_ratio)
        self._apply_throttle(scenario.settle_throttle_norm)

        if hasattr(self.client, "pauseSIM") and scenario.settle_after_load_s > 0.0:
            self.client.pauseSIM(False)
            deadline = time.monotonic() + scenario.settle_after_load_s
            while time.monotonic() < deadline:
                self._neutralize_controls(scenario.flaps_ratio, scenario.settle_throttle_norm)
                self._set_fuel(scenario.fuel_total_kg)
                self._tune_approach_nav(scenario, heading)
                self._place_aircraft(lat, lon, alt_m, heading, scenario.initial_speed_kt)
                self._force_flap_deploy(scenario.flaps_ratio)
                self._send_dref("speedbrake_ratio", scenario.speedbrake_ratio)
                time.sleep(0.1)
            self.client.pauseSIM(True)
            self._place_aircraft(lat, lon, alt_m, heading, scenario.initial_speed_kt)
            self._force_flap_deploy(scenario.flaps_ratio)

        self._neutralize_controls(scenario.flaps_ratio, scenario.settle_throttle_norm)
        self._set_fuel(scenario.fuel_total_kg)
        self._force_flap_deploy(scenario.flaps_ratio)
        self._zero_rates()
        time.sleep(0.2)
        self._subscription_epoch = dt.datetime.now()
        if hasattr(self.client, "pauseSIM"):
            self.client.pauseSIM(False)
            for _ in range(5):
                self._place_aircraft(lat, lon, alt_m, heading, scenario.initial_speed_kt)
                self._neutralize_controls(scenario.flaps_ratio, scenario.settle_throttle_norm)
                self._set_fuel(scenario.fuel_total_kg)
                self._tune_approach_nav(scenario, heading)
                self._force_flap_deploy(scenario.flaps_ratio)
                self._zero_rates()
                time.sleep(0.05)
        for _ in range(5):
            self._place_aircraft(lat, lon, alt_m, heading, scenario.initial_speed_kt)
            self._neutralize_controls(scenario.flaps_ratio, scenario.settle_throttle_norm)
            self._set_fuel(scenario.fuel_total_kg)
            self._tune_approach_nav(scenario, heading)
            self._force_flap_deploy(scenario.flaps_ratio)
            self._zero_rates()
            time.sleep(0.05)
        if self._subscribed and hasattr(self.client, "_create_observation_requests"):
            self.client._create_observation_requests()
            time.sleep(0.2)
        self._ensure_engines_ready(scenario)
        self._verify_scenario_loaded(scenario, lat, lon, alt_m, heading)

    def _tune_approach_nav(self, scenario: ScenarioConfig, heading_deg: float) -> None:
        freq = float(scenario.approach.nav1_freq_hz_10khz)
        course = scenario.approach.runway_heading_deg % 360.0
        for name in (
            "nav1_freq_hz",
            "nav1_freq_hz_cockpit2",
            "nav1_left_frequency_hz",
            "nav1_right_frequency_hz",
        ):
            self._send_dref(name, freq)
        for name in (
            "nav1_obs_degm",
            "nav1_obs_degm2",
            "nav1_obs_degt",
            "nav1_course_degm",
            "nav1_course_degm2",
            "nav1_obs_deg_mag_pilot",
            "nav1_obs_deg_mag_copilot",
            "nav1_course_deg_mag_pilot",
            "nav1_course_deg_mag_copilot",
            "hsi_obs_deg_mag_pilot",
            "hsi_obs_deg_mag_copilot",
        ):
            self._send_dref(name, course)
        self._send_dref("hsi_selector", 0.0)
        self._send_dref("hsi_selector2", 0.0)
        self._send_dref("dme_mode", 0.0)
        self._send_dref("nav1_dme_hold", 0.0)
        self._send_dref("autopilot_heading", heading_deg % 360.0)
        self._send_dref("autopilot_heading_mag", heading_deg % 360.0)
        self._send_dref("autopilot_airspeed", scenario.initial_speed_kt)

    def _recover_aircraft(self) -> None:
        self._open_fuel_system()
        self._power_aircraft()
        self._send_dref("override_planepath_0", 0.0)
        if hasattr(self.client, "sendCMND"):
            self.client.sendCMND("sim/electrical/battery_1_on")
            self.client.sendCMND("sim/electrical/battery_2_on")
            self.client.sendCMND("sim/electrical/generator_1_on")
            self.client.sendCMND("sim/electrical/generator_2_on")
            self.client.sendCMND("sim/operation/fix_all_systems")
            self.client.sendCMND("sim/operation/quick_start")
            self.client.sendCMND("sim/operation/auto_start")
            self.client.sendCMND("sim/fuel/fuel_pumps_on")
            self.client.sendCMND("sim/engines/mixture_max")
            self.client.sendCMND("sim/starters/eng_mode_start")
            self.client.sendCMND("sim/engines/collective_idle_release")
            time.sleep(0.2)
            self.client.sendCMND("sim/starters/engage_starter_1")
            self.client.sendCMND("sim/starters/engage_starter_2")
        for name in ("fuel_pump_0", "fuel_pump_1"):
            self._send_dref(name, 1.0)
        for name in (
            "starter_fuel_flow_0",
            "starter_fuel_flow_1",
            "fuel_flow_before_mixture_0",
            "fuel_flow_before_mixture_1",
            "engine_running_0",
            "engine_running_1",
        ):
            self._send_dref(name, 1.0)
        self._send_dref("override_mixture", 1.0)
        self._send_dref("override_fuel_system", 1.0)
        self._send_dref("mixture_ratio_all", 1.0)
        self._send_dref("engine_mixture_0", 1.0)
        self._send_dref("engine_mixture_1", 1.0)
        for name in ("igniter_0", "igniter_1", "auto_ignite_0", "auto_ignite_1"):
            self._send_dref(name, 1.0)
        for name in ("ignition_0", "ignition_1"):
            self._send_dref(name, 3.0)
        self._release_brakes()
        if self._subscribed and hasattr(self.client, "_create_observation_requests"):
            self.client._create_observation_requests()

    def _power_aircraft(self) -> None:
        for name in ("battery_on", "battery_0", "battery_1", "generator_0", "generator_1"):
            self._send_dref(name, 1.0)

    def _set_fuel(self, fuel_total_kg: float) -> None:
        if not math.isfinite(fuel_total_kg) or fuel_total_kg <= 0.0:
            return
        self._open_fuel_system()
        target_kg = max(5000.0, fuel_total_kg)
        tank_weights = [0.0] * 9
        tank_weights[0] = target_kg * 0.38
        tank_weights[1] = target_kg * 0.24
        tank_weights[2] = target_kg * 0.38
        for index, value in enumerate(tank_weights):
            self._send_dref(f"fuel_tank_{index}", value)
        self._send_dref("fuel_totalizer_init_kg", target_kg)
        self._send_dref("fuel_totalizer_sum_kg", 0.0)

    def _open_fuel_system(self) -> None:
        self._power_aircraft()
        for name in ("fuel_tank_selector", "fuel_tank_selector_left", "fuel_tank_selector_right"):
            self._send_dref(name, 4.0)
        self._send_dref("fuel_crossfeed_selector", 0.0)
        for name in ("fuel_pump_0", "fuel_pump_1"):
            self._send_dref(name, 1.0)
        for index in range(9):
            self._send_dref(f"fuel_tank_pump_{index}", 1.0)

    def _scenario_pose(self, scenario: ScenarioConfig) -> tuple[float, float, float, float]:
        if (
            scenario.spawn_lat_deg is not None
            and scenario.spawn_lon_deg is not None
            and scenario.spawn_alt_m is not None
            and scenario.spawn_heading_deg is not None
            and math.isfinite(scenario.spawn_lat_deg)
            and math.isfinite(scenario.spawn_lon_deg)
            and math.isfinite(scenario.spawn_alt_m)
            and math.isfinite(scenario.spawn_heading_deg)
        ):
            return (
                scenario.spawn_lat_deg,
                scenario.spawn_lon_deg,
                scenario.spawn_alt_m,
                scenario.spawn_heading_deg % 360.0,
            )
        lat, lon, alt_m = scenario.approach.spawn_position(
            scenario.spawn_distance_nm,
            scenario.lateral_offset_nm,
            scenario.altitude_error_m,
        )
        heading = (
            scenario.approach.runway_heading_deg
            - math.copysign(abs(scenario.intercept_angle_deg), scenario.lateral_offset_nm or 1.0)
        ) % 360.0
        return lat, lon, alt_m, heading

    def _place_aircraft(self, lat: float, lon: float, alt_m: float, heading: float, speed_kt: float) -> None:
        if hasattr(self.client, "sendPOSI"):
            self.client.sendPOSI(lat, lon, alt_m, 0.0, 0.0, heading)
        self._send_dref("theta", 0.0)
        self._send_dref("phi", 0.0)
        self._send_dref("psi", heading)
        speed_mps = speed_kt * KT_TO_MPS
        heading_rad = math.radians(heading)
        self._send_dref("local_vx", speed_mps * math.sin(heading_rad))
        self._send_dref("local_vy", 0.0)
        self._send_dref("local_vz", -speed_mps * math.cos(heading_rad))
        self._send_dref("indicated_airspeed_kias", speed_kt)
        self._zero_rates()

    def _zero_rates(self) -> None:
        self._send_dref("p_deg_s", 0.0)
        self._send_dref("q_deg_s", 0.0)
        self._send_dref("r_deg_s", 0.0)

    def _neutralize_controls(self, flaps: float, throttle: float = 0.0) -> None:
        self._send_dref("override_joystick", 1.0)
        self._send_dref("override_joystick_pitch", 1.0)
        self._send_dref("override_joystick_roll", 1.0)
        self._send_dref("override_joystick_heading", 1.0)
        self._send_dref("override_throttles", 1.0)
        self._release_brakes()
        self._apply_throttle(throttle)
        if hasattr(self.client, "sendCTRL"):
            self.client.sendCTRL(
                lat_control=0.0,
                lon_control=0.0,
                rudder_control=0.0,
                throttle=0.0,
                gear=1,
                flaps=flaps,
                speedbrakes=0.0,
                park_brake=0.0,
            )
        self._apply_throttle(throttle)
        self._send_dref("yoke_roll_ratio", 0.0)
        self._send_dref("yoke_pitch_ratio", 0.0)
        self._send_dref("yoke_heading_ratio", 0.0)
        self._set_flaps(flaps)

    def _release_brakes(self) -> None:
        for name in (
            "parkbrake",
            "parking_brake_ratio",
            "left_brake_ratio",
            "right_brake_ratio",
            "wheel_brake_ratio",
        ):
            self._send_dref(name, 0.0)

    def _ensure_engines_ready(self, scenario: ScenarioConfig, timeout_s: float = 30.0) -> None:
        if any(name.startswith("engine_fail") for name in scenario.faults.enabled):
            return
        if not hasattr(self.client, "getDREFs") and not hasattr(self.client, "getDREF"):
            return
        deadline = time.monotonic() + timeout_s
        last: dict[str, float] = {}
        while time.monotonic() < deadline:
            self._set_fuel(scenario.fuel_total_kg)
            self._power_aircraft()
            self._open_fuel_system()
            self._send_dref("mixture_ratio_all", 1.0)
            self._send_dref("engine_mixture_0", 1.0)
            self._send_dref("engine_mixture_1", 1.0)
            self._send_dref("override_mixture", 1.0)
            self._send_dref("override_fuel_system", 1.0)
            for name in (
                "fuel_pump_0",
                "fuel_pump_1",
                "starter_fuel_flow_0",
                "starter_fuel_flow_1",
                "fuel_flow_before_mixture_0",
                "fuel_flow_before_mixture_1",
            ):
                self._send_dref(name, 1.0)
            for name in ("igniter_0", "igniter_1", "auto_ignite_0", "auto_ignite_1"):
                self._send_dref(name, 1.0)
            for name in ("ignition_0", "ignition_1"):
                self._send_dref(name, 3.0)
            if hasattr(self.client, "sendCMND"):
                now = time.monotonic()
                if int((deadline - now) * 2) % 4 == 0:
                    self.client.sendCMND("sim/starters/eng_mode_start")
                    self.client.sendCMND("sim/starters/engage_starter_1")
                    self.client.sendCMND("sim/starters/engage_starter_2")
            self._apply_throttle(max(scenario.settle_throttle_norm, 0.35))
            time.sleep(0.5)
            raw = self._read_drefs_sync()
            last = raw
            if self._engines_ready_from_raw(raw, scenario, min_n1_percent=25.0, min_thrust_n=1000.0):
                return
        raise RuntimeError(
            "X-Plane engines are not ready after scenario load: "
            f"fuel={last.get('fuel_total_kg', math.nan):.1f}kg, "
            f"N1=({last.get('engine_n1_percent_0', math.nan):.1f}, "
            f"{last.get('engine_n1_percent_1', math.nan):.1f}), "
            f"running=({last.get('engine_running_0', math.nan)}, {last.get('engine_running_1', math.nan)}), "
            f"thrust=({last.get('engine_thrust_n_0', math.nan):.0f}, "
            f"{last.get('engine_thrust_n_1', math.nan):.0f})N. "
            "Restart/reload the aircraft in X-Plane, then run the script again."
        )

    def _current_engines_are_ready(self, min_n1_percent: float = 25.0) -> bool:
        if not hasattr(self.client, "getDREFs") and not hasattr(self.client, "getDREF"):
            return False
        try:
            raw = self._read_drefs_sync()
        except Exception:
            return False
        return self._engines_ready_from_raw(raw, None, min_n1_percent=min_n1_percent, min_thrust_n=0.0)

    def _engines_ready_from_raw(
        self,
        raw: dict[str, float],
        scenario: ScenarioConfig | None,
        min_n1_percent: float,
        min_thrust_n: float,
    ) -> bool:
        fuel_total_kg = raw.get("fuel_total_kg", math.nan)
        n1_left = raw.get("engine_n1_percent_0", math.nan)
        n1_right = raw.get("engine_n1_percent_1", math.nan)
        thrust_left_n = raw.get("engine_thrust_n_0", math.nan)
        thrust_right_n = raw.get("engine_thrust_n_1", math.nan)
        running_left = raw.get("engine_running_0", 0.0) >= 0.5 or raw.get("engine_burning_fuel_0", 0.0) >= 0.5
        running_right = raw.get("engine_running_1", 0.0) >= 0.5 or raw.get("engine_burning_fuel_1", 0.0) >= 0.5
        if scenario is None:
            fuel_ready = math.isfinite(fuel_total_kg) and fuel_total_kg >= 500.0
        else:
            fuel_ready = math.isfinite(fuel_total_kg) and fuel_total_kg >= min(1000.0, scenario.fuel_total_kg * 0.5)
        n1_ready = n1_left >= min_n1_percent and n1_right >= min_n1_percent
        thrust_ready = thrust_left_n >= min_thrust_n and thrust_right_n >= min_thrust_n
        return fuel_ready and running_left and running_right and n1_ready and thrust_ready

    def _verify_scenario_loaded(
        self,
        scenario: ScenarioConfig,
        expected_lat: float,
        expected_lon: float,
        expected_alt_m: float,
        expected_heading: float,
        timeout_s: float = 5.0,
    ) -> None:
        if not hasattr(self.client, "getDREFs") and not hasattr(self.client, "getDREF"):
            return
        deadline = time.monotonic() + timeout_s
        last: dict[str, float] = {}
        while time.monotonic() < deadline:
            self._place_aircraft(expected_lat, expected_lon, expected_alt_m, expected_heading, scenario.initial_speed_kt)
            self._neutralize_controls(scenario.flaps_ratio, scenario.settle_throttle_norm)
            self._force_flap_deploy(scenario.flaps_ratio)
            self._zero_rates()
            time.sleep(0.15)
            raw = self._read_drefs_sync()
            last = raw
            east_m, north_m = local_tangent_offsets_m(
                raw.get("latitude_deg", math.nan),
                raw.get("longitude_deg", math.nan),
                expected_lat,
                expected_lon,
            )
            horizontal_error_m = math.hypot(east_m, north_m)
            altitude_error_m = abs(raw.get("altitude_m", math.nan) - expected_alt_m)
            heading_error_deg = abs(angle_diff_deg(raw.get("yaw_deg", math.nan), expected_heading))
            speed_error_kt = abs(raw.get("indicated_airspeed_kias", math.nan) - scenario.initial_speed_kt)
            if (
                math.isfinite(horizontal_error_m)
                and horizontal_error_m <= 250.0
                and math.isfinite(altitude_error_m)
                and altitude_error_m <= 120.0
                and math.isfinite(heading_error_deg)
                and heading_error_deg <= 12.0
                and (not math.isfinite(speed_error_kt) or speed_error_kt <= 25.0)
            ):
                return
        east_m, north_m = local_tangent_offsets_m(
            last.get("latitude_deg", math.nan),
            last.get("longitude_deg", math.nan),
            expected_lat,
            expected_lon,
        )
        raise RuntimeError(
            "X-Plane did not accept the scenario spawn through XPlaneConnectX. "
            f"Expected lat={expected_lat:.6f}, lon={expected_lon:.6f}, alt={expected_alt_m:.1f}m, "
            f"hdg={expected_heading:.1f}deg; got lat={last.get('latitude_deg', math.nan):.6f}, "
            f"lon={last.get('longitude_deg', math.nan):.6f}, alt={last.get('altitude_m', math.nan):.1f}m, "
            f"hdg={last.get('yaw_deg', math.nan):.1f}deg, horizontal_error={math.hypot(east_m, north_m):.1f}m. "
            "Reload the aircraft or restart the XPlaneConnectX plugin before running the PID."
        )

    def _set_flaps(self, flaps: float) -> None:
        value = max(0.0, min(1.0, flaps))
        for name in (
            "flap_handle_request_ratio",
            "flap_request",
        ):
            self._send_dref(name, value)
        self._force_flap_deploy(value)

    def _force_flap_deploy(self, flaps: float) -> None:
        value = max(0.0, min(1.0, flaps))
        for name in (
            "flap_system_deploy_ratio",
            "flap1_deploy_ratio",
            "flap2_deploy_ratio",
            "slat1_deploy_ratio",
            "slat2_deploy_ratio",
        ):
            self._send_dref(name, value)

    def inject_fault(self, faults: FaultProfile) -> None:
        self._active_faults = faults
        for name in faults.enabled:
            ref = FAULT_DREFS.get(name)
            if ref and hasattr(self.client, "sendDREF"):
                self.client.sendDREF(ref, 6.0 if name.startswith("engine_fail") else 1.0)

    def release_controls(self) -> None:
        self._send_dref("yoke_roll_ratio", 0.0)
        self._send_dref("yoke_pitch_ratio", 0.0)
        self._send_dref("yoke_heading_ratio", 0.0)
        self._send_dref("speedbrake_ratio", 0.0)
        self._send_dref("override_planepath_0", 0.0)
        self._send_dref("override_throttles", 0.0)
        self._send_dref("override_joystick", 0.0)
        self._send_dref("override_joystick_pitch", 0.0)
        self._send_dref("override_joystick_roll", 0.0)
        self._send_dref("override_joystick_heading", 0.0)


class MockAdapter(SimulatorAdapter):
    def __init__(self, states: list[ApproachState] | None = None) -> None:
        self.states = states or []
        self.commands: list[ApproachCommand] = []
        self.loaded: ScenarioConfig | None = None
        self.timing = AdapterTiming()

    def read_state(self, scenario: ScenarioConfig) -> ApproachState:
        if not self.states:
            raise RuntimeError("mock adapter has no states")
        return self.states.pop(0)

    def apply_command(self, command: ApproachCommand) -> None:
        self.commands.append(command)

    def load_scenario(self, scenario: ScenarioConfig) -> None:
        self.loaded = scenario

    def inject_fault(self, faults: FaultProfile) -> None:
        return

    def release_controls(self) -> None:
        return
