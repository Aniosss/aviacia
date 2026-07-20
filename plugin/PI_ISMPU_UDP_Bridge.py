from __future__ import annotations

import json
import hashlib
import math
import socket
import struct
import time
import zlib
from pathlib import Path

from XPPython3 import xp


MAGIC = 0x504D5349
MAJOR_VERSION = 1
MINOR_VERSION = 0
MSG_CONTROL_COMMAND = 1
MSG_SIMULATOR_STATE = 2
MSG_DATAREF_MAP_STATUS = 8

HEADER_FORMAT = "<IHHHHIIQIII"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)
CONTROL_FORMAT = "<IB" + ("f" * 12) + "BB14s"
CONTROL_SIZE = struct.calcsize(CONTROL_FORMAT)
SIM_STATE_V2_FORMAT = "<dBBddddd" + ("f" * 32)
SIM_STATE_V3_EXTENSION_FORMAT = "QHfffBBBBfffBffffffBBffBBffffffBfBffffBBBBBBBQQQI"
SIM_STATE_FORMAT = SIM_STATE_V2_FORMAT + SIM_STATE_V3_EXTENSION_FORMAT
DATAREF_MAP_STATUS_FORMAT = "<IHHHHII"

ADAPTER_STATUS_XPLANE_CONNECTED = 1 << 0
ADAPTER_STATUS_PAUSED = 1 << 1
ADAPTER_STATUS_DATAREF_MISSING = 1 << 2
ADAPTER_STATUS_COMMAND_MISSING = 1 << 3
ADAPTER_STATUS_DEGRADED_RATE = 1 << 4

CONTROL_VALID_ELEVATOR = 1 << 0
CONTROL_VALID_AILERON = 1 << 1
CONTROL_VALID_RUDDER = 1 << 2
CONTROL_VALID_THROTTLE_RATE = 1 << 3
CONTROL_VALID_THROTTLE_NORM = 1 << 4
CONTROL_VALID_AIRBRAKE = 1 << 5
CONTROL_VALID_NOSE_WHEEL_TILLER = 1 << 6
CONTROL_VALID_RUDDER_PEDAL = 1 << 7
CONTROL_VALID_WHEEL_BRAKES = 1 << 8
CONTROL_VALID_REVERSE = 1 << 9

# ISMPU section 7 control-mode enum.  The UDP bridge accepts the complete
# wire contract; actuator application remains independently fail-neutral
# outside its safe phase (for example, external brakes/reverse in flight).
CONTROL_MODE_OFF = 0
CONTROL_MODE_APPROACH = 1
CONTROL_MODE_LANDING = 2
CONTROL_MODE_ROLLOUT = 3
CONTROL_MODE_TAXI = 4
CONTROL_MODE_MANUAL_TEST = 5
CONTROL_MODE_KNOWN = frozenset(
    {
        CONTROL_MODE_OFF,
        CONTROL_MODE_APPROACH,
        CONTROL_MODE_LANDING,
        CONTROL_MODE_ROLLOUT,
        CONTROL_MODE_TAXI,
        CONTROL_MODE_MANUAL_TEST,
    }
)

# Every ControlCommand validity group is applied by this bridge.  Keep a
# distinct applied-mask check so future wire extensions cannot refresh the
# watchdog before their actuator has an implementation.
CONTROL_VALID_KNOWN_MASK = (
    CONTROL_VALID_ELEVATOR
    | CONTROL_VALID_AILERON
    | CONTROL_VALID_RUDDER
    | CONTROL_VALID_THROTTLE_RATE
    | CONTROL_VALID_THROTTLE_NORM
    | CONTROL_VALID_AIRBRAKE
    | CONTROL_VALID_NOSE_WHEEL_TILLER
    | CONTROL_VALID_RUDDER_PEDAL
    | CONTROL_VALID_WHEEL_BRAKES
    | CONTROL_VALID_REVERSE
)
CONTROL_VALID_APPLIED_MASK = (
    CONTROL_VALID_ELEVATOR
    | CONTROL_VALID_AILERON
    | CONTROL_VALID_RUDDER
    | CONTROL_VALID_THROTTLE_RATE
    | CONTROL_VALID_THROTTLE_NORM
    | CONTROL_VALID_AIRBRAKE
    | CONTROL_VALID_NOSE_WHEEL_TILLER
    | CONTROL_VALID_RUDDER_PEDAL
    | CONTROL_VALID_WHEEL_BRAKES
    | CONTROL_VALID_REVERSE
)

FAULT_BITS = {
    "engine_asymmetry": 1 << 0,
    "engine_fail_left": 1 << 1,
    "engine_fail_right": 1 << 2,
    "gear_misconfig": 1 << 3,
    "flap_misconfig": 1 << 4,
    "stabilizer_bias": 1 << 5,
    "stabilizer_jam": 1 << 6,
    "nose_gear_jam": 1 << 7,
    "reverse_fault": 1 << 8,
    "reverse_left_fault": 1 << 9,
    "reverse_right_fault": 1 << 10,
    "loc_invalid": 1 << 11,
    "gs_invalid": 1 << 12,
    "loc_bias": 1 << 13,
    "gs_bias": 1 << 14,
    "sensor_noise": 1 << 15,
    "sensor_bias": 1 << 16,
    "sensor_delay": 1 << 17,
    "control_degradation": 1 << 18,
    "wind_gust": 1 << 19,
    "runway_low_friction": 1 << 20,
    "hydroplaning_risk": 1 << 21,
    "brake_degradation": 1 << 22,
    "brake_asymmetry": 1 << 23,
    "command_link_timeout": 1 << 24,
    "speedbrake_degradation": 1 << 25,
}

KIAS_TO_MPS = 0.514444
FT_TO_M = 0.3048
KT_TO_MPS = 0.514444
G0 = 9.80665
EARTH_RADIUS_M = 6371000.0


BRIDGE_VERSION = "vudp-20260719-ismpu-state-v3"


DEFAULT_CONFIG = {
    "state_target_ip": "127.0.0.1",
    "state_target_port": 50121,
    "command_bind_ip": "127.0.0.1",
    "command_bind_port": 50000,
    "send_rate_hz": 20.0,
    "dataref_map_status_interval_s": 5.0,
    "runway_default_friction_coeff": 0.70,
    "runway_default_water_depth_mm": 0.0,
    "enable_control": False,
    "command_application": "flight_director",
    "mirror_joystick_commands_to_flight_director": False,
    "auto_tune_nav1": False,
    "nav1_freq_hz_10khz": 10910,
    "nav1_obs_deg": 75.079,
    "pitch_hold_kp": 0.14,
    # Optional inner-loop Q feedback. Zero preserves the frozen P-only
    # sidestick law; a positive value opposes an existing pitch rate.
    "inner_pitch_rate_kd": 0.0,
    "roll_hold_kp": 0.06,
    "pitch_axis_sign": 1.0,
    "roll_axis_sign": 1.0,
    "pitch_trim_assist": True,
    "pitch_trim_assist_gain": 0.018,
    "pitch_trim_assist_tau_s": 3.0,
    "pitch_trim_assist_rate_per_s": 0.08,
    "max_pitch_trim_assist": 0.35,
    "max_yoke_pitch_ratio": 0.45,
    # Diagnostic-only mode 5 interprets elevator_cmd_g as a direct sidestick
    # ratio. It is opt-in so the ordinary pitch-target bridge law is frozen.
    "manual_test_direct_yoke_enabled": False,
    # A pitch target is converted into a sidestick input below. Limit the
    # sidestick motion as well as its magnitude so a transient target error
    # cannot produce an instantaneous full-deflection command.
    "max_yoke_pitch_rate_per_s": 0.35,
    "max_yoke_roll_ratio": 0.45,
    "max_yoke_heading_ratio": 0.35,
    "rudder_command_gain_per_deg": 0.08,
    "rudder_axis_sign": 1.0,
    "override_throttles": True,
    "force_autothrottle_off": True,
    "throttle_lever_full_scale_deg": 90.0,
    "external_reverse_ratio": 0.45,
    "external_brake_full_scale_mm": 55.0,
    "external_tiller_full_scale_mm": 55.0,
    "external_tiller_max_steer_deg": 70.0,
    "external_rudder_pedal_full_scale_mm": 55.0,
    "managed_gear": True,
    "gear_down_distance_m": 24000.0,
    "max_speedbrake_ratio": 0.65,
    "managed_speedbrake": True,
    "speedbrake_low_glideslope_cutout_distance_m": 6000.0,
    "speedbrake_low_glideslope_cutout_vdef_dots": -1.0,
    "managed_ground_spoilers": True,
    "ground_spoiler_ratio": 1.0,
    "ground_spoiler_min_kias": 40.0,
    "managed_touchdown_pitch_damping": True,
    # PID authority is released at first WOW. Keep the bridge responsible
    # for reverse, autobrake and spoilers, but never add a second pitch input.
    "touchdown_pitch_damping_ratio": 0.0,
    "touchdown_pitch_damping_min_kias": 999.0,
    "touchdown_throttle_idle": True,
    "managed_reverse": True,
    "reverse_ratio": 0.45,
    "reverse_min_kias": 70.0,
    "reverse_release_kias": 60.0,
    # Index zero is the nose gear for the current A330 model.  It remains a
    # config value because wheel ordering is aircraft-specific in X-Plane.
    "nose_gear_index": 0,
    "managed_wheel_brakes": True,
    "wheel_brake_ratio": 0.45,
    "wheel_brake_min_kias": 35.0,
    "wheel_brake_release_kias": 20.0,
    "managed_autobrake": True,
    "auto_brake_level": 3,
    "command_timeout_enabled": True,
    "command_timeout_s": 0.35,
    "command_timeout_release_s": 1.0,
    # None preserves existing startup behavior by learning the source_id from
    # the first valid command.  Set an integer to pin a known controller.
    "command_source_id": None,
    "fault_udp_enabled": True,
    "fault_udp_bind_ip": "127.0.0.1",
    "fault_udp_bind_port": 50111,
    "fault_udp_max_packets_per_tick": 8,
    "faults_enabled": False,
    "fault_profile": {
        "enabled": [],
        "events": [],
        "engine_asymmetry_ratio": 0.0,
        "engine_asymmetry_side": "left",
        "engine_left_scale": 1.0,
        "engine_right_scale": 1.0,
        "stabilizer_bias_deg": 0.0,
        "stabilizer_jam_position_deg": 0.0,
        "control_effectiveness": 1.0,
        "pitch_effectiveness": 1.0,
        "roll_effectiveness": 1.0,
        "sensor_noise_std": 0.0,
        "sensor_biases": {},
        "flap_limit_ratio": 0.5,
        "gear_fault_mode": "block_down",
        "nose_gear_steering_limit_deg": 0.0,
        "nose_gear_jam_position_deg": None,
        "reverse_scale": 0.0,
        "brake_scale": 1.0,
        "left_brake_scale": 1.0,
        "right_brake_scale": 1.0,
        "runway_friction_coeff": None,
        "water_depth_mm": None,
        "speedbrake_scale": 0.5,
    },
    "managed_flaps": True,
    "managed_flaps_profile": [
        {"max_distance_m": 24000.0, "max_kias": 205.0, "ratio": 0.50},
        {"max_distance_m": 12000.0, "max_kias": 180.0, "ratio": 0.75},
        {"max_distance_m": 6500.0, "max_kias": 168.0, "ratio": 1.00},
    ],
    "managed_flaps_schedule": [
        {"max_kias": 145.0, "ratio": 1.0},
        {"max_kias": 165.0, "ratio": 0.75},
        {"max_kias": 185.0, "ratio": 0.50},
        {"max_kias": 205.0, "ratio": 0.25},
        {"max_kias": 999.0, "ratio": 0.0},
    ],
    "source_id": 0xC0DE0001,
    "max_pitch_command_deg": 12.0,
    "max_roll_command_deg": 25.0,
    "runway": {
        "id": "UUEE_06R",
        "heading_deg": 75.079,
        "threshold_lat_deg": 55.96715,
        "threshold_lon_deg": 37.3865417,
        "length_m": 3700.0,
        "width_m": 60.0,
    },
}


DATAREFS = {
    "sim_time_s": ("sim/time/total_running_time_sec", "f"),
    "sim_speed": ("sim/time/sim_speed", "i"),
    "sim_speed_actual": ("sim/time/sim_speed_actual", "f"),
    "sim_speed_actual_ogl": ("sim/time/sim_speed_actual_ogl", "f"),
    "latitude_deg": ("sim/flightmodel/position/latitude", "d"),
    "longitude_deg": ("sim/flightmodel/position/longitude", "d"),
    "local_x_m": ("sim/flightmodel/position/local_x", "d"),
    "local_y_m": ("sim/flightmodel/position/local_y", "d"),
    "local_z_m": ("sim/flightmodel/position/local_z", "d"),
    "radio_altitude_ft": ("sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot", "f"),
    "baro_altitude_m": ("sim/flightmodel/position/elevation", "d"),
    "indicated_airspeed_kias": ("sim/flightmodel/position/indicated_airspeed", "f"),
    "true_airspeed_mps": ("sim/flightmodel2/position/true_airspeed", "f"),
    "ground_speed_mps": ("sim/flightmodel/position/groundspeed", "f"),
    "vertical_speed_mps": ("sim/flightmodel/position/vh_ind", "f"),
    "pitch_deg": ("sim/flightmodel/position/true_theta", "f"),
    "roll_deg": ("sim/flightmodel/position/true_phi", "f"),
    "yaw_deg": ("sim/flightmodel/position/true_psi", "f"),
    "p_deg_s": ("sim/flightmodel/position/P", "f"),
    "q_deg_s": ("sim/flightmodel/position/Q", "f"),
    "r_deg_s": ("sim/flightmodel/position/R", "f"),
    "normal_accel_g": ("sim/flightmodel/forces/g_nrml", "f"),
    "longitudinal_accel_g": ("sim/flightmodel/forces/g_axil", "f"),
    "lateral_accel_g": ("sim/flightmodel/forces/g_side", "f"),
    "hsi_hdef_dots": ("sim/cockpit2/radios/indicators/hsi_hdef_dots_pilot", "f"),
    "hsi_vdef_dots": ("sim/cockpit2/radios/indicators/hsi_vdef_dots_pilot", "f"),
    "nav1_hdef_dots": ("sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot", "f"),
    "nav1_vdef_dots": ("sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot", "f"),
    "nav1_hdef_dot_old": ("sim/cockpit/radios/nav1_hdef_dot", "f"),
    "nav1_vdef_dot_old": ("sim/cockpit/radios/nav1_vdef_dot", "f"),
    "hsi_display_vertical_pilot": ("sim/cockpit2/radios/indicators/hsi_display_vertical_pilot", "i"),
    "nav1_display_vertical": ("sim/cockpit2/radios/indicators/nav1_display_vertical", "i"),
    "hsi_flag_glideslope_pilot": ("sim/cockpit2/radios/indicators/hsi_flag_glideslope_pilot", "i"),
    "nav1_flag_glideslope": ("sim/cockpit2/radios/indicators/nav1_flag_glideslope", "i"),
    "hsi_dme_nm": ("sim/cockpit2/radios/indicators/hsi_dme_distance_nm_pilot", "f"),
    "wind_speed_kts": ("sim/weather/aircraft/wind_speed_kts", "vf"),
    "wind_dir_deg": ("sim/weather/aircraft/wind_direction_degt", "vf"),
    "weight_on_wheels": ("sim/flightmodel2/gear/on_ground", "vi"),
    "gear_handle_status": ("sim/cockpit/switches/gear_handle_status", "f"),
    "gear_deploy_ratio": ("sim/flightmodel2/gear/deploy_ratio", "vf"),
    "flap_actual_ratio": ("sim/cockpit2/controls/flap_system_deploy_ratio", "f"),
    "engine_n1_pct": ("sim/flightmodel/engine/ENGN_N1_", "vf"),
    "engine_thrust_n": ("sim/cockpit2/engine/indicators/thrust_n", "vf"),
    "reverse_deploy_ratio": ("sim/flightmodel2/engines/thrust_reverser_deploy_ratio", "vf"),
    "wing_aileron_deg": ("sim/flightmodel2/wing/aileron1_deg", "vf"),
    "wing_elevator_deg": ("sim/flightmodel2/wing/elevator1_deg", "vf"),
    "wing_rudder_deg": ("sim/flightmodel2/wing/rudder1_deg", "vf"),
    "visibility_reported_sm": ("sim/weather/aircraft/visibility_reported_sm", "f"),
    "turbulence": ("sim/weather/aircraft/turbulence", "vf"),
    "precipitation_ratio": ("sim/weather/aircraft/precipitation_on_aircraft_ratio", "f"),
    "surface_temperature_c": ("sim/weather/aircraft/temperature_ambient_deg_c", "f"),
    "sim_paused": ("sim/time/paused", "i"),
    "sim_frame_period_s": ("sim/time/framerate_period", "f"),
    "nav1_freq_hz": ("sim/cockpit/radios/nav1_freq_hz", "i"),
    "nav1_slope_degt": ("sim/cockpit/radios/nav1_slope_degt", "f"),
    "nav1_obs_degm": ("sim/cockpit/radios/nav1_obs_degm", "f"),
    "nav1_obs_degt": ("sim/cockpit/radios/nav1_obs_degt", "f"),
    "nav1_course_degm": ("sim/cockpit/radios/nav1_course_degm", "f"),
    "nav1_frequency_hz_cockpit2": ("sim/cockpit2/radios/actuators/nav1_frequency_hz", "i"),
    "nav1_obs_deg_mag_pilot": ("sim/cockpit2/radios/actuators/nav1_obs_deg_mag_pilot", "f"),
    "nav1_course_deg_mag_pilot": ("sim/cockpit2/radios/actuators/nav1_course_deg_mag_pilot", "f"),
    "override_flightdir": ("sim/operation/override/override_flightdir", "i"),
    "flight_director_pitch": ("sim/cockpit/autopilot/flight_director_pitch", "f"),
    "flight_director_roll": ("sim/cockpit/autopilot/flight_director_roll", "f"),
    "override_joystick": ("sim/operation/override/override_joystick", "i"),
    "override_joystick_pitch": ("sim/operation/override/override_joystick_pitch", "i"),
    "override_joystick_roll": ("sim/operation/override/override_joystick_roll", "i"),
    "override_joystick_heading": ("sim/operation/override/override_joystick_heading", "i"),
    "yoke_pitch_ratio": ("sim/joystick/yoke_pitch_ratio", "f"),
    "yoke_roll_ratio": ("sim/joystick/yoke_roll_ratio", "f"),
    "yoke_heading_ratio": ("sim/joystick/yoke_heading_ratio", "f"),
    "cockpit_yoke_pitch_ratio": ("sim/cockpit2/controls/yoke_pitch_ratio", "f"),
    "cockpit_yoke_roll_ratio": ("sim/cockpit2/controls/yoke_roll_ratio", "f"),
    "cockpit_yoke_heading_ratio": ("sim/cockpit2/controls/yoke_heading_ratio", "f"),
    "elevator_trim": ("sim/flightmodel/controls/elv_trim", "f"),
    "autothrottle_enabled": ("sim/cockpit2/autopilot/autothrottle_enabled", "i"),
    "override_throttles": ("sim/operation/override/override_throttles", "i"),
    "engine_thro_use": ("sim/flightmodel/engine/ENGN_thro_use", "vf"),
    "engine_thro": ("sim/flightmodel/engine/ENGN_thro", "vf"),
    "throttle_ratio": ("sim/cockpit2/engine/actuators/throttle_ratio", "vf"),
    "throttle_ratio_all": ("sim/cockpit2/engine/actuators/throttle_ratio_all", "f"),
    "throttle_jet_rev_ratio": ("sim/cockpit2/engine/actuators/throttle_jet_rev_ratio", "vf"),
    "throttle_jet_rev_ratio_all": ("sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all", "f"),
    "speedbrake_ratio": ("sim/cockpit2/controls/speedbrake_ratio", "f"),
    "override_toe_brakes": ("sim/operation/override/override_toe_brakes", "i"),
    "left_brake_ratio": ("sim/cockpit2/controls/left_brake_ratio", "f"),
    "right_brake_ratio": ("sim/cockpit2/controls/right_brake_ratio", "f"),
    "wheel_brake_ratio": ("sim/cockpit2/controls/wheel_brake_ratio", "f"),
    "override_wheel_steer": ("sim/operation/override/override_wheel_steer", "i"),
    "tire_steer_command_deg": ("sim/flightmodel2/gear/tire_steer_command_deg", "vf"),
    "tire_steer_actual_deg": ("sim/flightmodel2/gear/tire_steer_actual_deg", "vf"),
    "auto_brake_level": ("sim/cockpit2/switches/auto_brake_level", "i"),
    "flap_handle_request_ratio": ("sim/cockpit2/controls/flap_handle_request_ratio", "f"),
    "flightmodel_flap_request": ("sim/flightmodel/controls/flaprqst", "f"),
}


COMMANDS = {
    "gear_down": "sim/flight_controls/landing_gear_down",
    "gear_up": "sim/flight_controls/landing_gear_up",
}


# The controller must never retain authority if one of these state sources is
# absent.  Other map holes are reported through DataRefMapStatusPacket and the
# V3 validity masks, but do not make an ordinary approach unsafe by themselves.
CRITICAL_DATAREFS = frozenset(
    {
        "sim_time_s",
        "latitude_deg",
        "longitude_deg",
        "baro_altitude_m",
        "indicated_airspeed_kias",
        "vertical_speed_mps",
        "pitch_deg",
        "roll_deg",
        "yaw_deg",
    }
)

NAV_VALIDITY_DATAREFS = (
    "latitude_deg",
    "longitude_deg",
    "local_x_m",
    "local_y_m",
    "local_z_m",
    "radio_altitude_ft",
    "baro_altitude_m",
    "indicated_airspeed_kias",
    "true_airspeed_mps",
    "ground_speed_mps",
    "vertical_speed_mps",
    "pitch_deg",
    "roll_deg",
    "yaw_deg",
    "hsi_hdef_dots",
    "hsi_vdef_dots",
)
ACTUATOR_VALIDITY_DATAREFS = (
    "gear_deploy_ratio",
    "flap_actual_ratio",
    "engine_n1_pct",
    "throttle_ratio",
    "speedbrake_ratio",
    "left_brake_ratio",
    "right_brake_ratio",
    "tire_steer_actual_deg",
)
ENVIRONMENT_VALIDITY_DATAREFS = (
    "wind_speed_kts",
    "wind_dir_deg",
    "visibility_reported_sm",
    "turbulence",
    "precipitation_ratio",
    "surface_temperature_c",
)


def clamp(value, lower, upper):
    if not math.isfinite(value):
        return math.nan
    return max(lower, min(upper, value))


def sequence_is_newer(candidate, previous):
    """Return True when candidate follows previous in uint32 serial space."""
    delta = (int(candidate) - int(previous)) & 0xFFFFFFFF
    return 0 < delta < 0x80000000


def angle_diff_deg(angle, reference):
    return (angle - reference + 180.0) % 360.0 - 180.0


def runway_track_errors(lat_deg, lon_deg, runway):
    threshold_lat = float(runway.get("threshold_lat_deg", math.nan))
    threshold_lon = float(runway.get("threshold_lon_deg", math.nan))
    heading_deg = float(runway.get("heading_deg", math.nan))
    if not (
        math.isfinite(lat_deg)
        and math.isfinite(lon_deg)
        and math.isfinite(threshold_lat)
        and math.isfinite(threshold_lon)
        and math.isfinite(heading_deg)
    ):
        return math.nan, math.nan
    lat_rad = math.radians(float(lat_deg))
    threshold_lat_rad = math.radians(threshold_lat)
    mean_lat_rad = 0.5 * (lat_rad + threshold_lat_rad)
    north_m = (lat_rad - threshold_lat_rad) * EARTH_RADIUS_M
    east_m = math.radians(float(lon_deg) - threshold_lon) * EARTH_RADIUS_M * math.cos(mean_lat_rad)
    heading_rad = math.radians(heading_deg)
    along_from_threshold_m = east_m * math.sin(heading_rad) + north_m * math.cos(heading_rad)
    lateral_deviation_m = east_m * math.cos(heading_rad) - north_m * math.sin(heading_rad)
    distance_to_threshold_m = max(-along_from_threshold_m, 0.0)
    return lateral_deviation_m, distance_to_threshold_m


def runway_threshold_distance_m(lat_deg, lon_deg, runway, dme_nm=math.nan):
    """Return distance to the configured physical runway threshold.

    The ILS/DME zero point is a navigation facility and can be displaced from
    the runway threshold.  It is therefore only a fallback when the aircraft
    position or runway geometry is unavailable.
    """
    _, geometric_distance_m = runway_track_errors(lat_deg, lon_deg, runway)
    if math.isfinite(geometric_distance_m):
        return geometric_distance_m, "runway_geometry"
    if math.isfinite(dme_nm):
        return dme_nm * 1852.0, "ils_dme_fallback"
    return math.nan, "unavailable"


def now_us():
    return time.monotonic_ns() // 1000


def pack_packet(message_type, payload, sequence, source_id, flags=0):
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    return (
        struct.pack(
            HEADER_FORMAT,
            MAGIC,
            MAJOR_VERSION,
            MINOR_VERSION,
            HEADER_SIZE,
            message_type,
            len(payload),
            sequence,
            now_us(),
            source_id,
            flags,
            crc,
        )
        + payload
    )


def unpack_packet(packet):
    if len(packet) < HEADER_SIZE:
        raise ValueError("short packet")
    header = struct.unpack_from(HEADER_FORMAT, packet)
    magic, major, _minor, header_size, message_type, payload_size, sequence, _ts, source_id, _flags, crc = header
    if magic != MAGIC or major != MAJOR_VERSION or header_size != HEADER_SIZE:
        raise ValueError("invalid ISMP header")
    payload = packet[header_size : header_size + payload_size]
    if len(payload) != payload_size:
        raise ValueError("truncated payload")
    if crc and (zlib.crc32(payload) & 0xFFFFFFFF) != crc:
        raise ValueError("bad CRC")
    return message_type, sequence, source_id, payload


class PythonInterface:
    def XPluginStart(self):
        self._write_startup_marker("starting")
        try:
            result = self._start_plugin()
        except Exception as exc:
            self._write_startup_marker("failed", str(exc))
            raise
        self._write_startup_marker("ready")
        return result

    def _write_startup_marker(self, status, error=None):
        """Persist plugin-start evidence when XPPython's log is unavailable."""
        payload = {
            "bridge_version": BRIDGE_VERSION,
            "status": str(status),
            "error": None if error is None else str(error),
            "wall_time_s": time.time(),
            "fault_udp_bind_port": self.config.get("fault_udp_bind_port") if hasattr(self, "config") else None,
            "fault_listener_bound": getattr(self, "fault_sock", None) is not None,
        }
        try:
            Path(__file__).with_suffix(".runtime.json").write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
        except OSError:
            pass

    def _start_plugin(self):
        self.Name = "ISMPU UDP Bridge"
        self.Sig = "aviacia.ismpu.udp_bridge"
        self.Desc = "UDP telemetry and command bridge for the ISMPU PID prototype."

        self.config = self._load_config()
        self.refs = {name: xp.findDataRef(path) for name, (path, _kind) in DATAREFS.items()}
        self.commands = {name: xp.findCommand(path) for name, path in COMMANDS.items()}
        self._missing_datarefs = tuple(name for name, ref in self.refs.items() if ref is None)
        self._missing_commands = tuple(name for name, command in self.commands.items() if command is None)
        self._critical_mapping_ready = not any(name in self._missing_datarefs for name in CRITICAL_DATAREFS)
        self._last_dataref_map_status_send_s = -math.inf
        self.sequence = 0
        self._start_wall_s = time.monotonic()
        self._fault_start_sim_time_s = math.nan
        self._last_command_wall_s = time.monotonic()
        self._command_timeout_active = False
        self._trim_assist_ratio = 0.0
        self._last_trim_assist_wall_s = time.monotonic()
        self._last_trim_assist_sim_s = float(self._get("sim_time_s", math.nan))
        self._last_yoke_pitch_ratio = 0.0
        self._last_yoke_pitch_wall_s = time.monotonic()
        self._last_yoke_pitch_sim_s = float(self._get("sim_time_s", math.nan))
        self._nose_gear_override_active = False
        self._nose_gear_jam_command_deg = None
        self._last_nose_gear_command_deg = None
        self._last_reverse_command = [0.0, 0.0]
        self._last_wheel_brake_command = 0.0
        self._last_ground_spoiler_command = 0.0
        self._last_faulted_pitch_command_deg = None
        self._last_throttle_command = [None, None]
        self._last_throttle_rate_wall_s = time.monotonic()
        self._external_reverse_active = False
        self._external_wheel_brakes_active = False
        self._external_tiller_active = False
        self._gear_down_command_blocked = False
        configured_command_source = self.config.get("command_source_id")
        if isinstance(configured_command_source, str):
            configured_command_source = int(configured_command_source, 0)
        self._command_source_id = (
            None
            if configured_command_source is None
            else int(configured_command_source) & 0xFFFFFFFF
        )
        self._last_command_sequence = None
        self._last_state_send_error_s = 0.0
        self._state_send_error_count = 0
        self.flight_loop_cb = self.flight_loop

        self.state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_sock.setblocking(False)
        self.command_sock.bind((self.config["command_bind_ip"], int(self.config["command_bind_port"])))
        self.fault_sock = None
        if self.config.get("fault_udp_enabled", True):
            self._start_fault_udp()
        self.state_target = (self.config["state_target_ip"], int(self.config["state_target_port"]))
        self._auto_tune_nav()
        self._send_dataref_map_status(force=True)
        if not self._critical_mapping_ready:
            xp.log(
                "[ISMPU] critical DataRef mapping is incomplete; external control is fail-neutral: {}".format(
                    ", ".join(sorted(set(self._missing_datarefs) & CRITICAL_DATAREFS))
                )
            )

        interval = 1.0 / max(float(self.config["send_rate_hz"]), 1.0)
        xp.registerFlightLoopCallback(self.flight_loop_cb, interval, None)
        xp.log(
            "[ISMPU] UDP bridge started: state -> {}:{}, commands <- {}:{}, fault_udp <- {}:{}, control={}, pitch_axis_sign={}".format(
                self.state_target[0],
                self.state_target[1],
                self.config["command_bind_ip"],
                self.config["command_bind_port"],
                self.config.get("fault_udp_bind_ip", "127.0.0.1"),
                int(self.config.get("fault_udp_bind_port", 50111)),
                self.config["enable_control"],
                self.config.get("pitch_axis_sign", 1.0),
            )
        )
        return self.Name, self.Sig, self.Desc

    def XPluginStop(self):
        xp.unregisterFlightLoopCallback(self.flight_loop_cb, None)
        self._release_overrides()
        self.state_sock.close()
        self.command_sock.close()
        if self.fault_sock is not None:
            self.fault_sock.close()
            self.fault_sock = None
        xp.log("[ISMPU] UDP bridge stopped")

    def XPluginEnable(self):
        return 1

    def XPluginDisable(self):
        self._release_overrides()

    def XPluginReceiveMessage(self, inFromWho, inMessage, inParam):
        pass

    def flight_loop(self, elapsed_since_last_call, elapsed_time_since_last_flight_loop, counter, refcon):
        if not getattr(self, "_flight_loop_seen", False):
            self._flight_loop_seen = True
            self._write_startup_marker("flight_loop_alive")
        try:
            return self._flight_loop(elapsed_since_last_call, elapsed_time_since_last_flight_loop, counter, refcon)
        except Exception as exc:
            # Keep diagnostic/fault transport alive long enough to expose the
            # failed callback instead of silently losing the only evidence.
            self._write_startup_marker("flight_loop_failed", str(exc))
            return 1.0

    def _flight_loop(self, elapsed_since_last_call, elapsed_time_since_last_flight_loop, counter, refcon):
        if not math.isfinite(self._fault_start_sim_time_s):
            sim_time = float(self._get("sim_time_s", math.nan))
            if math.isfinite(sim_time):
                self._fault_start_sim_time_s = sim_time
        self._drain_commands()
        self._drain_fault_updates()
        self._manage_command_timeout()
        self._manage_touchdown_pitch_damping()
        self._manage_gear()
        self._manage_flaps()
        self._manage_ground_spoilers()
        self._manage_reverse()
        self._manage_autobrake()
        self._manage_wheel_brakes()
        self._manage_nose_gear_fault()
        self._send_state()
        self._send_dataref_map_status()
        # X-Plane cannot emit a fresh simulator state more often than its
        # frame loop.  At the dedicated 50 Hz transport diagnostic rate, ask
        # for the next frame rather than another wall-time slot: this avoids
        # skipping available frames and never fabricates duplicate packets.
        if float(self.config["send_rate_hz"]) >= 45.0:
            return -1.0
        return 1.0 / max(float(self.config["send_rate_hz"]), 1.0)

    def _load_config(self):
        config = dict(DEFAULT_CONFIG)
        config["runway"] = dict(DEFAULT_CONFIG["runway"])
        config["fault_profile"] = dict(DEFAULT_CONFIG["fault_profile"])
        config_path = Path(__file__).with_suffix(".json")
        if config_path.exists():
            with config_path.open("r", encoding="utf-8") as handle:
                user_config = json.load(handle)
            runway = user_config.pop("runway", None)
            fault_profile = user_config.pop("fault_profile", None)
            config.update(user_config)
            if runway:
                config["runway"].update(runway)
            if fault_profile:
                config["fault_profile"].update(fault_profile)
        return config

    def _start_fault_udp(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.bind(
                (
                    str(self.config.get("fault_udp_bind_ip", "127.0.0.1")),
                    int(self.config.get("fault_udp_bind_port", 50111)),
                )
            )
            self.fault_sock = sock
            xp.log(
                "[ISMPU] fault profile UDP listener bound on {}:{}".format(
                    self.config.get("fault_udp_bind_ip", "127.0.0.1"),
                    int(self.config.get("fault_udp_bind_port", 50111)),
                )
            )
        except OSError as exc:
            self.fault_sock = None
            xp.log(f"[ISMPU] fault profile UDP listener failed: {exc}")

    def _drain_fault_updates(self):
        if self.fault_sock is None:
            return
        max_packets = max(1, int(self.config.get("fault_udp_max_packets_per_tick", 8)))
        for _index in range(max_packets):
            try:
                packet, addr = self.fault_sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError as exc:
                xp.log(f"[ISMPU] fault UDP recv failed: {exc}")
                break
            reply = self._handle_fault_packet(packet, addr)
            try:
                self.fault_sock.sendto(json.dumps(reply).encode("utf-8"), addr)
            except OSError as exc:
                xp.log(f"[ISMPU] fault UDP reply failed: {exc}")

    def _handle_fault_packet(self, packet, addr):
        try:
            payload = json.loads(packet.decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("payload must be a JSON object")
            action = str(payload.get("action", "set_fault_profile")).lower()
            if action == "ping":
                return {
                    "ok": True,
                    "action": "pong",
                    "bridge_version": BRIDGE_VERSION,
                    "faults_enabled": bool(self.config.get("faults_enabled", False)),
                }
            if action in {"status", "fault_status"}:
                return {
                    "ok": True,
                    "action": "fault_status",
                    "bridge_version": BRIDGE_VERSION,
                    "faults_enabled": bool(self.config.get("faults_enabled", False)),
                    "enabled": sorted(self._active_fault_names()),
                    "runtime": {
                        "reverse_command_ratio": list(getattr(self, "_last_reverse_command", [0.0, 0.0])),
                        "wheel_brake_command_ratio": float(
                            getattr(self, "_last_wheel_brake_command", 0.0)
                        ),
                        "ground_spoiler_command_ratio": float(
                            getattr(self, "_last_ground_spoiler_command", 0.0)
                        ),
                        "nose_gear_override_active": bool(getattr(self, "_nose_gear_override_active", False)),
                        "nose_gear_command_deg": getattr(self, "_last_nose_gear_command_deg", None),
                        "faulted_pitch_command_deg": getattr(self, "_last_faulted_pitch_command_deg", None),
                        "throttle_command_norm": list(getattr(self, "_last_throttle_command", [None, None])),
                        "gear_down_command_blocked": bool(getattr(self, "_gear_down_command_blocked", False)),
                        "gear_handle_down": bool(self._get("gear_handle_status", 1.0) >= 0.5),
                        # The active A330 has nose, left-main, and right-main
                        # gear only. Reading a padded ten-slot buffer can turn
                        # absent entries into false "gear down" evidence.
                        "gear_deploy_ratio_max": max(self._get_float_array("gear_deploy_ratio", 3, 1.0)),
                    },
                }
            if action in {"bridge_status", "dataref_map_status"}:
                return self._bridge_status_reply()
            if action == "set_telemetry_rate":
                requested = payload.get("telemetry_rate_hz", payload.get("value"))
                if isinstance(requested, bool) or not isinstance(requested, (int, float)):
                    raise ValueError("telemetry_rate_hz must be 20 or 50")
                requested = int(requested)
                if requested not in {20, 50}:
                    raise ValueError("telemetry_rate_hz must be 20 or 50")
                on_ground = int(self._get("weight_on_wheels", 0)) > 0
                if bool(self.config.get("enable_control", False)) and not on_ground:
                    raise ValueError("telemetry rate may only change on ground while control is enabled")
                self.config["send_rate_hz"] = float(requested)
                reply = self._bridge_status_reply()
                reply["action"] = "set_telemetry_rate"
                reply["telemetry_rate_hz"] = requested
                reply["on_ground"] = on_ground
                return reply
            if action == "nav_status":
                return self._nav_status_reply()
            if action == "sim_speed_status":
                return self._sim_speed_status_reply()
            if action == "set_sim_speed":
                requested = payload.get("sim_speed", payload.get("value"))
                if isinstance(requested, bool) or not isinstance(requested, (int, float)):
                    raise ValueError("sim_speed must be 1, 2, or 4")
                requested = int(requested)
                if requested not in {1, 2, 4}:
                    raise ValueError("sim_speed must be 1, 2, or 4")
                self._set_int("sim_speed", requested)
                reply = self._sim_speed_status_reply()
                reply["action"] = "set_sim_speed"
                reply["requested_sim_speed"] = requested
                return reply
            if action == "retune_nav1":
                # A teleport can leave the aircraft's radio panel with a
                # stale OBS even though the bridge was tuned at plugin load.
                # Reapply the configured ILS immediately before an episode.
                self._tune_nav1()
                reply = self._nav_status_reply()
                reply["action"] = "retune_nav1"
                reply["retuned"] = True
                return reply
            if action in {"release_flight_controls", "release_flight_controls_after_touchdown"}:
                self._release_flight_controls_after_touchdown()
                return {
                    "ok": True,
                    "action": "release_flight_controls",
                    "bridge_version": BRIDGE_VERSION,
                    "flight_control_overrides_released": True,
                    "ground_deceleration_managed": True,
                }
            if action in {"reset_controls", "release_controls", "reset_episode"}:
                self._reset_controls_for_new_episode()
                return {
                    "ok": True,
                    "action": "reset_controls",
                    "bridge_version": BRIDGE_VERSION,
                    "command_sequence_reset": True,
                    "control_overrides_released": True,
                }
            if action in {"clear", "clear_fault_profile", "disable"}:
                self.config["faults_enabled"] = False
                self.config["fault_profile"] = dict(DEFAULT_CONFIG["fault_profile"])
                self._last_faulted_pitch_command_deg = None
                self._fault_start_sim_time_s = float(self._get("sim_time_s", math.nan))
                return {"ok": True, "action": "clear_fault_profile", "enabled": []}
            if action not in {"set", "set_fault_profile"}:
                raise ValueError(f"unsupported action: {action}")
            profile = payload.get("fault_profile", payload.get("faults", {}))
            if not isinstance(profile, dict):
                raise ValueError("fault_profile must be a JSON object")
            merged = dict(DEFAULT_CONFIG["fault_profile"])
            merged.update(profile)
            enabled = merged.get("enabled", [])
            if not isinstance(enabled, list):
                enabled = []
            merged["enabled"] = [str(item) for item in enabled]
            events = merged.get("events", [])
            merged["events"] = events if isinstance(events, list) else []
            scenario_seed = payload.get("scenario_seed")
            if isinstance(scenario_seed, bool) or not isinstance(scenario_seed, (int, float)):
                scenario_seed = None
            elif isinstance(scenario_seed, float) and not scenario_seed.is_integer():
                scenario_seed = None
            else:
                scenario_seed = int(scenario_seed)
            if scenario_seed is not None:
                merged.setdefault("noise_seed", scenario_seed)
            self.config["fault_profile"] = merged
            self.config["faults_enabled"] = bool(payload.get("faults_enabled", bool(merged["enabled"] or merged["events"])))
            self._last_faulted_pitch_command_deg = None
            self._fault_start_sim_time_s = float(self._get("sim_time_s", math.nan))
            profile_digest = hashlib.sha256(
                json.dumps(merged, ensure_ascii=True, sort_keys=True, separators=(",", ":")).encode("utf-8")
            ).hexdigest()
            xp.log(
                f"[ISMPU] fault profile updated from {addr}: enabled={merged['enabled']} "
                f"seed={scenario_seed} digest={profile_digest[:12]}"
            )
            return {
                "ok": True,
                "action": "set_fault_profile",
                "bridge_version": BRIDGE_VERSION,
                "faults_enabled": bool(self.config.get("faults_enabled", False)),
                "enabled": merged["enabled"],
                "scenario_name": str(payload.get("scenario_name", "")),
                "scenario_seed": scenario_seed,
                "noise_seed": merged.get("noise_seed"),
                "fault_profile_sha256": profile_digest,
                "requested_fault_profile_sha256": payload.get("fault_profile_sha256"),
            }
        except Exception as exc:
            xp.log(f"[ISMPU] fault UDP packet from {addr} ignored: {exc}")
            return {"ok": False, "error": str(exc)}

    def _fault_elapsed_s(self):
        sim_time = float(self._get("sim_time_s", math.nan))
        if math.isfinite(sim_time) and math.isfinite(self._fault_start_sim_time_s):
            return max(0.0, sim_time - self._fault_start_sim_time_s)
        return max(0.0, time.monotonic() - self._start_wall_s)

    def _fault_profile(self):
        profile = self.config.get("fault_profile", {})
        return profile if isinstance(profile, dict) else {}

    def _active_fault_events(self):
        if not self.config.get("faults_enabled", False):
            return []
        profile = self._fault_profile()
        elapsed_s = self._fault_elapsed_s()
        events = []
        for name in profile.get("enabled", []):
            events.append({"type": str(name), "params": profile})
        for item in profile.get("events", []):
            if not isinstance(item, dict):
                continue
            fault_type = str(item.get("type") or item.get("id") or item.get("name") or "")
            if not fault_type:
                continue
            start_s = float(item.get("start_s", item.get("activation_time_s", 0.0)) or 0.0)
            end_raw = item.get("end_s", None)
            end_s = math.inf if end_raw is None else float(end_raw)
            if start_s <= elapsed_s <= end_s:
                params = dict(profile)
                params.update(item.get("params", {}))
                if item.get("side") is not None:
                    params["side"] = item.get("side")
                if item.get("severity") is not None:
                    params["severity"] = item.get("severity")
                events.append({"type": fault_type, "params": params})
        return events

    def _active_fault_names(self):
        return {event["type"] for event in self._active_fault_events()}

    def _fault_active(self, name):
        return name in self._active_fault_names()

    def _fault_param(self, key, default=None):
        value = self._fault_profile().get(key, default)
        for event in self._active_fault_events():
            params = event.get("params", {})
            if key in params:
                value = params[key]
        return value

    def _fault_flags(self):
        flags = 0
        for name in self._active_fault_names():
            flags |= FAULT_BITS.get(name, 0)
        if self._command_timeout_active:
            flags |= FAULT_BITS["command_link_timeout"]
        return flags

    def _fault_noise(self, channel, std):
        if not math.isfinite(std) or std <= 0.0:
            return 0.0
        raw_seed = self._fault_param("noise_seed", 0)
        try:
            seed = int(raw_seed)
        except (TypeError, ValueError):
            seed = 0
        # Quantized simulator time makes sensor noise repeatable for the same
        # scenario seed without coupling it to the bridge's global UDP sequence.
        tick = int(max(0.0, self._fault_elapsed_s()) / 0.05)
        channel_key = sum((index + 1) * ord(char) for index, char in enumerate(str(channel)))
        phase = seed * 0.000013 + tick * 12.9898 + channel_key * 0.078233
        raw = math.sin(phase) * 43758.5453
        unit = (raw - math.floor(raw)) * 2.0 - 1.0
        return unit * std

    def _sensor_bias(self, key, default=0.0):
        biases = self._fault_param("sensor_biases", {})
        if not isinstance(biases, dict):
            return default
        try:
            return float(biases.get(key, default))
        except (TypeError, ValueError):
            return default

    def _apply_sensor_fault(self, key, value, noise_std=0.0):
        if not math.isfinite(value):
            return value
        result = value
        if self._fault_active("sensor_bias"):
            result += self._sensor_bias(key, 0.0)
        if self._fault_active("sensor_noise"):
            result += self._fault_noise(key, noise_std)
        return result

    def _get(self, name, default=math.nan):
        ref = getattr(self, "refs", {}).get(name)
        if ref is None:
            return default
        kind = DATAREFS[name][1]
        try:
            if kind == "d":
                return xp.getDatad(ref)
            if kind == "i":
                return xp.getDatai(ref)
            if kind == "vf":
                values = [0.0]
                count = xp.getDatavf(ref, values, 0, 1)
                return values[0] if count else default
            if kind == "vi":
                values = [0] * 10
                count = xp.getDatavi(ref, values, 0, 10)
                return max(values[:count]) if count else 0
            return xp.getDataf(ref)
        except Exception:
            return default

    def _set_float(self, name, value):
        ref = self.refs.get(name)
        if ref is not None and math.isfinite(value):
            xp.setDataf(ref, float(value))

    def _set_int(self, name, value):
        ref = self.refs.get(name)
        if ref is not None:
            xp.setDatai(ref, int(value))

    def _set_float_array(self, name, values):
        ref = self.refs.get(name)
        if ref is not None:
            xp.setDatavf(ref, [float(value) for value in values], 0, len(values))

    def _get_float_array(self, name, count, default=0.0):
        ref = getattr(self, "refs", {}).get(name)
        if ref is None:
            return [float(default)] * count
        try:
            values = [float(default)] * count
            received = xp.getDatavf(ref, values, 0, count)
            if not received:
                return [float(default)] * count
            # Aircraft expose only their installed gear entries (three for
            # this A330). Do not let initialized tail slots masquerade as
            # deployed gear in runtime safety evidence.
            return values[: int(received)]
        except Exception:
            return [float(default)] * count

    def _dataref_validity_mask(self, names):
        """Return a stable bit mask for the named DataRef group.

        The mask is intentionally based on resolution rather than a transient
        value so that `NaN` remains available to distinguish a bad sample from
        an unresolved map entry in recorded telemetry.
        """
        mask = 0
        for bit, name in enumerate(names):
            if getattr(self, "refs", {}).get(name) is not None:
                mask |= 1 << bit
        return mask

    def _adapter_status(self):
        status = ADAPTER_STATUS_XPLANE_CONNECTED
        if int(self._get("sim_paused", 0)) != 0:
            status |= ADAPTER_STATUS_PAUSED
        if getattr(self, "_missing_datarefs", ()):
            status |= ADAPTER_STATUS_DATAREF_MISSING
        if getattr(self, "_missing_commands", ()):
            status |= ADAPTER_STATUS_COMMAND_MISSING
        if float(self.config.get("send_rate_hz", 0.0)) < 45.0:
            status |= ADAPTER_STATUS_DEGRADED_RATE
        return status

    def _dataref_map_checksum(self):
        canonical = "\n".join(
            "{}:{}:{}".format(name, path, kind)
            for name, (path, kind) in sorted(DATAREFS.items())
        ) + "\n" + "\n".join("{}:{}".format(name, path) for name, path in sorted(COMMANDS.items()))
        return zlib.crc32(canonical.encode("ascii")) & 0xFFFFFFFF

    def _bridge_status_reply(self):
        """Return the resolved mapping and timing mode without changing the sim."""
        frame_period_s = self._json_number(self._get("sim_frame_period_s", math.nan))
        frame_rate_hz = None
        if frame_period_s is not None and frame_period_s > 0.0:
            frame_rate_hz = 1.0 / frame_period_s
        return {
            "ok": True,
            "action": "bridge_status",
            "bridge_version": BRIDGE_VERSION,
            "critical_mapping_ready": bool(getattr(self, "_critical_mapping_ready", False)),
            "telemetry_rate_hz": float(self.config.get("send_rate_hz", 0.0)),
            "sim_frame_period_s": frame_period_s,
            "sim_frame_rate_hz": frame_rate_hz,
            "adapter_status": self._adapter_status(),
            "dataref_map": {
                "map_revision": 1,
                "dataref_total": len(DATAREFS),
                "missing_datarefs": list(getattr(self, "_missing_datarefs", ())),
                "command_total": len(COMMANDS),
                "missing_commands": list(getattr(self, "_missing_commands", ())),
                "checksum": self._dataref_map_checksum(),
            },
        }

    def _send_dataref_map_status(self, force=False):
        now = time.monotonic()
        interval_s = max(float(self.config.get("dataref_map_status_interval_s", 5.0)), 0.25)
        if not force and now - self._last_dataref_map_status_send_s < interval_s:
            return
        payload = struct.pack(
            DATAREF_MAP_STATUS_FORMAT,
            1,
            len(DATAREFS),
            len(self._missing_datarefs),
            len(COMMANDS),
            len(self._missing_commands),
            self._adapter_status(),
            self._dataref_map_checksum(),
        )
        self.sequence += 1
        try:
            self.state_sock.sendto(
                pack_packet(
                    MSG_DATAREF_MAP_STATUS,
                    payload,
                    self.sequence,
                    int(self.config["source_id"]),
                ),
                self.state_target,
            )
            self._last_dataref_map_status_send_s = now
        except OSError as exc:
            xp.log(f"[ISMPU] DataRef-map status send failed to {self.state_target}: {exc}")

    def _command_once(self, name):
        command = self.commands.get(name)
        if command is not None:
            xp.commandOnce(command)

    def _distance_to_threshold_m(self):
        latitude_deg = float(self._get("latitude_deg", math.nan))
        longitude_deg = float(self._get("longitude_deg", math.nan))
        dme_nm = self._get("hsi_dme_nm")
        distance_m, _ = runway_threshold_distance_m(
            latitude_deg,
            longitude_deg,
            self.config.get("runway", {}),
            dme_nm,
        )
        return distance_m

    def _distance_to_threshold_source(self):
        latitude_deg = float(self._get("latitude_deg", math.nan))
        longitude_deg = float(self._get("longitude_deg", math.nan))
        dme_nm = self._get("hsi_dme_nm")
        _, source = runway_threshold_distance_m(
            latitude_deg,
            longitude_deg,
            self.config.get("runway", {}),
            dme_nm,
        )
        return source

    @staticmethod
    def _json_number(value):
        try:
            numeric = float(value)
        except (TypeError, ValueError):
            return None
        return numeric if math.isfinite(numeric) else None

    def _nav_status_reply(self):
        """Return raw NAV/ILS evidence without altering simulator state."""
        hsi_vdef = self._json_number(self._get("hsi_vdef_dots", math.nan))
        nav1_vdef = self._json_number(self._get("nav1_vdef_dots", math.nan))
        legacy_vdef = self._json_number(self._get("nav1_vdef_dot_old", math.nan))
        hsi_hdef = self._json_number(self._get("hsi_hdef_dots", math.nan))
        nav1_hdef = self._json_number(self._get("nav1_hdef_dots", math.nan))
        legacy_hdef = self._json_number(self._get("nav1_hdef_dot_old", math.nan))

        def selected(candidates):
            for source, value in candidates:
                if value is not None:
                    return source, value
            return None, None

        selected_gs_source, selected_gs_dots = selected(
            (
                ("hsi_vdef_dots", hsi_vdef),
                ("nav1_vdef_dots", nav1_vdef),
                ("nav1_vdef_dot_old", legacy_vdef),
            )
        )
        selected_loc_source, selected_loc_dots = selected(
            (
                ("hsi_hdef_dots", hsi_hdef),
                ("nav1_hdef_dots", nav1_hdef),
                ("nav1_hdef_dot_old", legacy_hdef),
            )
        )
        nav_frequency = self._json_number(self._get("nav1_freq_hz", math.nan))
        return {
            "ok": True,
            "action": "nav_status",
            "bridge_version": BRIDGE_VERSION,
            "sim_time_s": self._json_number(self._get("sim_time_s", math.nan)),
            "position": {
                "distance_to_threshold_m": self._json_number(self._distance_to_threshold_m()),
                "distance_to_threshold_source": self._distance_to_threshold_source(),
                "baro_altitude_m": self._json_number(self._get("baro_altitude_m", math.nan)),
                "radio_altitude_m": self._json_number(self._get("radio_altitude_ft", math.nan) * FT_TO_M),
            },
            "runway": dict(self.config.get("runway", {})),
            "nav1": {
                "frequency_hz_10khz": nav_frequency,
                "frequency_mhz": None if nav_frequency is None else nav_frequency / 100.0,
                "obs_magnetic_deg": self._json_number(self._get("nav1_obs_degm", math.nan)),
                "obs_true_deg": self._json_number(self._get("nav1_obs_degt", math.nan)),
                "course_magnetic_deg": self._json_number(self._get("nav1_course_degm", math.nan)),
            },
            "glideslope": {
                "selected_source": selected_gs_source,
                "selected_dots": selected_gs_dots,
                "slope_deg": self._json_number(self._get("nav1_slope_degt", math.nan)),
                "hsi_vdef_dots": hsi_vdef,
                "nav1_vdef_dots": nav1_vdef,
                "nav1_vdef_dot_old": legacy_vdef,
                "hsi_display_vertical": self._json_number(self._get("hsi_display_vertical_pilot", math.nan)),
                "nav1_display_vertical": self._json_number(self._get("nav1_display_vertical", math.nan)),
                "hsi_flag": self._json_number(self._get("hsi_flag_glideslope_pilot", math.nan)),
                "nav1_flag": self._json_number(self._get("nav1_flag_glideslope", math.nan)),
            },
            "localizer": {
                "selected_source": selected_loc_source,
                "selected_dots": selected_loc_dots,
                "hsi_hdef_dots": hsi_hdef,
                "nav1_hdef_dots": nav1_hdef,
                "nav1_hdef_dot_old": legacy_hdef,
            },
        }

    def _sim_speed_status_reply(self):
        return {
            "ok": True,
            "action": "sim_speed_status",
            "bridge_version": BRIDGE_VERSION,
            "sim_speed": int(self._get("sim_speed", 1)),
            "sim_speed_actual": self._json_number(self._get("sim_speed_actual", math.nan)),
            "sim_speed_actual_ogl": self._json_number(
                self._get("sim_speed_actual_ogl", math.nan)
            ),
        }

    def _first_finite_dataref(self, *names):
        for name in names:
            value = float(self._get(name, math.nan))
            if math.isfinite(value):
                return value
        return math.nan

    def _localizer_deflection_dots(self):
        return self._first_finite_dataref(
            "hsi_hdef_dots",
            "nav1_hdef_dots",
            "nav1_hdef_dot_old",
        )

    def _glideslope_deflection_dots(self):
        return self._first_finite_dataref(
            "hsi_vdef_dots",
            "nav1_vdef_dots",
            "nav1_vdef_dot_old",
        )

    def _air_or_ground_speed_kts(self):
        ias_kias = float(self._get("indicated_airspeed_kias", math.nan))
        ground_speed_kts = float(self._get("ground_speed_mps", math.nan)) / KT_TO_MPS
        return max(
            ias_kias if math.isfinite(ias_kias) else 0.0,
            ground_speed_kts if math.isfinite(ground_speed_kts) else 0.0,
        )

    @staticmethod
    def _mean_finite(values):
        finite = [float(value) for value in values if math.isfinite(float(value))]
        return math.nan if not finite else sum(finite) / len(finite)

    def _gear_feedback(self):
        ratios = self._get_float_array("gear_deploy_ratio", 3, math.nan)
        per_gear = []
        for ratio in ratios[:3]:
            if not math.isfinite(ratio):
                per_gear.append(0)
            elif ratio >= 0.98:
                per_gear.append(3)
            elif ratio <= 0.02:
                per_gear.append(1)
            else:
                per_gear.append(2)
        per_gear.extend([0] * (3 - len(per_gear)))
        observed = [status for status in per_gear if status]
        if not observed:
            combined = 0
        elif all(status == 3 for status in observed):
            combined = 3
        elif all(status == 1 for status in observed):
            combined = 1
        elif self._fault_active("gear_misconfig"):
            combined = 4
        else:
            combined = 2
        return combined, per_gear

    def _runway_condition_feedback(self):
        friction = self._fault_param("runway_friction_coeff", None)
        if not isinstance(friction, (int, float)) or not math.isfinite(float(friction)):
            friction = self.config.get("runway_default_friction_coeff", math.nan)
        water_depth = self._fault_param("water_depth_mm", None)
        if not isinstance(water_depth, (int, float)) or not math.isfinite(float(water_depth)):
            water_depth = self.config.get("runway_default_water_depth_mm", math.nan)
        friction = float(friction)
        water_depth = float(water_depth)
        if self._fault_active("runway_low_friction"):
            condition = 4 if friction < 0.25 else 1
        elif math.isfinite(water_depth) and water_depth > 0.0:
            condition = 2
        else:
            condition = 0
        aquaplaning = 0.0
        if math.isfinite(water_depth) and water_depth > 0.0:
            aquaplaning = clamp(water_depth / 5.0, 0.0, 1.0)
        if self._fault_active("hydroplaning_risk"):
            aquaplaning = max(aquaplaning, 1.0)
        return condition, friction, water_depth, aquaplaning

    def _engine_fault_statuses(self):
        """Expose the degraded side without changing the UDP packet layout."""
        left_failed = self._fault_active("engine_fail_left")
        right_failed = self._fault_active("engine_fail_right")
        asymmetry_active = self._fault_active("engine_asymmetry")
        asymmetry_side = str(
            self._fault_param(
                "engine_asymmetry_side",
                self._fault_param("side", "left"),
            )
        ).strip().lower()

        # Status values are already part of V3: 1 normal, 2 degraded, 3 failed.
        # Reporting the affected side lets the common engine profile compensate
        # either left or right failure without per-scenario PID coefficients.
        left_status = 3 if left_failed else (2 if asymmetry_active and asymmetry_side == "left" else 1)
        right_status = 3 if right_failed else (2 if asymmetry_active and asymmetry_side == "right" else 1)
        return left_status, right_status

    def _state_extension(self, distance_to_threshold_m, hdef, vdef):
        """Build the append-only V3 telemetry groups from the resolved map."""
        runway = self.config["runway"]
        gear_status, per_gear = self._gear_feedback()
        nose_wheel = self._get_float_array("tire_steer_actual_deg", 1, math.nan)
        n1 = self._get_float_array("engine_n1_pct", 2, math.nan)
        throttle = self._get_float_array("throttle_ratio", 2, math.nan)
        reverse = self._get_float_array("reverse_deploy_ratio", 2, math.nan)
        aileron = self._get_float_array("wing_aileron_deg", 48, math.nan)
        elevator = self._get_float_array("wing_elevator_deg", 48, math.nan)
        rudder = self._get_float_array("wing_rudder_deg", 48, math.nan)
        turbulence = self._get_float_array("turbulence", 13, math.nan)
        gust_mps = 0.0
        if self._fault_active("wind_gust"):
            gust_mps = max(float(self._fault_param("gust_kt", 0.0) or 0.0), 0.0) * KT_TO_MPS
        precipitation_ratio = float(self._get("precipitation_ratio", math.nan))
        precipitation_type = 1 if math.isfinite(precipitation_ratio) and precipitation_ratio > 0.0 else 0
        condition, friction, water_depth, aquaplaning = self._runway_condition_feedback()
        fault_flags = self._fault_flags()
        stabilizer_fault = self._fault_active("stabilizer_bias") or self._fault_active("stabilizer_jam")
        stabilizer_status = 3 if self._fault_active("stabilizer_jam") else (1 if stabilizer_fault else 0)
        nose_status = 3 if self._fault_active("nose_gear_jam") else 1
        engine_left_status, engine_right_status = self._engine_fault_statuses()
        engine_fault = self._fault_active("engine_asymmetry") or self._fault_active("engine_fail_left") or self._fault_active("engine_fail_right")
        reverse_fault = self._fault_active("reverse_fault") or self._fault_active("reverse_left_fault") or self._fault_active("reverse_right_fault")
        reverse_left_status = 3 if self._fault_active("reverse_fault") or self._fault_active("reverse_left_fault") else (2 if len(reverse) and math.isfinite(reverse[0]) and reverse[0] > 0.05 else 0)
        reverse_right_status = 3 if self._fault_active("reverse_fault") or self._fault_active("reverse_right_fault") else (2 if len(reverse) > 1 and math.isfinite(reverse[1]) and reverse[1] > 0.05 else 0)
        return (
            int(fault_flags),
            zlib.crc32(str(runway.get("id", "")).encode("ascii", "ignore")) & 0xFFFF,
            float(runway.get("width_m", math.nan)),
            float(runway.get("length_m", math.nan)),
            float(distance_to_threshold_m) if int(self._get("weight_on_wheels", 0)) else math.nan,
            gear_status,
            per_gear[0],
            per_gear[1],
            per_gear[2],
            nose_wheel[0] if nose_wheel else math.nan,
            float(self._get("flap_actual_ratio", math.nan)) * 100.0,
            float(self._get("elevator_trim", math.nan)),
            stabilizer_status,
            self._mean_finite(elevator),
            self._mean_finite(aileron[: len(aileron) // 2]),
            self._mean_finite(aileron[len(aileron) // 2 :]),
            self._mean_finite(rudder),
            n1[0] / 100.0 if n1 else math.nan,
            n1[1] / 100.0 if len(n1) > 1 else math.nan,
            engine_left_status,
            engine_right_status,
            throttle[0] if throttle else math.nan,
            throttle[1] if len(throttle) > 1 else math.nan,
            reverse_left_status,
            reverse_right_status,
            float(self._get("left_brake_ratio", math.nan)) * 100.0,
            float(self._get("right_brake_ratio", math.nan)) * 100.0,
            float(self._get("speedbrake_ratio", math.nan)) * 100.0,
            gust_mps,
            clamp(self._mean_finite(turbulence) / 10.0, 0.0, 1.0),
            float(self._get("visibility_reported_sm", math.nan)) * 1609.344,
            precipitation_type,
            precipitation_ratio,
            condition,
            friction,
            water_depth,
            aquaplaning,
            float(self._get("surface_temperature_c", math.nan)),
            int(engine_fault),
            int(self._fault_active("gear_misconfig")),
            int(stabilizer_fault),
            int(self._fault_active("nose_gear_jam")),
            int(reverse_fault),
            int(math.isfinite(hdef) and not self._fault_active("loc_invalid")),
            int(math.isfinite(vdef) and not self._fault_active("gs_invalid")),
            self._dataref_validity_mask(NAV_VALIDITY_DATAREFS),
            self._dataref_validity_mask(ACTUATOR_VALIDITY_DATAREFS),
            self._dataref_validity_mask(ENVIRONMENT_VALIDITY_DATAREFS),
            self._adapter_status(),
        )

    def _send_state(self):
        runway_heading = float(self.config["runway"]["heading_deg"])
        latitude_deg = float(self._get("latitude_deg"))
        longitude_deg = float(self._get("longitude_deg"))
        yaw = float(self._get("yaw_deg"))
        wind_dir = float(self._get("wind_dir_deg"))
        wind_speed = float(self._get("wind_speed_kts")) * KT_TO_MPS
        if self._fault_active("wind_gust"):
            gust_mps = float(self._fault_param("gust_kt", 12.0) or 0.0) * KT_TO_MPS
            wind_speed += max(0.0, gust_mps) * (0.5 + 0.5 * math.sin(self._fault_elapsed_s() * 2.3))
            wind_dir += float(self._fault_param("gust_dir_delta_deg", 0.0) or 0.0)
        wind_delta = math.radians(angle_diff_deg(wind_dir, runway_heading))

        hdef = self._localizer_deflection_dots()
        vdef = self._glideslope_deflection_dots()
        if self._fault_active("loc_invalid"):
            hdef = math.nan
        elif self._fault_active("loc_bias") or self._fault_active("sensor_bias") or self._fault_active("sensor_noise"):
            hdef = self._apply_sensor_fault("hdef_dots", float(hdef), float(self._fault_param("sensor_noise_std", 0.0)))
            if self._fault_active("loc_bias"):
                hdef += float(self._fault_param("loc_bias_dots", 0.0) or 0.0)
        if self._fault_active("gs_invalid"):
            vdef = math.nan
        elif self._fault_active("gs_bias") or self._fault_active("sensor_bias") or self._fault_active("sensor_noise"):
            vdef = self._apply_sensor_fault("vdef_dots", float(vdef), float(self._fault_param("sensor_noise_std", 0.0)))
            if self._fault_active("gs_bias"):
                vdef += float(self._fault_param("gs_bias_dots", 0.0) or 0.0)

        lateral_deviation_m, geometric_distance_m = runway_track_errors(
            latitude_deg,
            longitude_deg,
            self.config["runway"],
        )
        distance_to_threshold_m, _distance_to_threshold_source = runway_threshold_distance_m(
            latitude_deg,
            longitude_deg,
            self.config["runway"],
            self._get("hsi_dme_nm"),
        )
        radio_altitude_m = self._apply_sensor_fault(
            "radio_altitude_m",
            float(self._get("radio_altitude_ft")) * FT_TO_M,
            float(self._fault_param("sensor_noise_std", 0.0)) * 4.0,
        )
        baro_altitude_m = self._apply_sensor_fault(
            "altitude_m",
            float(self._get("baro_altitude_m")),
            float(self._fault_param("sensor_noise_std", 0.0)) * 8.0,
        )
        indicated_airspeed_mps = self._apply_sensor_fault(
            "ias_mps",
            float(self._get("indicated_airspeed_kias")) * KIAS_TO_MPS,
            float(self._fault_param("sensor_noise_std", 0.0)) * 2.0,
        )

        values = (
            float(self._get("sim_time_s", 0.0)),
            1,
            int(self._get("weight_on_wheels", 0)),
            latitude_deg,
            longitude_deg,
            float(self._get("local_x_m")),
            float(self._get("local_y_m")),
            float(self._get("local_z_m")),
            radio_altitude_m,
            baro_altitude_m,
            indicated_airspeed_mps,
            float(self._get("true_airspeed_mps")),
            float(self._get("ground_speed_mps")),
            float(self._get("vertical_speed_mps")),
            float(self._get("pitch_deg")),
            float(self._get("roll_deg")),
            yaw,
            float(self._get("p_deg_s")),
            float(self._get("q_deg_s")),
            float(self._get("r_deg_s")),
            float(self._get("normal_accel_g")),
            float(self._get("longitudinal_accel_g")) * G0,
            float(self._get("lateral_accel_g")) * G0,
            angle_diff_deg(yaw, runway_heading),
            float(lateral_deviation_m),
            float(hdef),
            float(vdef),
            float(distance_to_threshold_m),
            runway_heading,
            wind_dir,
            wind_speed,
            wind_speed * math.sin(wind_delta),
            wind_speed * math.cos(wind_delta),
            float(self._get("yoke_pitch_ratio", math.nan)),
            float(self._get("cockpit_yoke_pitch_ratio", math.nan)),
            float(self._get("elevator_trim", math.nan)),
            float(self._get("override_joystick", math.nan)),
            float(self._get("override_joystick_pitch", math.nan)),
            float(self._get("override_joystick_roll", math.nan)),
            float(self._get("override_joystick_heading", math.nan)),
        ) + self._state_extension(distance_to_threshold_m, hdef, vdef)
        payload = struct.pack(SIM_STATE_FORMAT, *values)
        self.sequence += 1
        packet = pack_packet(
            MSG_SIMULATOR_STATE,
            payload,
            self.sequence,
            int(self.config["source_id"]),
            self._fault_flags() & 0xFFFFFFFF,
        )
        try:
            self.state_sock.sendto(packet, self.state_target)
        except OSError as exc:
            # Windows can report WSAECONNRESET after a short-lived telemetry
            # probe closes its UDP port.  Telemetry is best-effort: keep the
            # flight loop alive and retry on the next scheduled packet, where
            # the controller will already own the port again.
            self._state_send_error_count += 1
            now = time.monotonic()
            if now - self._last_state_send_error_s >= 2.0:
                xp.log(
                    f"[ISMPU] telemetry send failed to {self.state_target}: {exc}; "
                    "will retry"
                )
                self._last_state_send_error_s = now

    def _auto_tune_nav(self):
        if not self.config.get("auto_tune_nav1", False):
            return
        self._tune_nav1()

    def _tune_nav1(self):
        frequency = int(self.config["nav1_freq_hz_10khz"])
        configured_true_course = float(self.config["nav1_obs_deg"])
        self._set_int("nav1_freq_hz", frequency)
        self._set_int("nav1_frequency_hz_cockpit2", frequency)
        # The facility course DataRef is magnetic.  Do not write the derived
        # true/course indicators: doing so shifts OBS by local variation.
        facility_magnetic_course = float(self._get("nav1_course_degm", math.nan))
        if math.isfinite(facility_magnetic_course):
            self._set_float("nav1_obs_degm", facility_magnetic_course)
            self._set_float("nav1_obs_deg_mag_pilot", facility_magnetic_course)
        else:
            xp.log("[ISMPU] NAV1 course unavailable after frequency tune; leaving OBS unchanged")
        xp.log(
            "[ISMPU] NAV1 tuned to {:.2f} MHz, requested {:.3f} true, facility {:.3f} magnetic".format(
                frequency / 100.0,
                configured_true_course,
                facility_magnetic_course,
            )
        )

    def _manage_gear(self):
        self._gear_down_command_blocked = False
        if not self.config.get("enable_control", False) or not self.config.get("managed_gear", False):
            return
        if self._fault_active("gear_misconfig") and str(self._fault_param("gear_fault_mode", "block_down")) == "block_down":
            self._gear_down_command_blocked = True
            return
        distance_m = self._distance_to_threshold_m()
        gear_down_distance_m = float(self.config.get("gear_down_distance_m", math.inf))
        if math.isfinite(distance_m) and distance_m <= gear_down_distance_m:
            self._command_once("gear_down")

    def _drain_commands(self):
        while True:
            try:
                packet, _addr = self.command_sock.recvfrom(2048)
            except BlockingIOError:
                break
            try:
                message_type, sequence, source_id, payload = unpack_packet(packet)
            except Exception as exc:
                # A packet whose header/CRC cannot be authenticated must not be
                # able to release controls or refresh the watchdog.
                xp.log(f"[ISMPU] command packet ignored: {exc}")
                continue
            if message_type != MSG_CONTROL_COMMAND:
                continue
            if self._command_source_id is not None and source_id != self._command_source_id:
                xp.log(
                    "[ISMPU] command packet ignored: source_id {} does not match {}".format(
                        source_id,
                        self._command_source_id,
                    )
                )
                continue
            if self._last_command_sequence is not None and not sequence_is_newer(
                sequence,
                self._last_command_sequence,
            ):
                xp.log(
                    "[ISMPU] command packet ignored: sequence {} is not newer than {}".format(
                        sequence,
                        self._last_command_sequence,
                    )
                )
                continue
            try:
                self._validate_control_payload(payload)
                self._apply_command(payload)
                if self._command_source_id is None:
                    self._command_source_id = source_id
                self._last_command_sequence = sequence
                self._last_command_wall_s = time.monotonic()
                self._command_timeout_active = False
            except Exception as exc:
                # A semantically invalid command from the configured/learned
                # controller is a fail-safe event. Unknown sources cannot force
                # a release denial-of-service because they are filtered above.
                if self._command_source_id is not None:
                    self._release_overrides()
                xp.log(f"[ISMPU] command packet ignored: {exc}")

    def _manage_command_timeout(self):
        if not self.config.get("enable_control", False) or not self.config.get("command_timeout_enabled", True):
            return
        if self._fault_active("command_link_timeout"):
            self._command_timeout_active = True
            self._release_overrides()
            return
        timeout_s = max(float(self.config.get("command_timeout_s", 0.35)), 0.05)
        age_s = time.monotonic() - self._last_command_wall_s
        self._command_timeout_active = age_s > timeout_s
        if self._command_timeout_active:
            self._release_overrides()

    def _faulted_axis_command(self, pitch_cmd, roll_cmd, rudder_cmd):
        effectiveness = 1.0
        if self._fault_active("control_degradation"):
            effectiveness *= clamp(float(self._fault_param("control_effectiveness", 1.0)), 0.0, 1.0)
        pitch_cmd *= effectiveness * clamp(float(self._fault_param("pitch_effectiveness", 1.0)), 0.0, 1.0)
        roll_cmd *= effectiveness * clamp(float(self._fault_param("roll_effectiveness", 1.0)), 0.0, 1.0)
        rudder_cmd *= effectiveness * clamp(float(self._fault_param("rudder_effectiveness", 1.0)), 0.0, 1.0)
        if self._fault_active("stabilizer_bias"):
            pitch_cmd += float(self._fault_param("stabilizer_bias_deg", 0.0) or 0.0)
        if self._fault_active("stabilizer_jam"):
            pitch_cmd = float(self._fault_param("stabilizer_jam_position_deg", 0.0) or 0.0)
        self._last_faulted_pitch_command_deg = pitch_cmd
        return pitch_cmd, roll_cmd, rudder_cmd

    def _faulted_throttle_pair(self, left_throttle, right_throttle):
        left = clamp(left_throttle, 0.0, 1.0)
        right = clamp(right_throttle, 0.0, 1.0)
        if self._fault_active("engine_asymmetry"):
            side = str(self._fault_param("engine_asymmetry_side", self._fault_param("side", "left")))
            scale = clamp(1.0 - float(self._fault_param("engine_asymmetry_ratio", 0.25)), 0.0, 1.0)
            if side == "right":
                right *= scale
            else:
                left *= scale
        left *= clamp(float(self._fault_param("engine_left_scale", 1.0)), 0.0, 1.0)
        right *= clamp(float(self._fault_param("engine_right_scale", 1.0)), 0.0, 1.0)
        if self._fault_active("engine_fail_left"):
            left = 0.0
        if self._fault_active("engine_fail_right"):
            right = 0.0
        return left, right

    def _apply_throttle_pair(self, left_throttle, right_throttle):
        left, right = self._faulted_throttle_pair(left_throttle, right_throttle)
        self._last_throttle_command = [left, right]
        if self.config.get("force_autothrottle_off", True):
            self._set_int("autothrottle_enabled", -1)
        if self.config.get("override_throttles", True):
            self._set_int("override_throttles", 1)
            throttle_array = [0.0] * 16
            throttle_array[0] = left
            throttle_array[1] = right
            self._set_float_array("engine_thro_use", throttle_array)
            self._set_float_array("engine_thro", throttle_array)
            self._set_float_array("throttle_ratio", throttle_array)
        self._set_float("throttle_ratio_all", max(left, right))

    def _apply_throttle_rate_pair(self, left_rate_deg_s, right_rate_deg_s):
        """Integrate signed throttle-lever rates into independent commands.

        The wire contract carries lever rates in degrees per second.  The
        bridge owns the local, bounded integration because X-Plane exposes
        normalized throttle ratios rather than a rate actuator.
        """
        now_s = time.monotonic()
        previous_s = float(getattr(self, "_last_throttle_rate_wall_s", now_s - 0.05))
        dt_s = clamp(now_s - previous_s, 0.005, 0.5)
        full_scale_deg = max(float(self.config.get("throttle_lever_full_scale_deg", 90.0)), 1.0)
        previous = list(getattr(self, "_last_throttle_command", [None, None]))
        throttle_values = self._get_float_array("throttle_ratio", 2)
        targets = []
        for index, rate in enumerate((left_rate_deg_s, right_rate_deg_s)):
            base = previous[index] if index < len(previous) else None
            if not isinstance(base, (int, float)) or not math.isfinite(base):
                base = throttle_values[index] if index < len(throttle_values) else 0.0
            targets.append(clamp(float(base) + float(rate) * dt_s / full_scale_deg, 0.0, 1.0))
        self._last_throttle_rate_wall_s = now_s
        self._apply_throttle_pair(targets[0], targets[1])

    def _external_ground_controls_allowed(self):
        return self.config.get("enable_control", False) and int(self._get("weight_on_wheels", 0)) > 0

    def _apply_external_reverse(self, left_enabled, right_enabled):
        self._external_reverse_active = bool(left_enabled or right_enabled)
        if not self._external_ground_controls_allowed():
            self._external_reverse_active = False
            self._set_float_array("throttle_jet_rev_ratio", [0.0] * 16)
            self._set_float("throttle_jet_rev_ratio_all", 0.0)
            return
        ratio = clamp(float(self.config.get("external_reverse_ratio", 0.45)), 0.0, 1.0)
        left = ratio if left_enabled else 0.0
        right = ratio if right_enabled else 0.0
        fault_scale = clamp(float(self._fault_param("reverse_scale", 0.0)), 0.0, 1.0)
        if self._fault_active("reverse_fault") or self._fault_active("reverse_left_fault"):
            left *= fault_scale
        if self._fault_active("reverse_fault") or self._fault_active("reverse_right_fault"):
            right *= fault_scale
        if self.config.get("force_autothrottle_off", True):
            self._set_int("autothrottle_enabled", -1)
        if self.config.get("override_throttles", True):
            self._set_int("override_throttles", 1)
            self._set_float_array("engine_thro_use", [0.0] * 16)
            self._set_float_array("engine_thro", [0.0] * 16)
            self._set_float_array("throttle_ratio", [0.0] * 16)
        reverse_values = [0.0] * 16
        reverse_values[0] = -left
        reverse_values[1] = -right
        self._last_reverse_command = [reverse_values[0], reverse_values[1]]
        self._set_float_array("throttle_jet_rev_ratio", reverse_values)
        self._set_float("throttle_jet_rev_ratio_all", 0.0)

    def _apply_external_wheel_brakes(self, left_mm, right_mm):
        self._external_wheel_brakes_active = self._external_ground_controls_allowed()
        if not self._external_wheel_brakes_active:
            self._set_float("left_brake_ratio", 0.0)
            self._set_float("right_brake_ratio", 0.0)
            self._set_float("wheel_brake_ratio", 0.0)
            self._set_int("override_toe_brakes", 0)
            return
        full_scale_mm = max(float(self.config.get("external_brake_full_scale_mm", 55.0)), 1.0)
        left = clamp(float(left_mm) / full_scale_mm, 0.0, 1.0)
        right = clamp(float(right_mm) / full_scale_mm, 0.0, 1.0)
        if self._fault_active("brake_degradation"):
            scale = clamp(float(self._fault_param("brake_scale", 0.5)), 0.0, 1.0)
            left *= scale
            right *= scale
        if self._fault_active("brake_asymmetry"):
            left *= clamp(float(self._fault_param("left_brake_scale", 1.0)), 0.0, 1.0)
            right *= clamp(float(self._fault_param("right_brake_scale", 1.0)), 0.0, 1.0)
        self._last_wheel_brake_command = max(left, right)
        self._set_int("override_toe_brakes", 1)
        self._set_float("left_brake_ratio", left)
        self._set_float("right_brake_ratio", right)
        self._set_float("wheel_brake_ratio", max(left, right))

    def _apply_external_tiller(self, tiller_mm):
        self._external_tiller_active = self._external_ground_controls_allowed()
        if not self._external_tiller_active:
            self._set_int("override_wheel_steer", 0)
            return
        full_scale_mm = max(float(self.config.get("external_tiller_full_scale_mm", 55.0)), 1.0)
        max_steer_deg = max(float(self.config.get("external_tiller_max_steer_deg", 70.0)), 1.0)
        gear_index = int(self.config.get("nose_gear_index", 0))
        commands = self._get_float_array("tire_steer_command_deg", 10)
        if gear_index < 0 or gear_index >= len(commands):
            raise ValueError("nose gear index is outside the steering command array")
        requested = clamp(float(tiller_mm) / full_scale_mm, -1.0, 1.0) * max_steer_deg
        commands[gear_index] = self._faulted_nose_gear_target(requested)
        self._set_int("override_wheel_steer", 1)
        self._set_float_array("tire_steer_command_deg", commands)
        self._set_float_array("tire_steer_actual_deg", list(commands))
        self._nose_gear_override_active = True
        self._last_nose_gear_command_deg = commands[gear_index]

    def _manage_flaps(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_flaps", False):
            return
        ias_kias = float(self._get("indicated_airspeed_kias", math.nan))
        if not math.isfinite(ias_kias):
            return
        distance_m = self._distance_to_threshold_m()
        profile = self.config.get("managed_flaps_profile", [])
        target_ratio = None
        if math.isfinite(distance_m) and profile:
            for item in profile:
                try:
                    if distance_m <= float(item["max_distance_m"]) and ias_kias <= float(item["max_kias"]):
                        target_ratio = max(float(item["ratio"]), target_ratio if target_ratio is not None else 0.0)
                except (KeyError, TypeError, ValueError):
                    continue
        if target_ratio is None:
            schedule = self.config.get("managed_flaps_schedule", [])
            for item in schedule:
                try:
                    if ias_kias <= float(item["max_kias"]):
                        target_ratio = float(item["ratio"])
                        break
                except (KeyError, TypeError, ValueError):
                    continue
        if target_ratio is None:
            return
        target_ratio = clamp(target_ratio, 0.0, 1.0)
        if self._fault_active("flap_misconfig"):
            target_ratio = min(target_ratio, clamp(float(self._fault_param("flap_limit_ratio", 0.5)), 0.0, 1.0))
        self._set_float("flap_handle_request_ratio", target_ratio)
        self._set_float("flightmodel_flap_request", target_ratio)

    def _managed_speedbrake_ratio(self, commanded_ratio):
        ratio = clamp(commanded_ratio, 0.0, clamp(float(self.config.get("max_speedbrake_ratio", 0.65)), 0.0, 1.0))
        if not self.config.get("managed_speedbrake", True):
            return ratio
        distance_m = self._distance_to_threshold_m()
        vdef = self._glideslope_deflection_dots()
        cutout_distance_m = float(self.config.get("speedbrake_low_glideslope_cutout_distance_m", 6000.0))
        cutout_vdef = float(self.config.get("speedbrake_low_glideslope_cutout_vdef_dots", -1.0))
        if math.isfinite(distance_m) and distance_m <= cutout_distance_m and math.isfinite(vdef) and vdef <= cutout_vdef:
            return 0.0
        if self._fault_active("speedbrake_degradation"):
            ratio *= clamp(float(self._fault_param("speedbrake_scale", 0.5)), 0.0, 1.0)
        return ratio

    def _manage_ground_spoilers(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_ground_spoilers", True):
            self._last_ground_spoiler_command = 0.0
            return
        on_ground = int(self._get("weight_on_wheels", 0)) > 0
        if not on_ground:
            self._last_ground_spoiler_command = 0.0
            return
        speed_kts = self._air_or_ground_speed_kts()
        min_kias = max(float(self.config.get("ground_spoiler_min_kias", 40.0)), 0.0)
        if speed_kts < min_kias:
            self._last_ground_spoiler_command = 0.0
            return
        target_ratio = clamp(float(self.config.get("ground_spoiler_ratio", 1.0)), 0.0, 1.0)
        self._last_ground_spoiler_command = target_ratio
        self._set_float("speedbrake_ratio", target_ratio)

    def _manage_touchdown_pitch_damping(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_touchdown_pitch_damping", True):
            return
        on_ground = int(self._get("weight_on_wheels", 0)) > 0
        if not on_ground:
            return
        speed_kts = self._air_or_ground_speed_kts()
        min_kias = max(float(self.config.get("touchdown_pitch_damping_min_kias", 40.0)), 0.0)
        if speed_kts < min_kias:
            return
        pitch_ratio = clamp(float(self.config.get("touchdown_pitch_damping_ratio", -0.10)), -0.35, 0.10)
        self._set_int("override_joystick", 1)
        self._set_int("override_joystick_pitch", 1)
        self._set_float("yoke_pitch_ratio", pitch_ratio)
        self._set_float("cockpit_yoke_pitch_ratio", pitch_ratio)
        if self.config.get("touchdown_throttle_idle", True):
            if self.config.get("force_autothrottle_off", True):
                self._set_int("autothrottle_enabled", -1)
            if self.config.get("override_throttles", True):
                self._set_int("override_throttles", 1)
                idle_values = [0.0] * 16
                self._set_float_array("engine_thro_use", idle_values)
                self._set_float_array("engine_thro", idle_values)
                self._set_float_array("throttle_ratio", idle_values)
            self._set_float("throttle_ratio_all", 0.0)

    def _manage_reverse(self):
        if getattr(self, "_external_reverse_active", False):
            return
        if not self.config.get("enable_control", False) or not self.config.get("managed_reverse", True):
            return
        on_ground = int(self._get("weight_on_wheels", 0)) > 0
        speed_kts = self._air_or_ground_speed_kts()
        release_kias = max(float(self.config.get("reverse_release_kias", 60.0)), 0.0)
        if not on_ground or speed_kts <= release_kias:
            self._last_reverse_command = [0.0, 0.0]
            self._set_float_array("throttle_jet_rev_ratio", [0.0] * 16)
            self._set_float("throttle_jet_rev_ratio_all", 0.0)
            return
        min_kias = max(float(self.config.get("reverse_min_kias", 70.0)), release_kias)
        if speed_kts < min_kias:
            self._last_reverse_command = [0.0, 0.0]
            self._set_float_array("throttle_jet_rev_ratio", [0.0] * 16)
            self._set_float("throttle_jet_rev_ratio_all", 0.0)
            return
        reverse_ratio = clamp(float(self.config.get("reverse_ratio", 0.45)), 0.0, 1.0)
        left_reverse = reverse_ratio
        right_reverse = reverse_ratio
        fault_scale = clamp(float(self._fault_param("reverse_scale", 0.0)), 0.0, 1.0)
        if self._fault_active("reverse_fault"):
            left_reverse *= fault_scale
            right_reverse *= fault_scale
        if self._fault_active("reverse_left_fault"):
            left_reverse *= fault_scale
        if self._fault_active("reverse_right_fault"):
            right_reverse *= fault_scale
        if self.config.get("force_autothrottle_off", True):
            self._set_int("autothrottle_enabled", -1)
        if self.config.get("override_throttles", True):
            self._set_int("override_throttles", 1)
            idle_values = [0.0] * 16
            self._set_float_array("engine_thro_use", idle_values)
            self._set_float_array("engine_thro", idle_values)
            self._set_float_array("throttle_ratio", idle_values)
        self._set_float("throttle_ratio_all", 0.0)
        # The per-engine DataRef uses -1..0 for reverse.  Do not use the
        # aggregate ``*_all`` DataRef here: it would erase one-engine faults.
        reverse_values = [0.0] * 16
        reverse_values[0] = -left_reverse
        reverse_values[1] = -right_reverse
        self._last_reverse_command = [reverse_values[0], reverse_values[1]]
        self._set_float_array("throttle_jet_rev_ratio", reverse_values)
        self._set_float("throttle_jet_rev_ratio_all", 0.0)

    def _manage_wheel_brakes(self):
        if getattr(self, "_external_wheel_brakes_active", False):
            return
        if not self.config.get("enable_control", False) or not self.config.get("managed_wheel_brakes", True):
            self._last_wheel_brake_command = 0.0
            return
        on_ground = int(self._get("weight_on_wheels", 0)) > 0
        speed_kts = self._air_or_ground_speed_kts()
        release_kias = max(float(self.config.get("wheel_brake_release_kias", 20.0)), 0.0)
        if not on_ground or speed_kts <= release_kias:
            self._last_wheel_brake_command = 0.0
            self._set_float("left_brake_ratio", 0.0)
            self._set_float("right_brake_ratio", 0.0)
            self._set_float("wheel_brake_ratio", 0.0)
            self._set_int("override_toe_brakes", 0)
            return
        min_kias = max(float(self.config.get("wheel_brake_min_kias", 35.0)), release_kias)
        if speed_kts < min_kias:
            self._last_wheel_brake_command = 0.0
            self._set_float("left_brake_ratio", 0.0)
            self._set_float("right_brake_ratio", 0.0)
            self._set_float("wheel_brake_ratio", 0.0)
            return
        brake_ratio = clamp(float(self.config.get("wheel_brake_ratio", 0.45)), 0.0, 1.0)
        if self._fault_active("brake_degradation"):
            brake_ratio *= clamp(float(self._fault_param("brake_scale", 0.5)), 0.0, 1.0)
        if self._fault_active("runway_low_friction") or self._fault_active("hydroplaning_risk"):
            friction = self._fault_param("runway_friction_coeff", None)
            if friction is not None:
                brake_ratio *= clamp(float(friction) / 0.75, 0.25, 1.0)
            else:
                brake_ratio *= 0.65
        left_scale = 1.0
        right_scale = 1.0
        if self._fault_active("brake_asymmetry"):
            left_scale = clamp(float(self._fault_param("left_brake_scale", 1.0)), 0.0, 1.0)
            right_scale = clamp(float(self._fault_param("right_brake_scale", 1.0)), 0.0, 1.0)
        self._set_int("override_toe_brakes", 1)
        self._last_wheel_brake_command = brake_ratio
        self._set_float("left_brake_ratio", brake_ratio * left_scale)
        self._set_float("right_brake_ratio", brake_ratio * right_scale)
        self._set_float("wheel_brake_ratio", brake_ratio)

    def _release_flight_controls_after_touchdown(self):
        """Release PID flight-axis authority while preserving ground deceleration.

        Collection ends at the first valid WOW.  At that point the approach
        PID must not continue to pitch, roll, yaw, or steer the aircraft, but
        reverse thrust, autobrake, wheel brakes, and ground spoilers remain
        useful physical support and are intentionally outside evaluation.
        """
        self._set_int("override_flightdir", 0)
        self._set_int("override_joystick", 0)
        self._set_int("override_joystick_pitch", 0)
        self._set_int("override_joystick_roll", 0)
        self._set_int("override_joystick_heading", 0)
        self._set_float("yoke_pitch_ratio", 0.0)
        self._set_float("cockpit_yoke_pitch_ratio", 0.0)
        self._set_float("yoke_roll_ratio", 0.0)
        self._set_int("override_throttles", 0)

        # Apply these immediately rather than waiting for the next bridge
        # flight-loop tick, so no released-control frame clears deceleration.
        self._manage_ground_spoilers()
        self._manage_reverse()
        self._manage_autobrake()
        self._manage_wheel_brakes()

    def _faulted_nose_gear_target(self, requested):
        """Return the first bounded steering target for an active nose-gear fault."""
        if not self._fault_active("nose_gear_jam"):
            return requested
        jam_position = self._fault_param("nose_gear_jam_position_deg", None)
        if jam_position is not None:
            try:
                target = float(jam_position)
            except (TypeError, ValueError):
                target = requested
        elif self._nose_gear_jam_command_deg is not None:
            target = self._nose_gear_jam_command_deg
        else:
            limit = abs(float(self._fault_param("nose_gear_steering_limit_deg", 0.0) or 0.0))
            target = requested if limit <= 0.0 else clamp(requested, -limit, limit)
            self._nose_gear_jam_command_deg = target
        return target if math.isfinite(target) else requested

    def _manage_nose_gear_fault(self):
        """Apply an actual nose-wheel steering jam/limit only during a fault.

        X-Plane requires ``override_wheel_steer`` before a plugin may write
        individual gear steering commands.  The source command is sampled
        before the override so a limitation preserves the pilot/autopilot's
        intended sign instead of inventing an arbitrary turn.
        """

        active = self._fault_active("nose_gear_jam")
        if not active:
            if getattr(self, "_nose_gear_override_active", False) and not getattr(
                self, "_external_tiller_active", False
            ):
                self._set_int("override_wheel_steer", 0)
            self._nose_gear_override_active = False
            self._nose_gear_jam_command_deg = None
            if not getattr(self, "_external_tiller_active", False):
                self._last_nose_gear_command_deg = None
            return
        if not self.config.get("enable_control", False):
            return

        gear_index = int(self.config.get("nose_gear_index", 0))
        if gear_index < 0 or gear_index >= 10:
            return
        commands = self._get_float_array("tire_steer_command_deg", 10)
        requested = commands[gear_index]
        target = self._faulted_nose_gear_target(requested)
        if not math.isfinite(target):
            return
        commands[gear_index] = target
        actual = list(commands)
        self._set_int("override_wheel_steer", 1)
        self._set_float_array("tire_steer_command_deg", commands)
        self._set_float_array("tire_steer_actual_deg", actual)
        self._nose_gear_override_active = True
        self._last_nose_gear_command_deg = target

    def _manage_autobrake(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_autobrake", True):
            return
        level = int(clamp(float(self.config.get("auto_brake_level", 3)), 1.0, 5.0))
        self._set_int("auto_brake_level", level)

    def _validate_control_payload(self, payload):
        if len(payload) < CONTROL_SIZE:
            raise ValueError("control payload is truncated")
        unpacked = struct.unpack_from(CONTROL_FORMAT, payload)
        valid_mask = int(unpacked[0])
        control_mode = int(unpacked[1])
        if valid_mask == 0:
            raise ValueError("control valid mask is empty")
        if control_mode not in CONTROL_MODE_KNOWN:
            raise ValueError("control mode must be one of 0=off, 1=approach, 2=landing, 3=rollout, 4=taxi, 5=manual_test")
        if (
            control_mode == CONTROL_MODE_MANUAL_TEST
            and self.config.get("manual_test_direct_yoke_enabled", False)
            and str(self.config.get("command_application", "flight_director")).lower() != "joystick"
        ):
            raise ValueError("direct-yoke manual test requires joystick command application")
        unknown_mask = valid_mask & ~CONTROL_VALID_KNOWN_MASK
        if unknown_mask:
            raise ValueError(f"control valid mask has unknown bits 0x{unknown_mask:08x}")
        unsupported_mask = valid_mask & ~CONTROL_VALID_APPLIED_MASK
        if unsupported_mask:
            raise ValueError(f"control valid mask selects unsupported channels 0x{unsupported_mask:08x}")

        finite_fields = []
        if valid_mask & CONTROL_VALID_ELEVATOR:
            finite_fields.append(("elevator_cmd_g", unpacked[2]))
        if valid_mask & CONTROL_VALID_AILERON:
            finite_fields.append(("aileron_cmd_deg", unpacked[3]))
        if valid_mask & CONTROL_VALID_RUDDER:
            if str(self.config.get("command_application", "flight_director")).lower() != "joystick":
                raise ValueError("rudder commands require joystick command application")
            finite_fields.append(("rudder_cmd_deg", unpacked[4]))
        if valid_mask & CONTROL_VALID_RUDDER_PEDAL:
            if str(self.config.get("command_application", "flight_director")).lower() != "joystick":
                raise ValueError("rudder-pedal commands require joystick command application")
            finite_fields.append(("rudder_pedal_cmd_mm", unpacked[10]))
        if (valid_mask & CONTROL_VALID_RUDDER) and (valid_mask & CONTROL_VALID_RUDDER_PEDAL):
            raise ValueError("rudder and rudder-pedal commands are mutually exclusive")
        if (valid_mask & CONTROL_VALID_THROTTLE_NORM) and (valid_mask & CONTROL_VALID_THROTTLE_RATE):
            raise ValueError("throttle norm and throttle-rate commands are mutually exclusive")
        if valid_mask & CONTROL_VALID_THROTTLE_RATE:
            finite_fields.extend(
                (
                    ("throttle_left_rate_deg_s", unpacked[5]),
                    ("throttle_right_rate_deg_s", unpacked[6]),
                )
            )
        if valid_mask & CONTROL_VALID_THROTTLE_NORM:
            finite_fields.extend(
                (
                    ("throttle_left_norm", unpacked[7]),
                    ("throttle_right_norm", unpacked[8]),
                )
            )
        if valid_mask & CONTROL_VALID_AIRBRAKE:
            finite_fields.append(("airbrake_cmd_mm", unpacked[13]))
        if valid_mask & CONTROL_VALID_NOSE_WHEEL_TILLER:
            finite_fields.append(("nose_wheel_tiller_cmd_mm", unpacked[9]))
        if valid_mask & CONTROL_VALID_WHEEL_BRAKES:
            finite_fields.extend(
                (
                    ("brake_left_cmd_mm", unpacked[11]),
                    ("brake_right_cmd_mm", unpacked[12]),
                )
            )
        nonfinite = [name for name, value in finite_fields if not math.isfinite(float(value))]
        if nonfinite:
            raise ValueError("non-finite command values: {}".format(", ".join(nonfinite)))
        if valid_mask & CONTROL_VALID_REVERSE:
            if unpacked[14] not in (0, 1) or unpacked[15] not in (0, 1):
                raise ValueError("reverse commands must be binary")
        return unpacked

    def _slew_limit_yoke_pitch_ratio(self, target_ratio: float) -> float:
        """Apply the configured sidestick slew limit to a bounded target."""
        now_s = time.monotonic()
        previous_ratio = float(getattr(self, "_last_yoke_pitch_ratio", 0.0))
        previous_wall_s = float(getattr(self, "_last_yoke_pitch_wall_s", now_s - 0.05))
        previous_sim_s = float(getattr(self, "_last_yoke_pitch_sim_s", math.nan))
        sim_s = float(self._get("sim_time_s", math.nan))
        sim_dt_s = sim_s - previous_sim_s
        raw_dt_s = sim_dt_s if math.isfinite(sim_dt_s) and 0.0 < sim_dt_s <= 0.5 else now_s - previous_wall_s
        dt_s = clamp(raw_dt_s, 0.005, 0.5)
        max_rate_per_s = max(float(self.config.get("max_yoke_pitch_rate_per_s", 0.0)), 0.0)
        if max_rate_per_s > 0.0:
            max_delta = max_rate_per_s * dt_s
            target_ratio = clamp(target_ratio, previous_ratio - max_delta, previous_ratio + max_delta)
        self._last_yoke_pitch_ratio = target_ratio
        self._last_yoke_pitch_wall_s = now_s
        self._last_yoke_pitch_sim_s = sim_s
        return target_ratio

    def _pitch_yoke_target_ratio(self, pitch_cmd: float, current_pitch: float, pitch_rate_deg_s: float) -> float:
        """Map attitude demand to sidestick with optional pitch-rate damping."""
        pitch_error = pitch_cmd - current_pitch
        safe_pitch_rate = pitch_rate_deg_s if math.isfinite(pitch_rate_deg_s) else 0.0
        max_pitch_ratio = max(float(self.config.get("max_yoke_pitch_ratio", 0.45)), 0.05)
        pitch_axis_sign = -1.0 if float(self.config.get("pitch_axis_sign", 1.0)) < 0.0 else 1.0
        rate_gain = clamp(float(self.config.get("inner_pitch_rate_kd", 0.0)), 0.0, 0.20)
        return clamp(
            pitch_axis_sign
            * (
                pitch_error * float(self.config.get("pitch_hold_kp", 0.08))
                - safe_pitch_rate * rate_gain
            ),
            -max_pitch_ratio,
            max_pitch_ratio,
        )

    def _apply_command(self, payload):
        unpacked = self._validate_control_payload(payload)
        valid_mask = int(unpacked[0])
        control_mode = int(unpacked[1])
        pitch_cmd = float(unpacked[2])
        roll_cmd = float(unpacked[3])
        rudder_cmd = float(unpacked[4])
        throttle_left_rate_deg_s = float(unpacked[5])
        throttle_right_rate_deg_s = float(unpacked[6])
        throttle_left_norm = float(unpacked[7])
        throttle_right_norm = float(unpacked[8])
        tiller_cmd_mm = float(unpacked[9])
        rudder_pedal_cmd_mm = float(unpacked[10])
        brake_left_cmd_mm = float(unpacked[11])
        brake_right_cmd_mm = float(unpacked[12])
        airbrake_cmd_mm = float(unpacked[13])
        reverse_left_cmd = int(unpacked[14])
        reverse_right_cmd = int(unpacked[15])
        # Mode 5 is a narrowly-scoped system-identification input: its pitch
        # field is already a sidestick ratio, not a pitch-angle demand.  Keep
        # axis-fault conversion off that field so a stabilizer bias can never
        # silently change the units of the measured excitation.
        direct_yoke_manual_test = bool(
            control_mode == CONTROL_MODE_MANUAL_TEST
            and self.config.get("manual_test_direct_yoke_enabled", False)
        )
        if direct_yoke_manual_test:
            _, roll_cmd, rudder_cmd = self._faulted_axis_command(0.0, roll_cmd, rudder_cmd)
        else:
            pitch_cmd, roll_cmd, rudder_cmd = self._faulted_axis_command(pitch_cmd, roll_cmd, rudder_cmd)

        if not self.config["enable_control"]:
            return
        if not getattr(self, "_critical_mapping_ready", True):
            # A missing source from the navigation/kinematic safety set must
            # never leave a stale externally-owned actuator active.
            self._release_overrides()
            return
        if control_mode == CONTROL_MODE_OFF:
            # Mode 0 is an explicit controller handoff, not a command with
            # zero-valued axes.  Clearing every external override prevents a
            # stale throttle, brake, reverse or tiller command surviving it.
            self._release_overrides()
            return

        mode = str(self.config["command_application"]).lower()
        if mode == "flight_director":
            axes_valid = bool(valid_mask & (CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON))
            self._set_int("override_flightdir", 1 if axes_valid else 0)
            if valid_mask & CONTROL_VALID_ELEVATOR:
                self._set_float("flight_director_pitch", clamp(pitch_cmd, -15.0, 15.0))
            elif axes_valid:
                self._set_float("flight_director_pitch", float(self._get("pitch_deg", 0.0)))
            if valid_mask & CONTROL_VALID_AILERON:
                self._set_float("flight_director_roll", clamp(roll_cmd, -30.0, 30.0))
            elif axes_valid:
                self._set_float("flight_director_roll", float(self._get("roll_deg", 0.0)))
        elif mode == "joystick":
            if self.config.get("mirror_joystick_commands_to_flight_director", False) and not direct_yoke_manual_test:
                self._set_int("override_flightdir", 1)
                if valid_mask & CONTROL_VALID_ELEVATOR:
                    self._set_float("flight_director_pitch", clamp(pitch_cmd, -15.0, 15.0))
                if valid_mask & CONTROL_VALID_AILERON:
                    self._set_float("flight_director_roll", clamp(roll_cmd, -30.0, 30.0))
            axes_valid = bool(
                valid_mask
                & (
                    CONTROL_VALID_ELEVATOR
                    | CONTROL_VALID_AILERON
                    | CONTROL_VALID_RUDDER
                    | CONTROL_VALID_RUDDER_PEDAL
                )
            )
            self._set_int("override_joystick", 1 if axes_valid else 0)
            self._set_int("override_joystick_pitch", 1 if valid_mask & CONTROL_VALID_ELEVATOR else 0)
            self._set_int("override_joystick_roll", 1 if valid_mask & CONTROL_VALID_AILERON else 0)
            self._set_int(
                "override_joystick_heading",
                1 if valid_mask & (CONTROL_VALID_RUDDER | CONTROL_VALID_RUDDER_PEDAL) else 0,
            )
            if valid_mask & CONTROL_VALID_ELEVATOR:
                current_pitch = float(self._get("pitch_deg", 0.0))
                pitch_error = pitch_cmd - current_pitch
                if direct_yoke_manual_test:
                    max_pitch_ratio = max(float(self.config.get("max_yoke_pitch_ratio", 0.45)), 0.05)
                    pitch_ratio = clamp(pitch_cmd, -max_pitch_ratio, max_pitch_ratio)
                else:
                    pitch_ratio = self._pitch_yoke_target_ratio(
                        pitch_cmd,
                        current_pitch,
                        float(self._get("q_deg_s", 0.0)),
                    )
                pitch_ratio = self._slew_limit_yoke_pitch_ratio(pitch_ratio)
                self._set_float("yoke_pitch_ratio", pitch_ratio)
                self._set_float("cockpit_yoke_pitch_ratio", pitch_ratio)
                if direct_yoke_manual_test:
                    self._set_float("elevator_trim", 0.0)
                    self._trim_assist_ratio = 0.0
                    self._last_trim_assist_wall_s = time.monotonic()
                    self._last_trim_assist_sim_s = float(self._get("sim_time_s", math.nan))
                elif self.config.get("pitch_trim_assist", True):
                    trim_limit = clamp(float(self.config.get("max_pitch_trim_assist", 0.35)), 0.0, 1.0)
                    trim_gain = max(float(self.config.get("pitch_trim_assist_gain", 0.018)), 0.0)
                    target_trim_ratio = clamp(pitch_error * trim_gain, -trim_limit, trim_limit)
                    now_s = time.monotonic()
                    previous_trim_ratio = float(getattr(self, "_trim_assist_ratio", 0.0))
                    previous_wall_s = float(getattr(self, "_last_trim_assist_wall_s", now_s - 0.05))
                    previous_sim_s = float(getattr(self, "_last_trim_assist_sim_s", math.nan))
                    sim_s = float(self._get("sim_time_s", math.nan))
                    sim_dt_s = sim_s - previous_sim_s
                    raw_trim_dt_s = (
                        sim_dt_s
                        if math.isfinite(sim_dt_s) and 0.0 < sim_dt_s <= 0.5
                        else now_s - previous_wall_s
                    )
                    trim_dt_s = clamp(raw_trim_dt_s, 0.005, 0.5)
                    trim_tau_s = max(float(self.config.get("pitch_trim_assist_tau_s", 3.0)), 0.05)
                    trim_alpha = 1.0 - math.exp(-trim_dt_s / trim_tau_s)
                    filtered_trim_ratio = previous_trim_ratio + trim_alpha * (
                        target_trim_ratio - previous_trim_ratio
                    )
                    trim_rate_per_s = max(
                        float(self.config.get("pitch_trim_assist_rate_per_s", 0.08)),
                        0.0,
                    )
                    max_trim_delta = trim_rate_per_s * trim_dt_s
                    trim_ratio = clamp(
                        filtered_trim_ratio,
                        previous_trim_ratio - max_trim_delta,
                        previous_trim_ratio + max_trim_delta,
                    )
                    self._trim_assist_ratio = trim_ratio
                    self._last_trim_assist_wall_s = now_s
                    self._last_trim_assist_sim_s = sim_s
                    self._set_float("elevator_trim", trim_ratio)
            else:
                self._set_float("yoke_pitch_ratio", 0.0)
                self._set_float("cockpit_yoke_pitch_ratio", 0.0)
                self._last_yoke_pitch_ratio = 0.0
                self._last_yoke_pitch_wall_s = time.monotonic()
                self._last_yoke_pitch_sim_s = float(self._get("sim_time_s", math.nan))
                self._set_float("elevator_trim", 0.0)
                self._trim_assist_ratio = 0.0
                self._last_trim_assist_wall_s = time.monotonic()
                self._last_trim_assist_sim_s = float(self._get("sim_time_s", math.nan))
            if valid_mask & CONTROL_VALID_AILERON:
                current_roll = float(self._get("roll_deg", 0.0))
                roll_error = roll_cmd - current_roll
                max_roll_ratio = max(float(self.config.get("max_yoke_roll_ratio", 0.45)), 0.05)
                roll_axis_sign = -1.0 if float(self.config.get("roll_axis_sign", 1.0)) < 0.0 else 1.0
                roll_ratio = clamp(
                    roll_axis_sign * roll_error * float(self.config.get("roll_hold_kp", 0.06)),
                    -max_roll_ratio,
                    max_roll_ratio,
                )
                self._set_float("yoke_roll_ratio", roll_ratio)
                self._set_float("cockpit_yoke_roll_ratio", roll_ratio)
            else:
                self._set_float("yoke_roll_ratio", 0.0)
                self._set_float("cockpit_yoke_roll_ratio", 0.0)
            if valid_mask & CONTROL_VALID_RUDDER:
                max_heading_ratio = max(float(self.config.get("max_yoke_heading_ratio", 0.35)), 0.05)
                rudder_axis_sign = -1.0 if float(self.config.get("rudder_axis_sign", 1.0)) < 0.0 else 1.0
                rudder_ratio = clamp(
                    rudder_axis_sign
                    * rudder_cmd
                    * float(self.config.get("rudder_command_gain_per_deg", 0.08)),
                    -max_heading_ratio,
                    max_heading_ratio,
                )
                self._set_float("yoke_heading_ratio", rudder_ratio)
                self._set_float("cockpit_yoke_heading_ratio", rudder_ratio)
            elif valid_mask & CONTROL_VALID_RUDDER_PEDAL:
                full_scale_mm = max(float(self.config.get("external_rudder_pedal_full_scale_mm", 55.0)), 1.0)
                max_heading_ratio = max(float(self.config.get("max_yoke_heading_ratio", 0.35)), 0.05)
                rudder_axis_sign = -1.0 if float(self.config.get("rudder_axis_sign", 1.0)) < 0.0 else 1.0
                rudder_ratio = clamp(
                    rudder_axis_sign * rudder_pedal_cmd_mm / full_scale_mm,
                    -max_heading_ratio,
                    max_heading_ratio,
                )
                self._set_float("yoke_heading_ratio", rudder_ratio)
                self._set_float("cockpit_yoke_heading_ratio", rudder_ratio)
            else:
                self._set_float("yoke_heading_ratio", 0.0)
                self._set_float("cockpit_yoke_heading_ratio", 0.0)
        if valid_mask & CONTROL_VALID_THROTTLE_NORM:
            if math.isfinite(throttle_left_norm) or math.isfinite(throttle_right_norm):
                fallback = 0.0
                if math.isfinite(throttle_left_norm) and math.isfinite(throttle_right_norm):
                    fallback = (throttle_left_norm + throttle_right_norm) * 0.5
                elif math.isfinite(throttle_left_norm):
                    fallback = throttle_left_norm
                elif math.isfinite(throttle_right_norm):
                    fallback = throttle_right_norm
                left = throttle_left_norm if math.isfinite(throttle_left_norm) else fallback
                right = throttle_right_norm if math.isfinite(throttle_right_norm) else fallback
                self._apply_throttle_pair(left, right)
        elif valid_mask & CONTROL_VALID_THROTTLE_RATE:
            self._apply_throttle_rate_pair(throttle_left_rate_deg_s, throttle_right_rate_deg_s)
        else:
            self._set_int("override_throttles", 0)
        if valid_mask & CONTROL_VALID_AIRBRAKE and math.isfinite(airbrake_cmd_mm):
            self._set_float("speedbrake_ratio", self._managed_speedbrake_ratio(airbrake_cmd_mm / 55.0))
        else:
            self._set_float("speedbrake_ratio", 0.0)

        if valid_mask & CONTROL_VALID_NOSE_WHEEL_TILLER:
            self._apply_external_tiller(tiller_cmd_mm)
        elif getattr(self, "_external_tiller_active", False):
            self._external_tiller_active = False
            if not self._fault_active("nose_gear_jam"):
                self._set_int("override_wheel_steer", 0)

        if valid_mask & CONTROL_VALID_WHEEL_BRAKES:
            self._apply_external_wheel_brakes(brake_left_cmd_mm, brake_right_cmd_mm)
        elif getattr(self, "_external_wheel_brakes_active", False):
            self._external_wheel_brakes_active = False
            self._set_float("left_brake_ratio", 0.0)
            self._set_float("right_brake_ratio", 0.0)
            self._set_float("wheel_brake_ratio", 0.0)
            self._set_int("override_toe_brakes", 0)

        if valid_mask & CONTROL_VALID_REVERSE:
            self._apply_external_reverse(bool(reverse_left_cmd), bool(reverse_right_cmd))
        elif getattr(self, "_external_reverse_active", False):
            self._external_reverse_active = False
            self._set_float_array("throttle_jet_rev_ratio", [0.0] * 16)
            self._set_float("throttle_jet_rev_ratio_all", 0.0)

    def _release_overrides(self):
        self._set_int("override_flightdir", 0)
        self._set_int("override_joystick", 0)
        self._set_int("override_joystick_pitch", 0)
        self._set_int("override_joystick_roll", 0)
        self._set_int("override_joystick_heading", 0)
        self._set_int("override_throttles", 0)
        self._set_float("yoke_pitch_ratio", 0.0)
        self._set_float("cockpit_yoke_pitch_ratio", 0.0)
        self._last_yoke_pitch_ratio = 0.0
        self._last_yoke_pitch_wall_s = time.monotonic()
        self._last_yoke_pitch_sim_s = float(self._get("sim_time_s", math.nan))
        self._set_float("yoke_roll_ratio", 0.0)
        self._set_float("cockpit_yoke_roll_ratio", 0.0)
        self._set_float("yoke_heading_ratio", 0.0)
        self._set_float("cockpit_yoke_heading_ratio", 0.0)
        self._set_float("elevator_trim", 0.0)
        self._trim_assist_ratio = 0.0
        self._last_trim_assist_wall_s = time.monotonic()
        self._last_trim_assist_sim_s = float(self._get("sim_time_s", math.nan))
        self._set_float("speedbrake_ratio", 0.0)
        self._set_float_array("throttle_jet_rev_ratio", [0.0] * 16)
        self._set_float("throttle_jet_rev_ratio_all", 0.0)
        self._set_float("left_brake_ratio", 0.0)
        self._set_float("right_brake_ratio", 0.0)
        self._set_float("wheel_brake_ratio", 0.0)
        self._set_int("override_toe_brakes", 0)
        self._set_int("override_wheel_steer", 0)
        self._nose_gear_override_active = False
        self._nose_gear_jam_command_deg = None
        self._last_nose_gear_command_deg = None
        self._last_reverse_command = [0.0, 0.0]
        self._last_wheel_brake_command = 0.0
        self._external_reverse_active = False
        self._external_wheel_brakes_active = False
        self._external_tiller_active = False
        self._last_ground_spoiler_command = 0.0
        self._last_faulted_pitch_command_deg = None
        self._last_throttle_command = [None, None]
        self._gear_down_command_blocked = False
        if self.config.get("managed_autobrake", True):
            self._set_int("auto_brake_level", 1)

    def _reset_controls_for_new_episode(self):
        """Clear the prior episode's actuators before a new teleport spawn."""
        self._release_overrides()
        # A fresh controller starts with a new monotonic sequence. Clearing
        # the replay watermark avoids rejecting that first command because a
        # preceding episode happened to use a later uint32 sequence value.
        self._last_command_sequence = None
        self._last_command_wall_s = time.monotonic()
        self._command_timeout_active = False
