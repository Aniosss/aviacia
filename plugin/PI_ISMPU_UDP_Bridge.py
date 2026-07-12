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

HEADER_FORMAT = "<IHHHHIIQIII"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)
CONTROL_FORMAT = "<IB" + ("f" * 12) + "BB14s"
CONTROL_SIZE = struct.calcsize(CONTROL_FORMAT)
SIM_STATE_FORMAT = "<dBBddddd" + ("f" * 32)

CONTROL_VALID_ELEVATOR = 1 << 0
CONTROL_VALID_AILERON = 1 << 1
CONTROL_VALID_RUDDER = 1 << 2
CONTROL_VALID_THROTTLE_RATE = 1 << 3
CONTROL_VALID_THROTTLE_NORM = 1 << 4
CONTROL_VALID_AIRBRAKE = 1 << 5

# The wire protocol defines six validity groups.  This bridge currently applies
# the five groups below; accepting a valid bit for an unimplemented actuator
# would incorrectly keep the command watchdog alive without controlling it.
CONTROL_VALID_KNOWN_MASK = (
    CONTROL_VALID_ELEVATOR
    | CONTROL_VALID_AILERON
    | CONTROL_VALID_RUDDER
    | CONTROL_VALID_THROTTLE_RATE
    | CONTROL_VALID_THROTTLE_NORM
    | CONTROL_VALID_AIRBRAKE
)
CONTROL_VALID_APPLIED_MASK = (
    CONTROL_VALID_ELEVATOR
    | CONTROL_VALID_AILERON
    | CONTROL_VALID_RUDDER
    | CONTROL_VALID_THROTTLE_NORM
    | CONTROL_VALID_AIRBRAKE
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


BRIDGE_VERSION = "vudp-20260711-seeded-fault-contract"


DEFAULT_CONFIG = {
    "state_target_ip": "127.0.0.1",
    "state_target_port": 50121,
    "command_bind_ip": "127.0.0.1",
    "command_bind_port": 50000,
    "send_rate_hz": 20.0,
    "enable_control": False,
    "command_application": "flight_director",
    "mirror_joystick_commands_to_flight_director": False,
    "auto_tune_nav1": False,
    "nav1_freq_hz_10khz": 10910,
    "nav1_obs_deg": 75.079,
    "pitch_hold_kp": 0.14,
    "roll_hold_kp": 0.06,
    "pitch_axis_sign": 1.0,
    "roll_axis_sign": 1.0,
    "pitch_trim_assist": True,
    "pitch_trim_assist_gain": 0.018,
    "pitch_trim_assist_tau_s": 3.0,
    "pitch_trim_assist_rate_per_s": 0.08,
    "max_pitch_trim_assist": 0.35,
    "max_yoke_pitch_ratio": 0.45,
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
    "touchdown_pitch_damping_ratio": -0.10,
    "touchdown_pitch_damping_min_kias": 40.0,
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
    "nav1_freq_hz": ("sim/cockpit/radios/nav1_freq_hz", "i"),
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
    "reverse_lockout_0": ("sim/cockpit2/engine/actuators/reverse_lockout[0]", "f"),
    "reverse_lockout_1": ("sim/cockpit2/engine/actuators/reverse_lockout[1]", "f"),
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
        self.Name = "ISMPU UDP Bridge"
        self.Sig = "aviacia.ismpu.udp_bridge"
        self.Desc = "UDP telemetry and command bridge for the ISMPU PID prototype."

        self.config = self._load_config()
        self.refs = {name: xp.findDataRef(path) for name, (path, _kind) in DATAREFS.items()}
        self.commands = {name: xp.findCommand(path) for name, path in COMMANDS.items()}
        self.sequence = 0
        self._start_wall_s = time.monotonic()
        self._fault_start_sim_time_s = math.nan
        self._last_command_wall_s = time.monotonic()
        self._command_timeout_active = False
        self._trim_assist_ratio = 0.0
        self._last_trim_assist_wall_s = time.monotonic()
        self._last_yoke_pitch_ratio = 0.0
        self._last_yoke_pitch_wall_s = time.monotonic()
        self._nose_gear_override_active = False
        self._nose_gear_jam_command_deg = None
        self._last_nose_gear_command_deg = None
        self._last_reverse_command = [0.0, 0.0]
        self._last_faulted_pitch_command_deg = None
        self._last_throttle_command = [None, None]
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
                        "nose_gear_override_active": bool(getattr(self, "_nose_gear_override_active", False)),
                        "nose_gear_command_deg": getattr(self, "_last_nose_gear_command_deg", None),
                        "faulted_pitch_command_deg": getattr(self, "_last_faulted_pitch_command_deg", None),
                        "throttle_command_norm": list(getattr(self, "_last_throttle_command", [None, None])),
                        "gear_down_command_blocked": bool(getattr(self, "_gear_down_command_blocked", False)),
                    },
                }
            if action == "nav_status":
                return self._nav_status_reply()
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
        ref = self.refs.get(name)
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
        ref = self.refs.get(name)
        if ref is None:
            return [float(default)] * count
        try:
            values = [float(default)] * count
            received = xp.getDatavf(ref, values, 0, count)
            if not received:
                return [float(default)] * count
            return values
        except Exception:
            return [float(default)] * count

    def _command_once(self, name):
        command = self.commands.get(name)
        if command is not None:
            xp.commandOnce(command)

    def _distance_to_threshold_m(self):
        dme_nm = self._get("hsi_dme_nm")
        return dme_nm * 1852.0 if math.isfinite(dme_nm) else math.nan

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

        dme_nm = self._get("hsi_dme_nm")
        distance_to_threshold_m = dme_nm * 1852.0 if math.isfinite(dme_nm) else math.nan
        lateral_deviation_m, geometric_distance_m = runway_track_errors(
            latitude_deg,
            longitude_deg,
            self.config["runway"],
        )
        if not math.isfinite(distance_to_threshold_m):
            distance_to_threshold_m = geometric_distance_m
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
        )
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
            return
        on_ground = int(self._get("weight_on_wheels", 0)) > 0
        if not on_ground:
            return
        speed_kts = self._air_or_ground_speed_kts()
        min_kias = max(float(self.config.get("ground_spoiler_min_kias", 40.0)), 0.0)
        if speed_kts < min_kias:
            return
        target_ratio = clamp(float(self.config.get("ground_spoiler_ratio", 1.0)), 0.0, 1.0)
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
        self._set_float("reverse_lockout_0", 2.0)
        self._set_float("reverse_lockout_1", 2.0)
        # The per-engine DataRef uses -1..0 for reverse.  Do not use the
        # aggregate ``*_all`` DataRef here: it would erase one-engine faults.
        reverse_values = [0.0] * 16
        reverse_values[0] = -left_reverse
        reverse_values[1] = -right_reverse
        self._last_reverse_command = [reverse_values[0], reverse_values[1]]
        self._set_float_array("throttle_jet_rev_ratio", reverse_values)
        self._set_float("throttle_jet_rev_ratio_all", 0.0)

    def _manage_wheel_brakes(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_wheel_brakes", True):
            return
        on_ground = int(self._get("weight_on_wheels", 0)) > 0
        speed_kts = self._air_or_ground_speed_kts()
        release_kias = max(float(self.config.get("wheel_brake_release_kias", 20.0)), 0.0)
        if not on_ground or speed_kts <= release_kias:
            self._set_float("left_brake_ratio", 0.0)
            self._set_float("right_brake_ratio", 0.0)
            self._set_float("wheel_brake_ratio", 0.0)
            self._set_int("override_toe_brakes", 0)
            return
        min_kias = max(float(self.config.get("wheel_brake_min_kias", 35.0)), release_kias)
        if speed_kts < min_kias:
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
        self._set_float("left_brake_ratio", brake_ratio * left_scale)
        self._set_float("right_brake_ratio", brake_ratio * right_scale)
        self._set_float("wheel_brake_ratio", brake_ratio)

    def _manage_nose_gear_fault(self):
        """Apply an actual nose-wheel steering jam/limit only during a fault.

        X-Plane requires ``override_wheel_steer`` before a plugin may write
        individual gear steering commands.  The source command is sampled
        before the override so a limitation preserves the pilot/autopilot's
        intended sign instead of inventing an arbitrary turn.
        """

        active = self._fault_active("nose_gear_jam")
        if not active:
            if getattr(self, "_nose_gear_override_active", False):
                self._set_int("override_wheel_steer", 0)
            self._nose_gear_override_active = False
            self._nose_gear_jam_command_deg = None
            self._last_nose_gear_command_deg = None
            return
        if not self.config.get("enable_control", False):
            return

        gear_index = int(self.config.get("nose_gear_index", 0))
        if gear_index < 0 or gear_index >= 10:
            return
        commands = self._get_float_array("tire_steer_command_deg", 10)
        requested = commands[gear_index]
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
        if valid_mask == 0:
            raise ValueError("control valid mask is empty")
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
        if valid_mask & CONTROL_VALID_THROTTLE_NORM:
            finite_fields.extend(
                (
                    ("throttle_left_norm", unpacked[7]),
                    ("throttle_right_norm", unpacked[8]),
                )
            )
        if valid_mask & CONTROL_VALID_AIRBRAKE:
            finite_fields.append(("airbrake_cmd_mm", unpacked[13]))
        nonfinite = [name for name, value in finite_fields if not math.isfinite(float(value))]
        if nonfinite:
            raise ValueError("non-finite command values: {}".format(", ".join(nonfinite)))
        return unpacked

    def _slew_limit_yoke_pitch_ratio(self, target_ratio: float) -> float:
        """Apply the configured sidestick slew limit to a bounded target."""
        now_s = time.monotonic()
        previous_ratio = float(getattr(self, "_last_yoke_pitch_ratio", 0.0))
        previous_wall_s = float(getattr(self, "_last_yoke_pitch_wall_s", now_s - 0.05))
        dt_s = clamp(now_s - previous_wall_s, 0.005, 0.2)
        max_rate_per_s = max(float(self.config.get("max_yoke_pitch_rate_per_s", 0.0)), 0.0)
        if max_rate_per_s > 0.0:
            max_delta = max_rate_per_s * dt_s
            target_ratio = clamp(target_ratio, previous_ratio - max_delta, previous_ratio + max_delta)
        self._last_yoke_pitch_ratio = target_ratio
        self._last_yoke_pitch_wall_s = now_s
        return target_ratio

    def _apply_command(self, payload):
        unpacked = self._validate_control_payload(payload)
        valid_mask = int(unpacked[0])
        pitch_cmd = float(unpacked[2])
        roll_cmd = float(unpacked[3])
        rudder_cmd = float(unpacked[4])
        throttle_left_norm = float(unpacked[7])
        throttle_right_norm = float(unpacked[8])
        airbrake_cmd_mm = float(unpacked[13])
        pitch_cmd, roll_cmd, rudder_cmd = self._faulted_axis_command(pitch_cmd, roll_cmd, rudder_cmd)

        if not self.config["enable_control"]:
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
            if self.config.get("mirror_joystick_commands_to_flight_director", False):
                self._set_int("override_flightdir", 1)
                if valid_mask & CONTROL_VALID_ELEVATOR:
                    self._set_float("flight_director_pitch", clamp(pitch_cmd, -15.0, 15.0))
                if valid_mask & CONTROL_VALID_AILERON:
                    self._set_float("flight_director_roll", clamp(roll_cmd, -30.0, 30.0))
            axes_valid = bool(
                valid_mask & (CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON | CONTROL_VALID_RUDDER)
            )
            self._set_int("override_joystick", 1 if axes_valid else 0)
            self._set_int("override_joystick_pitch", 1 if valid_mask & CONTROL_VALID_ELEVATOR else 0)
            self._set_int("override_joystick_roll", 1 if valid_mask & CONTROL_VALID_AILERON else 0)
            self._set_int("override_joystick_heading", 1 if valid_mask & CONTROL_VALID_RUDDER else 0)
            if valid_mask & CONTROL_VALID_ELEVATOR:
                current_pitch = float(self._get("pitch_deg", 0.0))
                pitch_error = pitch_cmd - current_pitch
                max_pitch_ratio = max(float(self.config.get("max_yoke_pitch_ratio", 0.45)), 0.05)
                pitch_axis_sign = -1.0 if float(self.config.get("pitch_axis_sign", 1.0)) < 0.0 else 1.0
                pitch_ratio = clamp(
                    pitch_axis_sign * pitch_error * float(self.config.get("pitch_hold_kp", 0.08)),
                    -max_pitch_ratio,
                    max_pitch_ratio,
                )
                pitch_ratio = self._slew_limit_yoke_pitch_ratio(pitch_ratio)
                self._set_float("yoke_pitch_ratio", pitch_ratio)
                self._set_float("cockpit_yoke_pitch_ratio", pitch_ratio)
                if self.config.get("pitch_trim_assist", True):
                    trim_limit = clamp(float(self.config.get("max_pitch_trim_assist", 0.35)), 0.0, 1.0)
                    trim_gain = max(float(self.config.get("pitch_trim_assist_gain", 0.018)), 0.0)
                    target_trim_ratio = clamp(pitch_error * trim_gain, -trim_limit, trim_limit)
                    now_s = time.monotonic()
                    previous_trim_ratio = float(getattr(self, "_trim_assist_ratio", 0.0))
                    previous_wall_s = float(getattr(self, "_last_trim_assist_wall_s", now_s - 0.05))
                    trim_dt_s = clamp(now_s - previous_wall_s, 0.005, 0.2)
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
                    self._set_float("elevator_trim", trim_ratio)
            else:
                self._set_float("yoke_pitch_ratio", 0.0)
                self._set_float("cockpit_yoke_pitch_ratio", 0.0)
                self._last_yoke_pitch_ratio = 0.0
                self._last_yoke_pitch_wall_s = time.monotonic()
                self._set_float("elevator_trim", 0.0)
                self._trim_assist_ratio = 0.0
                self._last_trim_assist_wall_s = time.monotonic()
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
        else:
            self._set_int("override_throttles", 0)
        if valid_mask & CONTROL_VALID_AIRBRAKE and math.isfinite(airbrake_cmd_mm):
            self._set_float("speedbrake_ratio", self._managed_speedbrake_ratio(airbrake_cmd_mm / 55.0))
        else:
            self._set_float("speedbrake_ratio", 0.0)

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
        self._set_float("yoke_roll_ratio", 0.0)
        self._set_float("cockpit_yoke_roll_ratio", 0.0)
        self._set_float("yoke_heading_ratio", 0.0)
        self._set_float("cockpit_yoke_heading_ratio", 0.0)
        self._set_float("elevator_trim", 0.0)
        self._trim_assist_ratio = 0.0
        self._last_trim_assist_wall_s = time.monotonic()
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
