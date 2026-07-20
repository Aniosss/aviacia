from __future__ import annotations

import json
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
SIM_STATE_FORMAT = "<dBBddddd" + ("f" * 25)

CONTROL_VALID_ELEVATOR = 1 << 0
CONTROL_VALID_AILERON = 1 << 1
CONTROL_VALID_THROTTLE_NORM = 1 << 4
CONTROL_VALID_AIRBRAKE = 1 << 5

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


DEFAULT_CONFIG = {
    "state_target_ip": "127.0.0.1",
    "state_target_port": 50101,
    "command_bind_ip": "127.0.0.1",
    "command_bind_port": 50000,
    "send_rate_hz": 20.0,
    "enable_control": False,
    "command_application": "flight_director",
    "auto_tune_nav1": False,
    "nav1_freq_hz_10khz": 10910,
    "nav1_obs_deg": 75.079,
    "pitch_hold_kp": 0.14,
    "roll_hold_kp": 0.06,
    "pitch_axis_sign": 1.0,
    "roll_axis_sign": 1.0,
    "pitch_trim_assist": True,
    "pitch_trim_assist_gain": 0.018,
    "max_pitch_trim_assist": 0.35,
    "max_yoke_pitch_ratio": 0.8,
    "max_yoke_roll_ratio": 0.45,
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
    "managed_wheel_brakes": True,
    "wheel_brake_ratio": 0.45,
    "wheel_brake_min_kias": 35.0,
    "wheel_brake_release_kias": 20.0,
    "managed_autobrake": True,
    "auto_brake_level": 3,
    "command_timeout_enabled": True,
    "command_timeout_s": 0.35,
    "command_timeout_release_s": 1.0,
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
    "hsi_dme_nm": ("sim/cockpit2/radios/indicators/hsi_dme_distance_nm_pilot", "f"),
    "wind_speed_kts": ("sim/weather/aircraft/wind_speed_kts", "vf"),
    "wind_dir_deg": ("sim/weather/aircraft/wind_direction_degt", "vf"),
    "weight_on_wheels": ("sim/flightmodel2/gear/on_ground", "vi"),
    "nav1_freq_hz": ("sim/cockpit/radios/nav1_freq_hz", "i"),
    "nav1_obs_degm": ("sim/cockpit/radios/nav1_obs_degm", "f"),
    "override_flightdir": ("sim/operation/override/override_flightdir", "i"),
    "flight_director_pitch": ("sim/cockpit/autopilot/flight_director_pitch", "f"),
    "flight_director_roll": ("sim/cockpit/autopilot/flight_director_roll", "f"),
    "override_joystick": ("sim/operation/override/override_joystick", "i"),
    "override_joystick_pitch": ("sim/operation/override/override_joystick_pitch", "i"),
    "override_joystick_roll": ("sim/operation/override/override_joystick_roll", "i"),
    "yoke_pitch_ratio": ("sim/joystick/yoke_pitch_ratio", "f"),
    "yoke_roll_ratio": ("sim/joystick/yoke_roll_ratio", "f"),
    "cockpit_yoke_pitch_ratio": ("sim/cockpit2/controls/yoke_pitch_ratio", "f"),
    "cockpit_yoke_roll_ratio": ("sim/cockpit2/controls/yoke_roll_ratio", "f"),
    "elevator_trim": ("sim/flightmodel/controls/elv_trim", "f"),
    "autothrottle_enabled": ("sim/cockpit2/autopilot/autothrottle_enabled", "i"),
    "override_throttles": ("sim/operation/override/override_throttles", "i"),
    "engine_thro_use": ("sim/flightmodel/engine/ENGN_thro_use", "vf"),
    "engine_thro": ("sim/flightmodel/engine/ENGN_thro", "vf"),
    "throttle_ratio": ("sim/cockpit2/engine/actuators/throttle_ratio", "vf"),
    "throttle_ratio_all": ("sim/cockpit2/engine/actuators/throttle_ratio_all", "f"),
    "throttle_jet_rev_ratio_all": ("sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all", "f"),
    "reverse_lockout_0": ("sim/cockpit2/engine/actuators/reverse_lockout[0]", "f"),
    "reverse_lockout_1": ("sim/cockpit2/engine/actuators/reverse_lockout[1]", "f"),
    "speedbrake_ratio": ("sim/cockpit2/controls/speedbrake_ratio", "f"),
    "override_toe_brakes": ("sim/operation/override/override_toe_brakes", "i"),
    "left_brake_ratio": ("sim/cockpit2/controls/left_brake_ratio", "f"),
    "right_brake_ratio": ("sim/cockpit2/controls/right_brake_ratio", "f"),
    "wheel_brake_ratio": ("sim/cockpit2/controls/wheel_brake_ratio", "f"),
    "auto_brake_level": ("sim/cockpit2/switches/auto_brake_level", "i"),
    "flap_handle_request_ratio": ("sim/cockpit2/controls/flap_handle_request_ratio", "f"),
    "flightmodel_flap_request": ("sim/flightmodel/controls/flaprqst", "f"),
}


COMMANDS = {
    "gear_down": "sim/flight_controls/landing_gear_down",
    "gear_up": "sim/flight_controls/landing_gear_up",
}


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def angle_diff_deg(angle, reference):
    return (angle - reference + 180.0) % 360.0 - 180.0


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
                return {"ok": True, "action": "pong", "faults_enabled": bool(self.config.get("faults_enabled", False))}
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
            self.config["fault_profile"] = merged
            self.config["faults_enabled"] = bool(payload.get("faults_enabled", bool(merged["enabled"] or merged["events"])))
            self._fault_start_sim_time_s = float(self._get("sim_time_s", math.nan))
            xp.log(f"[ISMPU] fault profile updated from {addr}: enabled={merged['enabled']}")
            return {
                "ok": True,
                "action": "set_fault_profile",
                "faults_enabled": bool(self.config.get("faults_enabled", False)),
                "enabled": merged["enabled"],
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
        phase = (self.sequence + 1) * (12.9898 + len(channel) * 0.37)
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

    def _command_once(self, name):
        command = self.commands.get(name)
        if command is not None:
            xp.commandOnce(command)

    def _distance_to_threshold_m(self):
        dme_nm = self._get("hsi_dme_nm")
        return dme_nm * 1852.0 if math.isfinite(dme_nm) else math.nan

    def _air_or_ground_speed_kts(self):
        ias_kias = float(self._get("indicated_airspeed_kias", math.nan))
        ground_speed_kts = float(self._get("ground_speed_mps", math.nan)) / KT_TO_MPS
        return max(
            ias_kias if math.isfinite(ias_kias) else 0.0,
            ground_speed_kts if math.isfinite(ground_speed_kts) else 0.0,
        )

    def _send_state(self):
        runway_heading = float(self.config["runway"]["heading_deg"])
        yaw = float(self._get("yaw_deg"))
        wind_dir = float(self._get("wind_dir_deg"))
        wind_speed = float(self._get("wind_speed_kts")) * KT_TO_MPS
        if self._fault_active("wind_gust"):
            gust_mps = float(self._fault_param("gust_kt", 12.0) or 0.0) * KT_TO_MPS
            wind_speed += max(0.0, gust_mps) * (0.5 + 0.5 * math.sin(self._fault_elapsed_s() * 2.3))
            wind_dir += float(self._fault_param("gust_dir_delta_deg", 0.0) or 0.0)
        wind_delta = math.radians(angle_diff_deg(wind_dir, runway_heading))

        hdef = self._get("hsi_hdef_dots")
        vdef = self._get("hsi_vdef_dots")
        if not math.isfinite(hdef):
            hdef = self._get("nav1_hdef_dots")
        if not math.isfinite(vdef):
            vdef = self._get("nav1_vdef_dots")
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
            float(self._get("latitude_deg")),
            float(self._get("longitude_deg")),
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
            math.nan,
            float(hdef),
            float(vdef),
            float(distance_to_threshold_m),
            runway_heading,
            wind_dir,
            wind_speed,
            wind_speed * math.sin(wind_delta),
            wind_speed * math.cos(wind_delta),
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
        self.state_sock.sendto(packet, self.state_target)

    def _auto_tune_nav(self):
        if not self.config.get("auto_tune_nav1", False):
            return
        self._set_int("nav1_freq_hz", int(self.config["nav1_freq_hz_10khz"]))
        self._set_float("nav1_obs_degm", float(self.config["nav1_obs_deg"]))
        xp.log(
            "[ISMPU] NAV1 tuned to {:.2f} MHz, OBS {:.3f} deg".format(
                int(self.config["nav1_freq_hz_10khz"]) / 100.0,
                float(self.config["nav1_obs_deg"]),
            )
        )

    def _manage_gear(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_gear", False):
            return
        if self._fault_active("gear_misconfig") and str(self._fault_param("gear_fault_mode", "block_down")) == "block_down":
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
                message_type, _sequence, _source_id, payload = unpack_packet(packet)
                if message_type == MSG_CONTROL_COMMAND:
                    self._last_command_wall_s = time.monotonic()
                    self._command_timeout_active = False
                    self._apply_command(payload)
            except Exception as exc:
                xp.log(f"[ISMPU] command packet ignored: {exc}")

    def _manage_command_timeout(self):
        if not self.config.get("enable_control", False) or not self.config.get("command_timeout_enabled", True):
            return
        if self._fault_active("command_link_timeout"):
            self._command_timeout_active = True
            self._release_overrides()
            return
        timeout_s = max(float(self.config.get("command_timeout_s", 0.35)), 0.05)
        release_s = max(float(self.config.get("command_timeout_release_s", 1.0)), timeout_s)
        age_s = time.monotonic() - self._last_command_wall_s
        self._command_timeout_active = age_s > timeout_s
        if age_s <= release_s:
            return
        self._release_overrides()

    def _faulted_axis_command(self, pitch_cmd, roll_cmd):
        effectiveness = 1.0
        if self._fault_active("control_degradation"):
            effectiveness *= clamp(float(self._fault_param("control_effectiveness", 1.0)), 0.0, 1.0)
        pitch_cmd *= effectiveness * clamp(float(self._fault_param("pitch_effectiveness", 1.0)), 0.0, 1.0)
        roll_cmd *= effectiveness * clamp(float(self._fault_param("roll_effectiveness", 1.0)), 0.0, 1.0)
        if self._fault_active("stabilizer_bias"):
            pitch_cmd += float(self._fault_param("stabilizer_bias_deg", 0.0) or 0.0)
        if self._fault_active("stabilizer_jam"):
            pitch_cmd = float(self._fault_param("stabilizer_jam_position_deg", 0.0) or 0.0)
        return pitch_cmd, roll_cmd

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
        vdef = self._get("hsi_vdef_dots")
        if not math.isfinite(vdef):
            vdef = self._get("nav1_vdef_dots")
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
            self._set_float("throttle_jet_rev_ratio_all", 0.0)
            return
        min_kias = max(float(self.config.get("reverse_min_kias", 70.0)), release_kias)
        if speed_kts < min_kias:
            self._set_float("throttle_jet_rev_ratio_all", 0.0)
            return
        reverse_ratio = clamp(float(self.config.get("reverse_ratio", 0.45)), 0.0, 1.0)
        if self._fault_active("reverse_fault") or self._fault_active("reverse_left_fault") or self._fault_active("reverse_right_fault"):
            reverse_ratio *= clamp(float(self._fault_param("reverse_scale", 0.0)), 0.0, 1.0)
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
        self._set_float("throttle_jet_rev_ratio_all", reverse_ratio)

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

    def _manage_autobrake(self):
        if not self.config.get("enable_control", False) or not self.config.get("managed_autobrake", True):
            return
        level = int(clamp(float(self.config.get("auto_brake_level", 3)), 1.0, 5.0))
        self._set_int("auto_brake_level", level)

    def _apply_command(self, payload):
        if len(payload) < CONTROL_SIZE:
            return
        unpacked = struct.unpack_from(CONTROL_FORMAT, payload)
        valid_mask = int(unpacked[0])
        pitch_cmd = float(unpacked[2])
        roll_cmd = float(unpacked[3])
        throttle_left_norm = float(unpacked[7])
        throttle_right_norm = float(unpacked[8])
        airbrake_cmd_mm = float(unpacked[13])
        pitch_cmd, roll_cmd = self._faulted_axis_command(pitch_cmd, roll_cmd)

        if not self.config["enable_control"]:
            return

        mode = str(self.config["command_application"]).lower()
        if mode == "flight_director":
            self._set_int("override_flightdir", 1)
            if valid_mask & CONTROL_VALID_ELEVATOR:
                self._set_float("flight_director_pitch", clamp(pitch_cmd, -15.0, 15.0))
            if valid_mask & CONTROL_VALID_AILERON:
                self._set_float("flight_director_roll", clamp(roll_cmd, -30.0, 30.0))
        elif mode == "joystick":
            self._set_int("override_joystick", 1)
            self._set_int("override_joystick_pitch", 1)
            self._set_int("override_joystick_roll", 1)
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
                self._set_float("yoke_pitch_ratio", pitch_ratio)
                self._set_float("cockpit_yoke_pitch_ratio", pitch_ratio)
                if self.config.get("pitch_trim_assist", True):
                    trim_limit = clamp(float(self.config.get("max_pitch_trim_assist", 0.35)), 0.0, 1.0)
                    trim_gain = max(float(self.config.get("pitch_trim_assist_gain", 0.018)), 0.0)
                    trim_ratio = clamp(pitch_error * trim_gain, -trim_limit, trim_limit)
                    self._set_float("elevator_trim", trim_ratio)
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
        if valid_mask & CONTROL_VALID_AIRBRAKE and math.isfinite(airbrake_cmd_mm):
            self._set_float("speedbrake_ratio", self._managed_speedbrake_ratio(airbrake_cmd_mm / 55.0))

    def _release_overrides(self):
        self._set_int("override_flightdir", 0)
        self._set_int("override_joystick", 0)
        self._set_int("override_joystick_pitch", 0)
        self._set_int("override_joystick_roll", 0)
        self._set_int("override_throttles", 0)
        self._set_float("elevator_trim", 0.0)
        self._set_float("speedbrake_ratio", 0.0)
        self._set_float("throttle_jet_rev_ratio_all", 0.0)
        self._set_float("left_brake_ratio", 0.0)
        self._set_float("right_brake_ratio", 0.0)
        self._set_float("wheel_brake_ratio", 0.0)
        self._set_int("override_toe_brakes", 0)
        if self.config.get("managed_autobrake", True):
            self._set_int("auto_brake_level", 1)
