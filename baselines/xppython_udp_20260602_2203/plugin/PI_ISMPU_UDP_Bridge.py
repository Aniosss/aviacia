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
        self.flight_loop_cb = self.flight_loop

        self.state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_sock.setblocking(False)
        self.command_sock.bind((self.config["command_bind_ip"], int(self.config["command_bind_port"])))
        self.state_target = (self.config["state_target_ip"], int(self.config["state_target_port"]))
        self._auto_tune_nav()

        interval = 1.0 / max(float(self.config["send_rate_hz"]), 1.0)
        xp.registerFlightLoopCallback(self.flight_loop_cb, interval, None)
        xp.log(
            "[ISMPU] UDP bridge started: state -> {}:{}, commands <- {}:{}, control={}, pitch_axis_sign={}".format(
                self.state_target[0],
                self.state_target[1],
                self.config["command_bind_ip"],
                self.config["command_bind_port"],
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
        xp.log("[ISMPU] UDP bridge stopped")

    def XPluginEnable(self):
        return 1

    def XPluginDisable(self):
        self._release_overrides()

    def XPluginReceiveMessage(self, inFromWho, inMessage, inParam):
        pass

    def flight_loop(self, elapsed_since_last_call, elapsed_time_since_last_flight_loop, counter, refcon):
        self._drain_commands()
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
        config_path = Path(__file__).with_suffix(".json")
        if config_path.exists():
            with config_path.open("r", encoding="utf-8") as handle:
                user_config = json.load(handle)
            runway = user_config.pop("runway", None)
            config.update(user_config)
            if runway:
                config["runway"].update(runway)
        return config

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
        wind_delta = math.radians(angle_diff_deg(wind_dir, runway_heading))

        hdef = self._get("hsi_hdef_dots")
        vdef = self._get("hsi_vdef_dots")
        if not math.isfinite(hdef):
            hdef = self._get("nav1_hdef_dots")
        if not math.isfinite(vdef):
            vdef = self._get("nav1_vdef_dots")

        dme_nm = self._get("hsi_dme_nm")
        distance_to_threshold_m = dme_nm * 1852.0 if math.isfinite(dme_nm) else math.nan

        values = (
            float(self._get("sim_time_s", 0.0)),
            1,
            int(self._get("weight_on_wheels", 0)),
            float(self._get("latitude_deg")),
            float(self._get("longitude_deg")),
            float(self._get("local_x_m")),
            float(self._get("local_y_m")),
            float(self._get("local_z_m")),
            float(self._get("radio_altitude_ft")) * FT_TO_M,
            float(self._get("baro_altitude_m")),
            float(self._get("indicated_airspeed_kias")) * KIAS_TO_MPS,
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
        packet = pack_packet(MSG_SIMULATOR_STATE, payload, self.sequence, int(self.config["source_id"]))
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
                    self._apply_command(payload)
            except Exception as exc:
                xp.log(f"[ISMPU] command packet ignored: {exc}")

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
        self._set_int("override_toe_brakes", 1)
        self._set_float("left_brake_ratio", brake_ratio)
        self._set_float("right_brake_ratio", brake_ratio)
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
            throttle_values = [v for v in (throttle_left_norm, throttle_right_norm) if math.isfinite(v)]
            if throttle_values:
                throttle = clamp(sum(throttle_values) / len(throttle_values), 0.0, 1.0)
                if self.config.get("force_autothrottle_off", True):
                    self._set_int("autothrottle_enabled", -1)
                if self.config.get("override_throttles", True):
                    self._set_int("override_throttles", 1)
                    throttle_array = [throttle] * 16
                    self._set_float_array("engine_thro_use", throttle_array)
                    self._set_float_array("engine_thro", throttle_array)
                    self._set_float_array("throttle_ratio", throttle_array)
                self._set_float("throttle_ratio_all", throttle)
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
