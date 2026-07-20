from __future__ import annotations

import json
import math
import time
from pathlib import Path

from XPPython3 import xp


FT_TO_M = 0.3048
KT_TO_MPS = 0.514444
NM_TO_M = 1852.0
EARTH_RADIUS_M = 6371000.0
PLUGIN_VERSION = "v160e-20260624"


DEFAULT_CONFIG = {
    "auto_spawn_on_start": False,
    "airport": "UUEE",
    "runway": "06R",
    "ils_ident": "INL",
    "nav1_freq_hz_10khz": 10910,
    "inbound_course_deg_true": 75.079,
    "threshold_lat_deg": 55.96715,
    "threshold_lon_deg": 37.3865417,
    "runway_elevation_ft_msl": 600.0,
    "glideslope_deg": 3.0,
    "threshold_crossing_height_ft": 50.0,
    "spawn_altitude_bias_m": 80.0,
    "spawn_distance_nm": 12.0,
    "lateral_offset_nm": 1.5,
    "intercept_angle_deg": 20.0,
    "approach_speed_kt": 160.0,
    "initial_pitch_deg": 2.0,
    "initial_roll_deg": 0.0,
    "gear_down": True,
    "flaps_full": False,
    "flaps_ratio": 0.5,
    "speedbrake_armed": True,
    "throttle_ratio": 0.22,
    "airspeed_prime_repeats": 8,
    "airspeed_prime_interval_s": 0.08,
    "reset_stall_warning": True,
    "pause_after_spawn": False,
}


DATAREFS = {
    "nav1_freq_hz": "sim/cockpit/radios/nav1_freq_hz",
    "nav1_obs_degm": "sim/cockpit/radios/nav1_obs_degm",
    "nav1_obs_degt": "sim/cockpit/radios/nav1_obs_degt",
    "theta": "sim/flightmodel/position/theta",
    "phi": "sim/flightmodel/position/phi",
    "psi": "sim/flightmodel/position/psi",
    "flap_handle_request_ratio": "sim/cockpit2/controls/flap_handle_request_ratio",
    "speedbrake_ratio": "sim/cockpit2/controls/speedbrake_ratio",
    "throttle_ratio_all": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "autothrottle_enabled": "sim/cockpit2/autopilot/autothrottle_enabled",
    "indicated_airspeed_kias": "sim/flightmodel/position/indicated_airspeed",
    "indicated_airspeed2_kias": "sim/flightmodel/position/indicated_airspeed2",
    "true_airspeed_mps": "sim/flightmodel/position/true_airspeed",
    "vh_ind_fpm": "sim/flightmodel/position/vh_ind_fpm",
    "vh_ind_fpm2": "sim/flightmodel/position/vh_ind_fpm2",
    "stall_warning_ratio": "sim/cockpit2/annunciators/stall_warning_ratio",
    "stallwarning_failure": "sim/flightmodel/failures/stallwarning",
    "sim_speed": "sim/time/sim_speed",
}


COMMANDS = {
    "gear_down": "sim/flight_controls/landing_gear_down",
    "flaps_full": "sim/flight_controls/flaps_down_full",
    "pause_on": "sim/operation/pause_on",
    "pause_off": "sim/operation/pause_off",
}


def destination_point(lat_deg: float, lon_deg: float, bearing_deg: float, distance_m: float):
    lat1 = math.radians(lat_deg)
    lon1 = math.radians(lon_deg)
    brng = math.radians(bearing_deg)
    angular_distance = distance_m / EARTH_RADIUS_M

    lat2 = math.asin(
        math.sin(lat1) * math.cos(angular_distance)
        + math.cos(lat1) * math.sin(angular_distance) * math.cos(brng)
    )
    lon2 = lon1 + math.atan2(
        math.sin(brng) * math.sin(angular_distance) * math.cos(lat1),
        math.cos(angular_distance) - math.sin(lat1) * math.sin(lat2),
    )
    return math.degrees(lat2), ((math.degrees(lon2) + 540.0) % 360.0) - 180.0


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def spawn_altitude_m(config: dict) -> float:
    distance_ft = float(config["spawn_distance_nm"]) * 6076.11549
    height_above_threshold_ft = (
        float(config["threshold_crossing_height_ft"])
        + distance_ft * math.tan(math.radians(float(config["glideslope_deg"])))
    )
    altitude_m = (float(config["runway_elevation_ft_msl"]) + height_above_threshold_ft) * FT_TO_M
    return altitude_m + float(config.get("spawn_altitude_bias_m", 0.0))


class PythonInterface:
    def XPluginStart(self):
        self.Name = "UUEE 06R A330 Spawn"
        self.Sig = "aviacia.uuee06r.a330_spawn"
        self.Desc = "Places the user aircraft on a stabilized A330-style ILS final for UUEE 06R."

        self.config = self._load_config()
        self.refs = {name: xp.findDataRef(path) for name, path in DATAREFS.items()}
        self.commands = {name: xp.findCommand(path) for name, path in COMMANDS.items()}

        self.spawn_command_cb = self._spawn_command
        self.spawn_cmd = xp.createCommand(
            "aviacia/uuee06r/spawn_a330_final",
            "Spawn A330 on UUEE 06R ILS final",
        )
        xp.registerCommandHandler(self.spawn_cmd, self.spawn_command_cb, 1, None)

        item = xp.appendMenuItem(xp.findPluginsMenu(), "Spawn A330 UUEE 06R final", 0)
        self.menu_cb = self._menu_handler
        self.menu_id = xp.createMenu("UUEE 06R Spawn", xp.findPluginsMenu(), item, self.menu_cb, 0)
        xp.appendMenuItem(self.menu_id, f"Spawn 12 NM / right offset / 160 kt ({PLUGIN_VERSION})", 1)

        if self.config.get("auto_spawn_on_start", False):
            xp.registerFlightLoopCallback(self._auto_spawn_once, 1.0, None)

        xp.log(
            "[UUEE06R Spawn] {} loaded; use Plugins > UUEE 06R Spawn > "
            "Spawn 12 NM / right offset / 160 kt".format(PLUGIN_VERSION)
        )
        return self.Name, self.Sig, self.Desc

    def XPluginStop(self):
        xp.unregisterCommandHandler(self.spawn_cmd, self.spawn_command_cb, 1, None)
        xp.destroyMenu(self.menu_id)

    def XPluginEnable(self):
        return 1

    def XPluginDisable(self):
        pass

    def XPluginReceiveMessage(self, inFromWho, inMessage, inParam):
        pass

    def _load_config(self) -> dict:
        config = dict(DEFAULT_CONFIG)
        config_path = Path(__file__).with_suffix(".json")
        if config_path.exists():
            with config_path.open("r", encoding="utf-8") as handle:
                config.update(json.load(handle))
        return config

    def _auto_spawn_once(self, elapsed_since_last_call, elapsed_time_since_last_flight_loop, counter, refcon):
        self.spawn()
        return 0.0

    def _menu_handler(self, in_menu_ref, in_item_ref):
        if in_item_ref == 1:
            self.spawn()

    def _spawn_command(self, command_ref, phase, refcon):
        if phase == 0:
            self.spawn()
        return 1

    def _set_dataf(self, name: str, value: float) -> None:
        ref = self.refs.get(name)
        if ref is not None:
            xp.setDataf(ref, float(value))

    def _set_datai(self, name: str, value: int) -> None:
        ref = self.refs.get(name)
        if ref is not None:
            xp.setDatai(ref, int(value))

    def _command_once(self, name: str) -> None:
        command = self.commands.get(name)
        if command is not None:
            xp.commandOnce(command)

    def spawn(self) -> None:
        cfg = self.config
        inbound_course = float(cfg["inbound_course_deg_true"])
        approach_bearing = (inbound_course + 180.0) % 360.0
        distance_m = float(cfg["spawn_distance_nm"]) * NM_TO_M
        centerline_lat, centerline_lon = destination_point(
            float(cfg["threshold_lat_deg"]),
            float(cfg["threshold_lon_deg"]),
            approach_bearing,
            distance_m,
        )
        lateral_offset_nm = float(cfg.get("lateral_offset_nm", 0.0))
        lateral_offset_m = abs(lateral_offset_nm) * NM_TO_M
        if lateral_offset_m > 0.0:
            # Positive offset means right of the inbound final approach course.
            offset_bearing = (inbound_course + (90.0 if lateral_offset_nm > 0.0 else -90.0)) % 360.0
            lat, lon = destination_point(centerline_lat, centerline_lon, offset_bearing, lateral_offset_m)
        else:
            lat, lon = centerline_lat, centerline_lon
        elevation_m = spawn_altitude_m(cfg)
        speed_mps = float(cfg["approach_speed_kt"]) * KT_TO_MPS
        intercept_angle = abs(float(cfg.get("intercept_angle_deg", 0.0)))
        heading = (inbound_course - math.copysign(intercept_angle, lateral_offset_nm)) % 360.0

        xp.placeUserAtLocation(lat, lon, elevation_m, heading, speed_mps)

        # Let X-Plane initialize the aircraft state, then repeatedly prime speed/attitude.
        # Without this, X-Plane can report near-zero IAS for a few frames after spawn.
        time.sleep(0.05)
        flaps_ratio = clamp(float(cfg.get("flaps_ratio", 1.0 if cfg.get("flaps_full", True) else 0.0)), 0.0, 1.0)
        repeats = max(1, int(cfg.get("airspeed_prime_repeats", 1)))
        interval_s = max(0.0, float(cfg.get("airspeed_prime_interval_s", 0.0)))
        for index in range(repeats):
            self._set_datai("nav1_freq_hz", int(cfg["nav1_freq_hz_10khz"]))
            self._set_dataf("nav1_obs_degm", inbound_course)
            self._set_dataf("nav1_obs_degt", inbound_course)
            self._set_dataf("theta", float(cfg["initial_pitch_deg"]))
            self._set_dataf("phi", float(cfg["initial_roll_deg"]))
            self._set_dataf("psi", heading)
            self._set_datai("autothrottle_enabled", -1)
            self._set_dataf("throttle_ratio_all", float(cfg["throttle_ratio"]))
            self._set_dataf("flap_handle_request_ratio", flaps_ratio)
            self._set_dataf("speedbrake_ratio", -0.5 if cfg.get("speedbrake_armed", True) else 0.0)
            self._set_dataf("indicated_airspeed_kias", float(cfg["approach_speed_kt"]))
            self._set_dataf("indicated_airspeed2_kias", float(cfg["approach_speed_kt"]))
            self._set_dataf("true_airspeed_mps", speed_mps)
            self._set_dataf("vh_ind_fpm", 0.0)
            self._set_dataf("vh_ind_fpm2", 0.0)
            if cfg.get("reset_stall_warning", True):
                self._set_dataf("stall_warning_ratio", 0.0)
                self._set_datai("stallwarning_failure", 0)
            if index < repeats - 1 and interval_s > 0.0:
                time.sleep(interval_s)

        if cfg.get("gear_down", True):
            self._command_once("gear_down")
        if cfg.get("flaps_full", False) or flaps_ratio >= 0.99:
            self._command_once("flaps_full")
        if cfg.get("pause_after_spawn", False):
            self._command_once("pause_on")
        else:
            self._command_once("pause_off")

        xp.log(
            "[UUEE06R Spawn] {} {} {} {}: lat={:.6f}, lon={:.6f}, alt={:.1f} m MSL, "
            "hdg={:.3f}, final={:.3f}, offset={:.1f} NM, speed={:.1f} kt, "
            "flaps={:.2f}, thr={:.2f}, bias={:+.0f} m, NAV1={:.2f} MHz".format(
                cfg["airport"],
                cfg["runway"],
                cfg["ils_ident"],
                PLUGIN_VERSION,
                lat,
                lon,
                elevation_m,
                heading,
                inbound_course,
                lateral_offset_nm,
                float(cfg["approach_speed_kt"]),
                flaps_ratio,
                float(cfg["throttle_ratio"]),
                float(cfg.get("spawn_altitude_bias_m", 0.0)),
                int(cfg["nav1_freq_hz_10khz"]) / 100.0,
            )
        )
