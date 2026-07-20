from __future__ import annotations

import json
import math
import socket
import time
from pathlib import Path

from XPPython3 import xp


FT_TO_M = 0.3048
KT_TO_MPS = 0.514444
NM_TO_M = 1852.0
EARTH_RADIUS_M = 6371000.0
PLUGIN_VERSION = "vudp-20260629"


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
    "udp_spawn_enabled": True,
    "udp_spawn_bind_ip": "127.0.0.1",
    "udp_spawn_bind_port": 50110,
    "udp_spawn_max_packets_per_tick": 8,
    "altitude_error_m": 0.0,
    "speedbrake_ratio": -0.5,
    "apply_weather": True,
    "apply_weight_and_balance": True,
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
    "weather_region_wind_speed_msc": "sim/weather/region/wind_speed_msc",
    "weather_region_wind_direction_degt": "sim/weather/region/wind_direction_degt",
    "weather_region_turbulence": "sim/weather/region/turbulence",
    "weather_legacy_wind_speed_kt": "sim/weather/wind_speed_kt",
    "weather_legacy_wind_direction_degt": "sim/weather/wind_direction_degt",
    "weather_legacy_turbulence": "sim/weather/turbulence",
    "m_fixed": "sim/flightmodel/weight/m_fixed",
    "m_fuel": "sim/flightmodel/weight/m_fuel",
    "acf_m_empty": "sim/aircraft/weight/acf_m_empty",
    "cg_offset_z": "sim/flightmodel2/misc/cg_offset_z",
    "cg_offset_x": "sim/flightmodel2/misc/cg_offset_x",
    "fuel_totalizer_init_kg": "sim/cockpit2/fuel/fuel_totalizer_init_kg",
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
    return altitude_m + float(config.get("spawn_altitude_bias_m", 0.0)) + float(config.get("altitude_error_m", 0.0))


def finite_float(value, default: float) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    return result if math.isfinite(result) else default


def finite_bool(value, default: bool) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in {"1", "true", "yes", "on"}:
            return True
        if normalized in {"0", "false", "no", "off"}:
            return False
    return default


def merge_if_present(target: dict, source: dict, source_key: str, target_key: str | None = None) -> None:
    if source_key in source and source[source_key] is not None:
        target[target_key or source_key] = source[source_key]


class PythonInterface:
    def XPluginStart(self):
        self.Name = "UUEE 06R A330 Spawn"
        self.Sig = "aviacia.uuee06r.a330_spawn"
        self.Desc = "Places the user aircraft on a stabilized A330-style ILS final for UUEE 06R."

        self.config = self._load_config()
        self.refs = {name: xp.findDataRef(path) for name, path in DATAREFS.items()}
        self.commands = {name: xp.findCommand(path) for name, path in COMMANDS.items()}
        self.spawn_sock = None
        self.udp_spawn_cb = None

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

        if self.config.get("udp_spawn_enabled", True):
            self._start_udp_spawn_listener()

        xp.log(
            "[UUEE06R Spawn] {} loaded; use Plugins > UUEE 06R Spawn > "
            "Spawn 12 NM / right offset / 160 kt; UDP spawn {}:{}".format(
                PLUGIN_VERSION,
                self.config.get("udp_spawn_bind_ip", "127.0.0.1"),
                int(self.config.get("udp_spawn_bind_port", 50110)),
            )
        )
        return self.Name, self.Sig, self.Desc

    def XPluginStop(self):
        if self.udp_spawn_cb is not None:
            xp.unregisterFlightLoopCallback(self.udp_spawn_cb, None)
            self.udp_spawn_cb = None
        if self.spawn_sock is not None:
            self.spawn_sock.close()
            self.spawn_sock = None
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

    def _start_udp_spawn_listener(self) -> None:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.bind(
                (
                    str(self.config.get("udp_spawn_bind_ip", "127.0.0.1")),
                    int(self.config.get("udp_spawn_bind_port", 50110)),
                )
            )
            self.spawn_sock = sock
            self.udp_spawn_cb = self._udp_spawn_loop
            xp.registerFlightLoopCallback(self.udp_spawn_cb, 0.1, None)
            xp.log(
                "[UUEE06R Spawn] UDP spawn listener bound on {}:{}".format(
                    self.config.get("udp_spawn_bind_ip", "127.0.0.1"),
                    int(self.config.get("udp_spawn_bind_port", 50110)),
                )
            )
        except OSError as exc:
            self.spawn_sock = None
            xp.log(f"[UUEE06R Spawn] UDP spawn listener failed: {exc}")

    def _udp_spawn_loop(self, elapsed_since_last_call, elapsed_time_since_last_flight_loop, counter, refcon):
        if self.spawn_sock is None:
            return 0.5
        max_packets = max(1, int(self.config.get("udp_spawn_max_packets_per_tick", 8)))
        for _index in range(max_packets):
            try:
                packet, addr = self.spawn_sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError as exc:
                xp.log(f"[UUEE06R Spawn] UDP recv failed: {exc}")
                break
            reply = self._handle_udp_spawn_packet(packet, addr)
            if reply is not None:
                try:
                    self.spawn_sock.sendto(json.dumps(reply).encode("utf-8"), addr)
                except OSError as exc:
                    xp.log(f"[UUEE06R Spawn] UDP reply failed: {exc}")
        return 0.1

    def _handle_udp_spawn_packet(self, packet: bytes, addr):
        try:
            payload = json.loads(packet.decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("payload must be a JSON object")
            action = str(payload.get("action", "spawn")).lower()
            if action == "ping":
                return {"ok": True, "action": "pong", "version": PLUGIN_VERSION}
            if action != "spawn":
                raise ValueError(f"unsupported action: {action}")
            cfg = self._spawn_config_from_payload(payload)
            self.spawn(cfg)
            return {
                "ok": True,
                "action": "spawn",
                "version": PLUGIN_VERSION,
                "scenario_name": cfg.get("scenario_name", ""),
                "runway": cfg.get("runway", ""),
                "speed_kt": float(cfg.get("approach_speed_kt", 0.0)),
            }
        except Exception as exc:
            xp.log(f"[UUEE06R Spawn] UDP packet from {addr} ignored: {exc}")
            return {"ok": False, "error": str(exc), "version": PLUGIN_VERSION}

    def _spawn_config_from_payload(self, payload: dict) -> dict:
        scenario = payload.get("scenario", payload)
        if not isinstance(scenario, dict):
            raise ValueError("scenario must be a JSON object")

        cfg = dict(self.config)
        cfg["scenario_name"] = str(scenario.get("name", payload.get("name", "")))

        approach = scenario.get("approach", {})
        if isinstance(approach, dict):
            merge_if_present(cfg, approach, "airport")
            merge_if_present(cfg, approach, "runway")
            merge_if_present(cfg, approach, "ils_ident")
            merge_if_present(cfg, approach, "nav1_freq_hz_10khz")
            merge_if_present(cfg, approach, "runway_heading_deg", "inbound_course_deg_true")
            merge_if_present(cfg, approach, "threshold_lat_deg")
            merge_if_present(cfg, approach, "threshold_lon_deg")
            merge_if_present(cfg, approach, "runway_elevation_ft_msl")
            merge_if_present(cfg, approach, "glideslope_deg")
            merge_if_present(cfg, approach, "threshold_crossing_height_ft")

        for key in (
            "spawn_distance_nm",
            "lateral_offset_nm",
            "intercept_angle_deg",
            "altitude_error_m",
            "spawn_altitude_bias_m",
            "gear_down",
            "flaps_ratio",
            "speedbrake_ratio",
            "settle_throttle_norm",
            "gross_weight_kg",
            "fuel_total_kg",
            "cg_offset_m",
            "weather",
            "faults",
        ):
            merge_if_present(cfg, scenario, key)
        merge_if_present(cfg, scenario, "initial_speed_kt", "approach_speed_kt")
        merge_if_present(cfg, scenario, "settle_throttle_norm", "throttle_ratio")

        if "overrides" in payload and isinstance(payload["overrides"], dict):
            cfg.update(payload["overrides"])
        return cfg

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

    def _set_datavf(self, name: str, values) -> None:
        ref = self.refs.get(name)
        if ref is None:
            return
        try:
            xp.setDatavf(ref, list(values), 0, len(values))
        except Exception as exc:
            xp.log(f"[UUEE06R Spawn] setDatavf failed for {name}: {exc}")

    def _get_dataf(self, name: str, default: float = 0.0) -> float:
        ref = self.refs.get(name)
        if ref is None:
            return default
        try:
            return float(xp.getDataf(ref))
        except Exception:
            return default

    def _command_once(self, name: str) -> None:
        command = self.commands.get(name)
        if command is not None:
            xp.commandOnce(command)

    def _apply_weather(self, cfg: dict) -> None:
        weather = cfg.get("weather", {})
        if not cfg.get("apply_weather", True) or not isinstance(weather, dict):
            return
        wind_speed_kt = max(0.0, finite_float(weather.get("wind_speed_kt"), 0.0))
        wind_speed_mps = wind_speed_kt * KT_TO_MPS
        wind_dir_deg = finite_float(weather.get("wind_dir_deg"), 0.0) % 360.0
        turbulence = clamp(finite_float(weather.get("turbulence"), 0.0) * 10.0, 0.0, 10.0)

        self._set_datavf("weather_region_wind_speed_msc", [wind_speed_mps] * 13)
        self._set_datavf("weather_region_wind_direction_degt", [wind_dir_deg] * 13)
        self._set_datavf("weather_region_turbulence", [turbulence] * 13)
        self._set_datavf("weather_legacy_wind_speed_kt", [wind_speed_mps] * 3)
        self._set_datavf("weather_legacy_wind_direction_degt", [wind_dir_deg] * 3)
        self._set_datavf("weather_legacy_turbulence", [turbulence] * 3)

    def _apply_weight_and_balance(self, cfg: dict) -> None:
        if not cfg.get("apply_weight_and_balance", True):
            return
        fuel_total_kg = finite_float(cfg.get("fuel_total_kg"), math.nan)
        if math.isfinite(fuel_total_kg) and fuel_total_kg >= 0.0:
            tank_count = 9
            self._set_datavf("m_fuel", [fuel_total_kg / tank_count] * tank_count)
            self._set_dataf("fuel_totalizer_init_kg", fuel_total_kg)

        cg_offset_m = finite_float(cfg.get("cg_offset_m"), math.nan)
        if math.isfinite(cg_offset_m):
            self._set_dataf("cg_offset_z", cg_offset_m)
            self._set_dataf("cg_offset_x", 0.0)

        gross_weight_kg = finite_float(cfg.get("gross_weight_kg"), math.nan)
        if math.isfinite(gross_weight_kg) and math.isfinite(fuel_total_kg):
            empty_weight_kg = self._get_dataf("acf_m_empty", 0.0)
            payload_kg = max(0.0, gross_weight_kg - fuel_total_kg - empty_weight_kg)
            self._set_dataf("m_fixed", payload_kg)

    def spawn(self, overrides: dict | None = None) -> None:
        cfg = dict(self.config)
        if overrides:
            cfg.update(overrides)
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

        self._apply_weather(cfg)
        self._apply_weight_and_balance(cfg)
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
            speedbrake_ratio = finite_float(
                cfg.get("speedbrake_ratio"),
                -0.5 if cfg.get("speedbrake_armed", True) else 0.0,
            )
            self._set_dataf("speedbrake_ratio", speedbrake_ratio)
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
            "flaps={:.2f}, thr={:.2f}, bias={:+.0f} m, alt_err={:+.0f} m, "
            "wind={:.1f}/{:.0f} kt/deg, scenario={}, NAV1={:.2f} MHz".format(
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
                float(cfg.get("altitude_error_m", 0.0)),
                finite_float(cfg.get("weather", {}).get("wind_speed_kt") if isinstance(cfg.get("weather"), dict) else 0.0, 0.0),
                finite_float(cfg.get("weather", {}).get("wind_dir_deg") if isinstance(cfg.get("weather"), dict) else 0.0, 0.0),
                cfg.get("scenario_name", ""),
                int(cfg["nav1_freq_hz_10khz"]) / 100.0,
            )
        )
