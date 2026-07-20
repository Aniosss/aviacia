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
PLUGIN_VERSION = "vudp-20260720-paused-prepulse-release"


DEFAULT_CONFIG = {
    "auto_spawn_on_start": False,
    "airport": "UUEE",
    "runway": "06R",
    "ils_ident": "INL",
    "nav1_freq_hz_10khz": 10910,
    # X-Plane's NAV OBS DataRefs are magnetic.  This is the published
    # magnetic course of UUEE 06R INL; the geometric approach remains true.
    "nav1_obs_deg_mag": 62.941,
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
    # A330 final-approach trim at 160 kt: positive body pitch while descending
    # on the 3-degree path. A nearly level teleport creates a large sink.
    "initial_pitch_deg": 6.0,
    "initial_roll_deg": 0.0,
    "initial_vertical_speed_mps": -3.5,
    "gear_down": True,
    # Immediately after a teleport X-Plane can still report weight-on-wheels.
    # Retry gear-up briefly for explicit gear-up scenarios so the first
    # command is not discarded during that transient.
    "gear_retract_retry_s": 45.0,
    "flaps_full": False,
    "flaps_ratio": 0.5,
    "speedbrake_armed": True,
    "throttle_ratio": 0.22,
    "airspeed_prime_repeats": 8,
    "airspeed_prime_interval_s": 0.08,
    # Optional diagnostic lock. It is disabled in the baseline because the
    # flight model still needs to settle freely before the collection gate.
    "post_spawn_velocity_lock_s": 0.0,
    # When the optional lock is active, these may differ from the requested
    # spawn trim. They let a programmatic collector hold a physically
    # coherent glidepath state instead of holding a deliberate intercept
    # offset long enough to create a second artificial capture problem.
    "post_spawn_velocity_lock_pitch_deg": None,
    "post_spawn_velocity_lock_vertical_speed_mps": None,
    "reset_controls_before_spawn": True,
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
    "nav1_course_degm": "sim/cockpit/radios/nav1_course_degm",
    "nav1_frequency_hz_cockpit2": "sim/cockpit2/radios/actuators/nav1_frequency_hz",
    "nav1_obs_deg_mag_pilot": "sim/cockpit2/radios/actuators/nav1_obs_deg_mag_pilot",
    "nav1_course_deg_mag_pilot": "sim/cockpit2/radios/actuators/nav1_course_deg_mag_pilot",
    "theta": "sim/flightmodel/position/theta",
    "phi": "sim/flightmodel/position/phi",
    "psi": "sim/flightmodel/position/psi",
    "latitude_deg": "sim/flightmodel/position/latitude",
    "longitude_deg": "sim/flightmodel/position/longitude",
    "elevation_m": "sim/flightmodel/position/elevation",
    "flap_handle_request_ratio": "sim/cockpit2/controls/flap_handle_request_ratio",
    "speedbrake_ratio": "sim/cockpit2/controls/speedbrake_ratio",
    "throttle_ratio_all": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "engine_n1_percent": "sim/cockpit2/engine/indicators/N1_percent",
    "engine_thrust_n": "sim/cockpit2/engine/indicators/thrust_n",
    "engine_running": "sim/flightmodel/engine/ENGN_running",
    "engine_burning_fuel": "sim/flightmodel2/engines/engine_is_burning_fuel",
    "yoke_pitch_ratio": "sim/joystick/yoke_pitch_ratio",
    "yoke_roll_ratio": "sim/joystick/yoke_roll_ratio",
    "yoke_heading_ratio": "sim/joystick/yoke_heading_ratio",
    "cockpit_yoke_pitch_ratio": "sim/cockpit2/controls/yoke_pitch_ratio",
    "cockpit_yoke_roll_ratio": "sim/cockpit2/controls/yoke_roll_ratio",
    "cockpit_yoke_heading_ratio": "sim/cockpit2/controls/yoke_heading_ratio",
    "elevator_trim": "sim/flightmodel/controls/elv_trim",
    "sim_paused": "sim/time/paused",
    "override_joystick": "sim/operation/override/override_joystick",
    "override_joystick_pitch": "sim/operation/override/override_joystick_pitch",
    "override_joystick_roll": "sim/operation/override/override_joystick_roll",
    "override_joystick_heading": "sim/operation/override/override_joystick_heading",
    "override_flightdir": "sim/operation/override/override_flightdir",
    "flight_director_pitch": "sim/cockpit/autopilot/flight_director_pitch",
    "flight_director_roll": "sim/cockpit/autopilot/flight_director_roll",
    "autothrottle_enabled": "sim/cockpit2/autopilot/autothrottle_enabled",
    "override_throttles": "sim/operation/override/override_throttles",
    "throttle_jet_rev_ratio_all": "sim/cockpit2/engine/actuators/throttle_jet_rev_ratio_all",
    "override_toe_brakes": "sim/operation/override/override_toe_brakes",
    "left_brake_ratio": "sim/cockpit2/controls/left_brake_ratio",
    "right_brake_ratio": "sim/cockpit2/controls/right_brake_ratio",
    "wheel_brake_ratio": "sim/cockpit2/controls/wheel_brake_ratio",
    "indicated_airspeed_kias": "sim/flightmodel/position/indicated_airspeed",
    "indicated_airspeed2_kias": "sim/flightmodel/position/indicated_airspeed2",
    "true_airspeed_mps": "sim/flightmodel/position/true_airspeed",
    "local_vx_mps": "sim/flightmodel/position/local_vx",
    "local_vy_mps": "sim/flightmodel/position/local_vy",
    "local_vz_mps": "sim/flightmodel/position/local_vz",
    "roll_rate_deg_s": "sim/flightmodel/position/P",
    "pitch_rate_deg_s": "sim/flightmodel/position/Q",
    "yaw_rate_deg_s": "sim/flightmodel/position/R",
    "vh_ind_fpm": "sim/flightmodel/position/vh_ind_fpm",
    "vh_ind_fpm2": "sim/flightmodel/position/vh_ind_fpm2",
    "stall_warning_ratio": "sim/cockpit2/annunciators/stall_warning_ratio",
    "stallwarning_failure": "sim/flightmodel/failures/stallwarning",
    "gear_handle_down": "sim/cockpit2/controls/gear_handle_down",
    "gear_handle_request": "sim/cockpit2/controls/gear_handle_request",
    "gear_handle_downlock_release": "sim/cockpit2/controls/gear_handle_downlock_release",
    "gear_deploy_ratio": "sim/flightmodel2/gear/deploy_ratio",
    "gear_on_ground": "sim/flightmodel2/gear/on_ground",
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
    "gear_up": "sim/flight_controls/landing_gear_up",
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


def local_velocity_from_heading(speed_mps: float, heading_deg: float, vertical_speed_mps: float = 0.0) -> tuple[float, float, float]:
    """Convert a true heading to X-Plane local-world velocity components."""
    heading_rad = math.radians(heading_deg)
    return (
        speed_mps * math.sin(heading_rad),
        vertical_speed_mps,
        -speed_mps * math.cos(heading_rad),
    )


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
        self._post_spawn_velocity_lock = None
        self._pending_gear_up_retry_s = 0.0
        self._active_weather_gust = None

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
        self._apply_post_spawn_velocity_lock()
        self._apply_pending_gear_retraction(elapsed_since_last_call)
        # XPPython's second callback argument is not a bounded delta on this
        # simulator build. The first argument is the scheduled callback delta
        # and keeps a seeded gust relative to the spawn event.
        self._apply_active_weather_gust(elapsed_since_last_call)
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
        # Keep the kinematic initializer ahead of bridge telemetry while a
        # teleport is settling; normal UDP polling remains at 10 Hz.
        return 0.05 if self._post_spawn_velocity_lock is not None else 0.1

    def _handle_udp_spawn_packet(self, packet: bytes, addr):
        try:
            payload = json.loads(packet.decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("payload must be a JSON object")
            action = str(payload.get("action", "spawn")).lower()
            if action == "ping":
                return {"ok": True, "action": "pong", "version": PLUGIN_VERSION}
            if action == "status":
                return self._status_reply()
            if action == "snapshot":
                return self._kinematic_snapshot_reply()
            if action == "pause":
                self._command_once("pause_on")
                return {"ok": True, "action": "pause", "version": PLUGIN_VERSION, "paused": True}
            if action == "resume":
                self._command_once("pause_off")
                return {"ok": True, "action": "resume", "version": PLUGIN_VERSION, "paused": False}
            if action == "release_velocity_lock":
                was_active = isinstance(self._post_spawn_velocity_lock, dict)
                self._post_spawn_velocity_lock = None
                return {
                    "ok": True,
                    "action": "release_velocity_lock",
                    "version": PLUGIN_VERSION,
                    "was_active": was_active,
                }
            if action == "restore_snapshot":
                snapshot = payload.get("snapshot")
                if not isinstance(snapshot, dict):
                    raise ValueError("restore_snapshot requires a snapshot object")
                restore_hold_s = clamp(finite_float(payload.get("restore_hold_s"), 0.0), 0.0, 2.0)
                self._restore_kinematic_snapshot(snapshot, restore_hold_s)
                return {
                    "ok": True,
                    "action": "restore_snapshot",
                    "version": PLUGIN_VERSION,
                    "snapshot_schema_version": snapshot.get("schema_version"),
                    "restore_hold_s": restore_hold_s,
                }
            if action == "reload_scripts":
                return {
                    "ok": False,
                    "error": "remote XPPython reload is disabled because it can crash this simulator build",
                    "version": PLUGIN_VERSION,
                }
            if action != "spawn":
                raise ValueError(f"unsupported action: {action}")
            cfg = self._spawn_config_from_payload(payload)
            self.spawn(cfg)
            return {
                "ok": True,
                "action": "spawn",
                "version": PLUGIN_VERSION,
                "scenario_name": cfg.get("scenario_name", ""),
                "scenario_seed": cfg.get("random_seed"),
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
            merge_if_present(cfg, approach, "nav1_obs_deg_mag")
            merge_if_present(cfg, approach, "runway_heading_deg", "inbound_course_deg_true")
            merge_if_present(cfg, approach, "threshold_lat_deg")
            merge_if_present(cfg, approach, "threshold_lon_deg")
            merge_if_present(cfg, approach, "runway_elevation_ft_msl")
            merge_if_present(cfg, approach, "glideslope_deg")
            merge_if_present(cfg, approach, "threshold_crossing_height_ft")

        for key in (
            "spawn_distance_nm",
            "random_seed",
            "lateral_offset_nm",
            "intercept_angle_deg",
            "altitude_error_m",
            "initial_pitch_deg",
            "initial_roll_deg",
            "initial_vertical_speed_mps",
            "post_spawn_velocity_lock_s",
            "post_spawn_velocity_lock_pitch_deg",
            "post_spawn_velocity_lock_vertical_speed_mps",
            "reset_controls_before_spawn",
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

    def _prime_local_velocity(
        self,
        speed_mps: float,
        heading_deg: float,
        vertical_speed_mps: float,
    ) -> None:
        vx_mps, vy_mps, vz_mps = local_velocity_from_heading(
            speed_mps,
            heading_deg,
            vertical_speed_mps,
        )
        self._set_dataf("local_vx_mps", vx_mps)
        self._set_dataf("local_vy_mps", vy_mps)
        self._set_dataf("local_vz_mps", vz_mps)

    def _zero_angular_rates(self) -> None:
        for name in ("roll_rate_deg_s", "pitch_rate_deg_s", "yaw_rate_deg_s"):
            self._set_dataf(name, 0.0)

    def _apply_pending_gear_retraction(self, elapsed_s: float) -> None:
        """Retry gear-up until a post-teleport squat-switch transient clears."""
        remaining_s = max(0.0, finite_float(getattr(self, "_pending_gear_up_retry_s", 0.0), 0.0))
        if remaining_s <= 0.0:
            return
        if self._gear_retracted():
            self._pending_gear_up_retry_s = 0.0
            self._set_datai("gear_handle_downlock_release", 0)
            return
        # A teleport can briefly retain weight-on-wheels. Release the normal
        # downlock only for this short retry window so X-Plane accepts gear up.
        self._set_datai("gear_handle_downlock_release", 1)
        self._set_datai("gear_handle_down", 0)
        self._command_once("gear_up")
        callback_s = max(0.01, finite_float(elapsed_s, 0.1))
        self._pending_gear_up_retry_s = max(0.0, remaining_s - callback_s)
        if self._pending_gear_up_retry_s <= 0.0:
            self._set_datai("gear_handle_downlock_release", 0)

    def _gear_status(self) -> dict:
        ratios = [self._get_datavf("gear_deploy_ratio", index, math.nan) for index in range(3)]
        on_ground = [self._get_datavi("gear_on_ground", index, -1) for index in range(3)]
        measured = [ratio for ratio in ratios if math.isfinite(ratio)]
        return {
            "gear_handle_down": bool(self._get_datai("gear_handle_down", 1) >= 1),
            "gear_handle_request": self._get_datai("gear_handle_request", -99),
            "gear_handle_downlock_release": bool(
                self._get_datai("gear_handle_downlock_release", 0) >= 1
            ),
            "gear_deploy_ratios": ratios,
            "gear_deploy_ratio_max": max(measured) if measured else math.nan,
            "gear_on_ground": on_ground,
            "override_toe_brakes": bool(self._get_datai("override_toe_brakes", 0) >= 1),
        }

    def _gear_retracted(self) -> bool:
        status = self._gear_status()
        ratio_max = float(status["gear_deploy_ratio_max"])
        return not status["gear_handle_down"] and math.isfinite(ratio_max) and ratio_max <= 0.02

    def _reset_controls_for_spawn(self) -> None:
        """Neutralize physical controls left by a prior approach or rollout."""
        self._set_datai("override_flightdir", 0)
        self._set_datai("override_joystick", 0)
        self._set_datai("override_joystick_pitch", 0)
        self._set_datai("override_joystick_roll", 0)
        self._set_datai("override_joystick_heading", 0)
        self._set_datai("override_throttles", 0)
        self._set_datai("override_toe_brakes", 0)
        for name in (
            "yoke_pitch_ratio",
            "yoke_roll_ratio",
            "yoke_heading_ratio",
            "cockpit_yoke_pitch_ratio",
            "cockpit_yoke_roll_ratio",
            "cockpit_yoke_heading_ratio",
            "elevator_trim",
            "flight_director_pitch",
            "flight_director_roll",
            "throttle_jet_rev_ratio_all",
            "left_brake_ratio",
            "right_brake_ratio",
            "wheel_brake_ratio",
            "speedbrake_ratio",
        ):
            self._set_dataf(name, 0.0)
        self._zero_angular_rates()

    def _arm_post_spawn_velocity_lock(
        self,
        cfg: dict,
        speed_mps: float,
        heading_deg: float,
        vertical_speed_mps: float,
        flaps_ratio: float,
    ) -> None:
        duration_s = clamp(finite_float(cfg.get("post_spawn_velocity_lock_s"), 0.0), 0.0, 15.0)
        if duration_s <= 0.0:
            self._post_spawn_velocity_lock = None
            return
        self._post_spawn_velocity_lock = {
            "until": time.monotonic() + duration_s,
            "speed_mps": speed_mps,
            "heading_deg": heading_deg,
            "vertical_speed_mps": finite_float(
                cfg.get("post_spawn_velocity_lock_vertical_speed_mps"), vertical_speed_mps
            ),
            "pitch_deg": finite_float(cfg.get("post_spawn_velocity_lock_pitch_deg"), float(cfg["initial_pitch_deg"])),
            "roll_deg": float(cfg["initial_roll_deg"]),
            "throttle_ratio": float(cfg["throttle_ratio"]),
            "flaps_ratio": flaps_ratio,
        }

    def _apply_post_spawn_velocity_lock(self) -> None:
        lock = self._post_spawn_velocity_lock
        if not isinstance(lock, dict):
            return
        if time.monotonic() >= lock["until"]:
            self._post_spawn_velocity_lock = None
            return

        # placeUserAtLocation updates position immediately, while the flight
        # model rebuilds velocity over later frames. This bounded initializer
        # stops that transient from becoming a PID input.
        self._set_dataf("theta", lock["pitch_deg"])
        self._set_dataf("phi", lock["roll_deg"])
        self._set_dataf("psi", lock["heading_deg"])
        self._set_datai("autothrottle_enabled", -1)
        self._set_dataf("throttle_ratio_all", lock["throttle_ratio"])
        self._set_dataf("flap_handle_request_ratio", lock["flaps_ratio"])
        self._set_dataf("indicated_airspeed_kias", lock["speed_mps"] / KT_TO_MPS)
        self._set_dataf("indicated_airspeed2_kias", lock["speed_mps"] / KT_TO_MPS)
        self._set_dataf("true_airspeed_mps", lock["speed_mps"])
        self._prime_local_velocity(
            lock["speed_mps"],
            lock["heading_deg"],
            lock["vertical_speed_mps"],
        )
        self._zero_angular_rates()

    def _tune_nav1_for_spawn(self, cfg: dict) -> float | None:
        """Tune NAV1 without writing true course into magnetic OBS fields."""
        self._set_datai("nav1_freq_hz", int(cfg["nav1_freq_hz_10khz"]))
        self._set_datai("nav1_frequency_hz_cockpit2", int(cfg["nav1_freq_hz_10khz"]))
        facility_course_mag = self._get_dataf("nav1_course_degm", math.nan)
        configured_course_mag = finite_float(cfg.get("nav1_obs_deg_mag"), math.nan)
        obs_course_mag = (
            facility_course_mag
            if math.isfinite(facility_course_mag) and 0.0 <= facility_course_mag < 360.0
            else configured_course_mag
        )
        if not math.isfinite(obs_course_mag):
            return None
        self._set_dataf("nav1_obs_degm", obs_course_mag)
        self._set_dataf("nav1_obs_deg_mag_pilot", obs_course_mag)
        return obs_course_mag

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

    def _get_datai(self, name: str, default: int = 0) -> int:
        ref = self.refs.get(name)
        if ref is None:
            return default
        try:
            return int(xp.getDatai(ref))
        except Exception:
            return default

    def _get_datavf(self, name: str, index: int, default: float = 0.0) -> float:
        ref = self.refs.get(name)
        if ref is None:
            return default
        try:
            values = [0.0]
            count = xp.getDatavf(ref, values, int(index), 1)
            return float(values[0]) if count else default
        except Exception:
            return default

    def _get_datavi(self, name: str, index: int, default: int = 0) -> int:
        ref = self.refs.get(name)
        if ref is None:
            return default
        try:
            values = [0]
            count = xp.getDatavi(ref, values, int(index), 1)
            return int(values[0]) if count else default
        except Exception:
            return default

    def _status_reply(self) -> dict:
        gust = getattr(self, "_active_weather_gust", None)
        gear = self._gear_status()
        return {
            "ok": True,
            "action": "status",
            "version": PLUGIN_VERSION,
            "paused": bool(self._get_datai("sim_paused", 0)),
            "engine": {
                "throttle_ratio_all": self._get_dataf("throttle_ratio_all", math.nan),
                "engine_n1_percent_0": self._get_datavf("engine_n1_percent", 0, math.nan),
                "engine_n1_percent_1": self._get_datavf("engine_n1_percent", 1, math.nan),
                "engine_thrust_n_0": self._get_datavf("engine_thrust_n", 0, math.nan),
                "engine_thrust_n_1": self._get_datavf("engine_thrust_n", 1, math.nan),
                "engine_running_0": self._get_datavi("engine_running", 0),
                "engine_running_1": self._get_datavi("engine_running", 1),
                "engine_burning_fuel_0": self._get_datavi("engine_burning_fuel", 0),
                "engine_burning_fuel_1": self._get_datavi("engine_burning_fuel", 1),
            },
            "controls": {
                "yoke_pitch_ratio": self._get_dataf("yoke_pitch_ratio", math.nan),
                "yoke_roll_ratio": self._get_dataf("yoke_roll_ratio", math.nan),
                "cockpit_yoke_pitch_ratio": self._get_dataf("cockpit_yoke_pitch_ratio", math.nan),
                "cockpit_yoke_roll_ratio": self._get_dataf("cockpit_yoke_roll_ratio", math.nan),
                "elevator_trim": self._get_dataf("elevator_trim", math.nan),
                "override_joystick": self._get_datai("override_joystick"),
                "override_joystick_pitch": self._get_datai("override_joystick_pitch"),
                "override_joystick_roll": self._get_datai("override_joystick_roll"),
                "override_flightdir": self._get_datai("override_flightdir"),
                "flight_director_pitch": self._get_dataf("flight_director_pitch", math.nan),
                "flight_director_roll": self._get_dataf("flight_director_roll", math.nan),
            },
            "gear": {
                **gear,
                "retracted": self._gear_retracted(),
                "pending_retraction_s": max(
                    0.0,
                    finite_float(getattr(self, "_pending_gear_up_retry_s", 0.0), 0.0),
                ),
            },
            "weather": {
                "deterministic_gust_active": isinstance(gust, dict),
                "base_wind_speed_kt": gust.get("base_wind_speed_kt") if isinstance(gust, dict) else None,
                "base_wind_dir_deg": gust.get("base_wind_dir_deg") if isinstance(gust, dict) else None,
                "gust_kt": gust.get("gust_kt") if isinstance(gust, dict) else 0.0,
                "gust_period_s": gust.get("period_s") if isinstance(gust, dict) else None,
                "sim_time_s": gust.get("sim_time_s") if isinstance(gust, dict) else None,
                "current_wind_speed_kt": gust.get("current_wind_speed_kt") if isinstance(gust, dict) else None,
                "current_wind_dir_deg": gust.get("current_wind_dir_deg") if isinstance(gust, dict) else None,
            },
        }

    def _kinematic_snapshot_reply(self) -> dict:
        """Return a bounded, replayable pre-pulse state.

        This is deliberately a kinematic snapshot rather than a simulator
        save-state.  It captures only values that this plugin can restore
        through normal X-Plane DataRefs and ``placeUserAtLocation``.  A later
        diagnostic must still prove post-restore tolerance before treating
        two signed pulses as matched observations.
        """
        return {
            "ok": True,
            "action": "snapshot",
            "version": PLUGIN_VERSION,
            "snapshot": {
                "schema_version": 1,
                "kind": "xppython_kinematic_pre_pulse_snapshot",
                "latitude_deg": self._get_dataf("latitude_deg", math.nan),
                "longitude_deg": self._get_dataf("longitude_deg", math.nan),
                "elevation_m": self._get_dataf("elevation_m", math.nan),
                "heading_deg": self._get_dataf("psi", math.nan),
                "pitch_deg": self._get_dataf("theta", math.nan),
                "roll_deg": self._get_dataf("phi", math.nan),
                "indicated_airspeed_kt": self._get_dataf("indicated_airspeed_kias", math.nan),
                "true_airspeed_mps": self._get_dataf("true_airspeed_mps", math.nan),
                "local_vx_mps": self._get_dataf("local_vx_mps", math.nan),
                "local_vy_mps": self._get_dataf("local_vy_mps", math.nan),
                "local_vz_mps": self._get_dataf("local_vz_mps", math.nan),
                "roll_rate_deg_s": self._get_dataf("roll_rate_deg_s", math.nan),
                "pitch_rate_deg_s": self._get_dataf("pitch_rate_deg_s", math.nan),
                "yaw_rate_deg_s": self._get_dataf("yaw_rate_deg_s", math.nan),
                "throttle_ratio": self._get_dataf("throttle_ratio_all", math.nan),
                "flaps_ratio": self._get_dataf("flap_handle_request_ratio", math.nan),
                "speedbrake_ratio": self._get_dataf("speedbrake_ratio", math.nan),
                "elevator_trim": self._get_dataf("elevator_trim", math.nan),
            },
        }

    def _restore_kinematic_snapshot(self, snapshot: dict, restore_hold_s: float = 0.0) -> None:
        """Restore an explicitly bounded kinematic diagnostic snapshot.

        The operation resets stale controller/rollout overrides first, then
        recreates the recorded position, velocity, attitude and simple energy
        state.  It never restores hidden flight-model state or changes fault
        injection, weather, PID coefficients, or safety limits.
        """
        if snapshot.get("kind") != "xppython_kinematic_pre_pulse_snapshot":
            raise ValueError("unsupported snapshot kind")
        if int(snapshot.get("schema_version", 0)) != 1:
            raise ValueError("unsupported snapshot schema_version")

        def bounded(name: str, lower: float, upper: float) -> float:
            value = finite_float(snapshot.get(name), math.nan)
            if not math.isfinite(value) or value < lower or value > upper:
                raise ValueError(f"snapshot {name} outside [{lower}, {upper}]")
            return value

        latitude_deg = bounded("latitude_deg", -90.0, 90.0)
        longitude_deg = bounded("longitude_deg", -180.0, 180.0)
        elevation_m = bounded("elevation_m", -500.0, 20000.0)
        heading_deg = bounded("heading_deg", 0.0, 360.0)
        pitch_deg = bounded("pitch_deg", -20.0, 20.0)
        roll_deg = bounded("roll_deg", -45.0, 45.0)
        ias_kt = bounded("indicated_airspeed_kt", 100.0, 260.0)
        tas_mps = bounded("true_airspeed_mps", 30.0, 150.0)
        throttle_ratio = bounded("throttle_ratio", 0.0, 1.0)
        flaps_ratio = bounded("flaps_ratio", 0.0, 1.0)
        speedbrake_ratio = bounded("speedbrake_ratio", -0.5, 1.0)
        elevator_trim = bounded("elevator_trim", -1.0, 1.0)
        local_vx_mps = bounded("local_vx_mps", -180.0, 180.0)
        local_vy_mps = bounded("local_vy_mps", -60.0, 60.0)
        local_vz_mps = bounded("local_vz_mps", -180.0, 180.0)
        roll_rate_deg_s = bounded("roll_rate_deg_s", -10.0, 10.0)
        pitch_rate_deg_s = bounded("pitch_rate_deg_s", -10.0, 10.0)
        yaw_rate_deg_s = bounded("yaw_rate_deg_s", -10.0, 10.0)

        self._post_spawn_velocity_lock = None
        self._pending_gear_up_retry_s = 0.0
        self._reset_controls_for_spawn()
        xp.placeUserAtLocation(latitude_deg, longitude_deg, elevation_m, heading_deg, tas_mps)
        time.sleep(0.05)
        # X-Plane may clear IAS, throttle and flap requests for a few frames
        # after a teleport.  Match the regular spawn initializer rather than
        # accepting a one-frame restore that only looks correct in the reply.
        repeats = max(1, int(self.config.get("airspeed_prime_repeats", 1)))
        interval_s = max(0.0, float(self.config.get("airspeed_prime_interval_s", 0.0)))
        for index in range(repeats):
            self._set_dataf("theta", pitch_deg)
            self._set_dataf("phi", roll_deg)
            self._set_dataf("psi", heading_deg)
            self._set_datai("autothrottle_enabled", -1)
            self._set_dataf("throttle_ratio_all", throttle_ratio)
            self._set_dataf("flap_handle_request_ratio", flaps_ratio)
            self._set_dataf("speedbrake_ratio", speedbrake_ratio)
            self._set_dataf("elevator_trim", elevator_trim)
            self._set_dataf("indicated_airspeed_kias", ias_kt)
            self._set_dataf("indicated_airspeed2_kias", ias_kt)
            self._set_dataf("true_airspeed_mps", tas_mps)
            self._set_dataf("local_vx_mps", local_vx_mps)
            self._set_dataf("local_vy_mps", local_vy_mps)
            self._set_dataf("local_vz_mps", local_vz_mps)
            self._set_dataf("roll_rate_deg_s", roll_rate_deg_s)
            self._set_dataf("pitch_rate_deg_s", pitch_rate_deg_s)
            self._set_dataf("yaw_rate_deg_s", yaw_rate_deg_s)
            if index < repeats - 1 and interval_s > 0.0:
                time.sleep(interval_s)
        if restore_hold_s > 0.0:
            # The immediate post-teleport flight model can overwrite attitude
            # and IAS between the synchronous writes above and the next frame.
            # A short, explicit kinematic hold makes the reset observable; a
            # later direct-input protocol must wait for it to expire before
            # any pulse is armed.
            self._post_spawn_velocity_lock = {
                "until": time.monotonic() + restore_hold_s,
                "speed_mps": tas_mps,
                "heading_deg": heading_deg,
                "vertical_speed_mps": local_vy_mps,
                "pitch_deg": pitch_deg,
                "roll_deg": roll_deg,
                "throttle_ratio": throttle_ratio,
                "flaps_ratio": flaps_ratio,
            }
            self._apply_post_spawn_velocity_lock()

    def _command_once(self, name: str) -> None:
        command = self.commands.get(name)
        if command is not None:
            xp.commandOnce(command)

    def _write_weather(self, wind_speed_kt: float, wind_dir_deg: float, turbulence: float) -> None:
        wind_speed_mps = max(0.0, wind_speed_kt) * KT_TO_MPS
        wind_dir_deg = wind_dir_deg % 360.0

        self._set_datavf("weather_region_wind_speed_msc", [wind_speed_mps] * 13)
        self._set_datavf("weather_region_wind_direction_degt", [wind_dir_deg] * 13)
        self._set_datavf("weather_region_turbulence", [turbulence] * 13)
        self._set_datavf("weather_legacy_wind_speed_kt", [wind_speed_mps] * 3)
        self._set_datavf("weather_legacy_wind_direction_degt", [wind_dir_deg] * 3)
        self._set_datavf("weather_legacy_turbulence", [turbulence] * 3)

    def _apply_active_weather_gust(self, elapsed_time_since_last_flight_loop: float) -> None:
        """Advance a seeded physical gust using X-Plane simulation time, not wall time."""
        gust = getattr(self, "_active_weather_gust", None)
        if not isinstance(gust, dict):
            return

        elapsed_s = max(0.0, finite_float(elapsed_time_since_last_flight_loop, 0.0))
        gust["sim_time_s"] += elapsed_s
        phase_rad = math.radians(gust["phase_deg"]) + (2.0 * math.pi * gust["sim_time_s"] / gust["period_s"])
        wind_speed_kt = max(0.0, gust["base_wind_speed_kt"] + gust["gust_kt"] * math.sin(phase_rad))
        wind_dir_deg = (gust["base_wind_dir_deg"] + gust["gust_direction_delta_deg"] * math.sin(phase_rad)) % 360.0
        gust["current_wind_speed_kt"] = wind_speed_kt
        gust["current_wind_dir_deg"] = wind_dir_deg
        self._write_weather(wind_speed_kt, wind_dir_deg, gust["turbulence"])

    def _apply_weather(self, cfg: dict) -> None:
        weather = cfg.get("weather", {})
        if not cfg.get("apply_weather", True) or not isinstance(weather, dict):
            self._active_weather_gust = None
            return
        wind_speed_kt = max(0.0, finite_float(weather.get("wind_speed_kt"), 0.0))
        wind_dir_deg = finite_float(weather.get("wind_dir_deg"), 0.0) % 360.0
        turbulence = clamp(finite_float(weather.get("turbulence"), 0.0) * 10.0, 0.0, 10.0)
        gust_kt = clamp(finite_float(weather.get("gust_kt"), 0.0), 0.0, 60.0)
        self._active_weather_gust = None
        self._write_weather(wind_speed_kt, wind_dir_deg, turbulence)
        if gust_kt <= 0.0:
            return

        seed = int(finite_float(cfg.get("random_seed"), 0.0))
        configured_phase_deg = finite_float(weather.get("gust_phase_deg"), math.nan)
        phase_deg = configured_phase_deg if math.isfinite(configured_phase_deg) else float((seed * 137) % 360)
        self._active_weather_gust = {
            "base_wind_speed_kt": wind_speed_kt,
            "base_wind_dir_deg": wind_dir_deg,
            "gust_kt": gust_kt,
            "period_s": clamp(finite_float(weather.get("gust_period_s"), 8.0), 1.0, 120.0),
            "gust_direction_delta_deg": clamp(
                finite_float(weather.get("gust_direction_delta_deg"), 0.0),
                -45.0,
                45.0,
            ),
            "phase_deg": phase_deg % 360.0,
            "sim_time_s": 0.0,
            "turbulence": turbulence,
            "current_wind_speed_kt": wind_speed_kt,
            "current_wind_dir_deg": wind_dir_deg,
        }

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
        initial_vertical_speed_mps = finite_float(cfg.get("initial_vertical_speed_mps"), 0.0)
        intercept_angle = abs(float(cfg.get("intercept_angle_deg", 0.0)))
        heading = (inbound_course - math.copysign(intercept_angle, lateral_offset_nm)) % 360.0
        if finite_bool(cfg.get("reset_controls_before_spawn"), True):
            self._reset_controls_for_spawn()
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
            self._tune_nav1_for_spawn(cfg)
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
            # IAS/TAS DataRefs alone do not initialize the flight-model's
            # physical velocity.  Prime its local OGL velocity explicitly so
            # a spawn cannot retain a vertical impulse from the prior episode.
            self._prime_local_velocity(speed_mps, heading, initial_vertical_speed_mps)
            self._zero_angular_rates()
            if cfg.get("reset_stall_warning", True):
                self._set_dataf("stall_warning_ratio", 0.0)
                self._set_datai("stallwarning_failure", 0)
            if index < repeats - 1 and interval_s > 0.0:
                time.sleep(interval_s)

        if cfg.get("gear_down", True):
            self._pending_gear_up_retry_s = 0.0
            self._set_datai("gear_handle_downlock_release", 0)
            self._command_once("gear_down")
        else:
            # Episodes are run in one X-Plane session. Explicitly retract here
            # so a gear-down state from the prior episode cannot mask a
            # block-down failure injected after spawn.
            self._set_datai("gear_handle_downlock_release", 1)
            self._set_datai("gear_handle_down", 0)
            self._command_once("gear_up")
            self._pending_gear_up_retry_s = max(
                0.0,
                finite_float(cfg.get("gear_retract_retry_s"), DEFAULT_CONFIG["gear_retract_retry_s"]),
            )
        if cfg.get("flaps_full", False) or flaps_ratio >= 0.99:
            self._command_once("flaps_full")
        self._arm_post_spawn_velocity_lock(
            cfg,
            speed_mps,
            heading,
            initial_vertical_speed_mps,
            flaps_ratio,
        )
        if cfg.get("pause_after_spawn", False):
            self._command_once("pause_on")
        else:
            self._command_once("pause_off")

        xp.log(
            "[UUEE06R Spawn] {} {} {} {}: lat={:.6f}, lon={:.6f}, alt={:.1f} m MSL, "
            "hdg={:.3f}, final={:.3f}, offset={:.1f} NM, speed={:.1f} kt, "
            "flaps={:.2f}, thr={:.2f}, vs={:+.1f} m/s, bias={:+.0f} m, alt_err={:+.0f} m, "
            "wind={:.1f}/{:.0f} kt/deg, scenario={} seed={} NAV1={:.2f} MHz".format(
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
                initial_vertical_speed_mps,
                float(cfg.get("spawn_altitude_bias_m", 0.0)),
                float(cfg.get("altitude_error_m", 0.0)),
                finite_float(cfg.get("weather", {}).get("wind_speed_kt") if isinstance(cfg.get("weather"), dict) else 0.0, 0.0),
                finite_float(cfg.get("weather", {}).get("wind_dir_deg") if isinstance(cfg.get("weather"), dict) else 0.0, 0.0),
                cfg.get("scenario_name", ""),
                cfg.get("random_seed", "-"),
                int(cfg["nav1_freq_hz_10khz"]) / 100.0,
            )
        )
