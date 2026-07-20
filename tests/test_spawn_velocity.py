from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
import unittest
from pathlib import Path


def load_spawn_module():
    xppython3 = types.ModuleType("XPPython3")
    xppython3.xp = types.SimpleNamespace(log=lambda _message: None)
    sys.modules.setdefault("XPPython3", xppython3)
    path = Path(__file__).resolve().parents[1] / "plugin" / "PI_UUEE06C_A330_Spawn.py"
    spec = importlib.util.spec_from_file_location("aviacia_test_spawn", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


SPAWN = load_spawn_module()


class SpawnVelocityTests(unittest.TestCase):
    def test_spawn_exposes_writable_local_velocity_datarefs(self) -> None:
        self.assertEqual(SPAWN.DEFAULT_CONFIG["initial_pitch_deg"], 6.0)
        self.assertEqual(SPAWN.DEFAULT_CONFIG["initial_vertical_speed_mps"], -3.5)
        self.assertEqual(SPAWN.DATAREFS["local_vx_mps"], "sim/flightmodel/position/local_vx")
        self.assertEqual(SPAWN.DATAREFS["local_vy_mps"], "sim/flightmodel/position/local_vy")
        self.assertEqual(SPAWN.DATAREFS["local_vz_mps"], "sim/flightmodel/position/local_vz")
        self.assertEqual(SPAWN.DATAREFS["roll_rate_deg_s"], "sim/flightmodel/position/P")
        self.assertEqual(SPAWN.DATAREFS["pitch_rate_deg_s"], "sim/flightmodel/position/Q")
        self.assertEqual(SPAWN.DATAREFS["yaw_rate_deg_s"], "sim/flightmodel/position/R")
        self.assertEqual(SPAWN.DATAREFS["latitude_deg"], "sim/flightmodel/position/latitude")
        self.assertEqual(SPAWN.DATAREFS["longitude_deg"], "sim/flightmodel/position/longitude")
        self.assertEqual(SPAWN.DATAREFS["elevation_m"], "sim/flightmodel/position/elevation")

    def test_snapshot_is_explicitly_kinematic_and_restorable(self) -> None:
        values = {
            "latitude_deg": 55.9,
            "longitude_deg": 37.3,
            "elevation_m": 1200.0,
            "psi": 75.0,
            "theta": 3.0,
            "phi": 0.0,
            "indicated_airspeed_kias": 155.0,
            "true_airspeed_mps": 80.0,
            "local_vx_mps": 77.0,
            "local_vy_mps": -3.0,
            "local_vz_mps": -20.0,
            "roll_rate_deg_s": 0.0,
            "pitch_rate_deg_s": 0.0,
            "yaw_rate_deg_s": 0.0,
            "throttle_ratio_all": 0.22,
            "flap_handle_request_ratio": 0.75,
            "speedbrake_ratio": -0.5,
            "elevator_trim": 0.0,
        }
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._get_dataf = lambda name, default=math.nan: values.get(name, default)

        reply = plugin._kinematic_snapshot_reply()

        self.assertTrue(reply["ok"])
        self.assertEqual(reply["snapshot"]["kind"], "xppython_kinematic_pre_pulse_snapshot")
        self.assertEqual(reply["snapshot"]["schema_version"], 1)
        self.assertAlmostEqual(reply["snapshot"]["local_vy_mps"], -3.0)

    def test_udp_pause_and_resume_are_explicit_commands(self) -> None:
        commands: list[str] = []
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._command_once = commands.append

        paused = plugin._handle_udp_spawn_packet(json.dumps({"action": "pause"}).encode("utf-8"), ("127.0.0.1", 1))
        resumed = plugin._handle_udp_spawn_packet(json.dumps({"action": "resume"}).encode("utf-8"), ("127.0.0.1", 1))

        self.assertEqual(commands, ["pause_on", "pause_off"])
        self.assertEqual(paused["action"], "pause")
        self.assertTrue(paused["paused"])
        self.assertEqual(resumed["action"], "resume")
        self.assertFalse(resumed["paused"])

    def test_udp_release_velocity_lock_only_clears_the_initializer(self) -> None:
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._post_spawn_velocity_lock = {"until": SPAWN.time.monotonic() + 1.0}

        reply = plugin._handle_udp_spawn_packet(
            json.dumps({"action": "release_velocity_lock"}).encode("utf-8"),
            ("127.0.0.1", 1),
        )

        self.assertTrue(reply["was_active"])
        self.assertIsNone(plugin._post_spawn_velocity_lock)

    def test_restore_snapshot_rejects_out_of_envelope_input(self) -> None:
        plugin = object.__new__(SPAWN.PythonInterface)
        snapshot = {
            "schema_version": 1,
            "kind": "xppython_kinematic_pre_pulse_snapshot",
            "latitude_deg": 55.9,
            "longitude_deg": 37.3,
            "elevation_m": 1200.0,
            "heading_deg": 75.0,
            "pitch_deg": 3.0,
            "roll_deg": 0.0,
            "indicated_airspeed_kt": 300.0,
            "true_airspeed_mps": 80.0,
            "local_vx_mps": 77.0,
            "local_vy_mps": -3.0,
            "local_vz_mps": -20.0,
            "roll_rate_deg_s": 0.0,
            "pitch_rate_deg_s": 0.0,
            "yaw_rate_deg_s": 0.0,
            "throttle_ratio": 0.22,
            "flaps_ratio": 0.75,
            "speedbrake_ratio": -0.5,
            "elevator_trim": 0.0,
        }

        with self.assertRaisesRegex(ValueError, "indicated_airspeed_kt"):
            plugin._restore_kinematic_snapshot(snapshot)

    def test_spawn_primes_all_physical_velocity_components(self) -> None:
        writes: dict[str, float] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._set_dataf = lambda name, value: writes.__setitem__(name, value)

        plugin._prime_local_velocity(80.0, 90.0, -3.0)

        self.assertAlmostEqual(writes["local_vx_mps"], 80.0)
        self.assertAlmostEqual(writes["local_vy_mps"], -3.0)
        self.assertAlmostEqual(writes["local_vz_mps"], 0.0)

    def test_spawn_resets_angular_rates_before_teleport(self) -> None:
        writes: dict[str, float] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._set_dataf = lambda name, value: writes.__setitem__(name, value)

        plugin._zero_angular_rates()

        self.assertEqual(writes["roll_rate_deg_s"], 0.0)
        self.assertEqual(writes["pitch_rate_deg_s"], 0.0)
        self.assertEqual(writes["yaw_rate_deg_s"], 0.0)

    def test_gear_up_retry_reissues_command_until_transient_expires(self) -> None:
        commands: list[str] = []
        writes: list[tuple[str, int]] = []
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._pending_gear_up_retry_s = 0.2
        plugin._command_once = commands.append
        plugin._set_datai = lambda name, value: writes.append((name, value))
        plugin._get_datai = lambda _name, default=0: 0
        plugin._get_datavf = lambda _name, _index, default=math.nan: 1.0
        plugin._get_datavi = lambda _name, _index, default=-1: default

        plugin._apply_pending_gear_retraction(0.1)
        plugin._apply_pending_gear_retraction(0.1)
        plugin._apply_pending_gear_retraction(0.1)

        self.assertEqual(commands, ["gear_up", "gear_up"])
        self.assertEqual(
            writes,
            [
                ("gear_handle_downlock_release", 1),
                ("gear_handle_down", 0),
                ("gear_handle_downlock_release", 1),
                ("gear_handle_down", 0),
                ("gear_handle_downlock_release", 0),
            ],
        )
        self.assertEqual(plugin._pending_gear_up_retry_s, 0.0)

    def test_gear_up_retry_releases_downlock_once_retraction_is_physical(self) -> None:
        commands: list[str] = []
        writes: list[tuple[str, int]] = []
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._pending_gear_up_retry_s = 20.0
        plugin._command_once = commands.append
        plugin._set_datai = lambda name, value: writes.append((name, value))
        plugin._get_datai = lambda _name, default=0: 0
        plugin._get_datavf = lambda _name, _index, default=math.nan: 0.0
        plugin._get_datavi = lambda _name, _index, default=-1: default

        plugin._apply_pending_gear_retraction(0.1)

        self.assertEqual(commands, [])
        self.assertEqual(writes, [("gear_handle_downlock_release", 0)])
        self.assertEqual(plugin._pending_gear_up_retry_s, 0.0)

    def test_spawn_status_reports_physical_gear_state(self) -> None:
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._active_weather_gust = None
        plugin._pending_gear_up_retry_s = 8.0
        plugin._get_dataf = lambda _name, default=math.nan: default
        plugin._get_datai = lambda name, default=0: 0 if name == "gear_handle_down" else default
        plugin._get_datavf = lambda name, index, default=math.nan: 0.0 if name == "gear_deploy_ratio" and index < 3 else default
        plugin._get_datavi = lambda _name, _index, default=0: default

        status = plugin._status_reply()

        self.assertTrue(status["gear"]["retracted"])
        self.assertEqual(status["gear"]["gear_handle_request"], -99)
        self.assertEqual(status["gear"]["gear_on_ground"], [-1, -1, -1])
        self.assertEqual(status["gear"]["gear_deploy_ratio_max"], 0.0)
        self.assertEqual(status["gear"]["pending_retraction_s"], 8.0)

    def test_spawn_resets_rollout_controls_before_teleport(self) -> None:
        integer_writes: dict[str, int] = {}
        float_writes: dict[str, float] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._set_datai = lambda name, value: integer_writes.__setitem__(name, value)
        plugin._set_dataf = lambda name, value: float_writes.__setitem__(name, value)

        plugin._reset_controls_for_spawn()

        self.assertEqual(integer_writes["override_joystick"], 0)
        self.assertEqual(integer_writes["override_throttles"], 0)
        self.assertEqual(integer_writes["override_toe_brakes"], 0)
        self.assertEqual(float_writes["elevator_trim"], 0.0)
        self.assertEqual(float_writes["throttle_jet_rev_ratio_all"], 0.0)
        self.assertEqual(float_writes["wheel_brake_ratio"], 0.0)
        self.assertEqual(float_writes["roll_rate_deg_s"], 0.0)
        self.assertEqual(float_writes["pitch_rate_deg_s"], 0.0)
        self.assertEqual(float_writes["yaw_rate_deg_s"], 0.0)

    def test_post_spawn_velocity_lock_reapplies_spawn_physics(self) -> None:
        writes: dict[str, float] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._set_dataf = lambda name, value: writes.__setitem__(name, value)
        plugin._set_datai = lambda name, value: writes.__setitem__(name, value)
        plugin._prime_local_velocity = lambda speed, heading, vertical: writes.update(
            {"primed_speed": speed, "primed_heading": heading, "primed_vertical": vertical}
        )
        plugin._post_spawn_velocity_lock = {
            "until": SPAWN.time.monotonic() + 1.0,
            "speed_mps": 80.0,
            "heading_deg": 75.0,
            "vertical_speed_mps": -3.5,
            "pitch_deg": 6.0,
            "roll_deg": 0.0,
            "throttle_ratio": 0.2,
            "flaps_ratio": 0.5,
        }

        plugin._apply_post_spawn_velocity_lock()

        self.assertEqual(writes["theta"], 6.0)
        self.assertEqual(writes["psi"], 75.0)
        self.assertEqual(writes["throttle_ratio_all"], 0.2)
        self.assertEqual(writes["primed_speed"], 80.0)
        self.assertEqual(writes["primed_vertical"], -3.5)
        self.assertEqual(writes["roll_rate_deg_s"], 0.0)
        self.assertEqual(writes["pitch_rate_deg_s"], 0.0)
        self.assertEqual(writes["yaw_rate_deg_s"], 0.0)
        self.assertNotIn("vh_ind_fpm", writes)
        self.assertNotIn("vh_ind_fpm2", writes)

    def test_spawn_listener_runs_faster_while_velocity_lock_is_active(self) -> None:
        class EmptySocket:
            def recvfrom(self, _size):
                raise BlockingIOError

        plugin = object.__new__(SPAWN.PythonInterface)
        plugin.spawn_sock = EmptySocket()
        plugin.config = {"udp_spawn_max_packets_per_tick": 1}
        plugin._apply_post_spawn_velocity_lock = lambda: None
        plugin._post_spawn_velocity_lock = {"until": SPAWN.time.monotonic() + 1.0}

        self.assertEqual(plugin._udp_spawn_loop(0.0, 0.0, 0, None), 0.05)

        plugin._post_spawn_velocity_lock = None
        self.assertEqual(plugin._udp_spawn_loop(0.0, 0.0, 0, None), 0.1)

    def test_spawn_listener_advances_gust_with_callback_delta_not_legacy_second_argument(self) -> None:
        class EmptySocket:
            def recvfrom(self, _size):
                raise BlockingIOError

        seen: list[float] = []
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin.spawn_sock = EmptySocket()
        plugin.config = {"udp_spawn_max_packets_per_tick": 1}
        plugin._post_spawn_velocity_lock = None
        plugin._apply_post_spawn_velocity_lock = lambda: None
        plugin._apply_active_weather_gust = lambda elapsed_s: seen.append(elapsed_s)

        plugin._udp_spawn_loop(0.125, 192155775.0, 0, None)

        self.assertEqual(seen, [0.125])

    def test_heading_north_maps_to_negative_local_z(self) -> None:
        vx, vy, vz = SPAWN.local_velocity_from_heading(80.0, 0.0)

        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vy, 0.0)
        self.assertAlmostEqual(vz, -80.0)

    def test_heading_east_maps_to_positive_local_x_and_keeps_vertical_rate(self) -> None:
        vx, vy, vz = SPAWN.local_velocity_from_heading(80.0, 90.0, -3.0)

        self.assertAlmostEqual(vx, 80.0)
        self.assertAlmostEqual(vy, -3.0)
        self.assertTrue(math.isclose(vz, 0.0, abs_tol=1e-9))

    def test_udp_scenario_can_override_initial_trim(self) -> None:
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin.config = dict(SPAWN.DEFAULT_CONFIG)
        config = plugin._spawn_config_from_payload(
            {
                "scenario": {
                    "initial_pitch_deg": 5.5,
                    "initial_roll_deg": 1.0,
                    "initial_vertical_speed_mps": -2.8,
                    "post_spawn_velocity_lock_s": 3.0,
                }
            }
        )

        self.assertEqual(config["initial_pitch_deg"], 5.5)
        self.assertEqual(config["initial_roll_deg"], 1.0)
        self.assertEqual(config["initial_vertical_speed_mps"], -2.8)
        self.assertEqual(config["post_spawn_velocity_lock_s"], 3.0)

    def test_spawn_nav_tuning_prefers_facility_magnetic_course(self) -> None:
        writes: dict[str, float] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._set_datai = lambda name, value: writes.__setitem__(name, value)
        plugin._set_dataf = lambda name, value: writes.__setitem__(name, value)
        plugin._get_dataf = lambda name, default=math.nan: 62.941 if name == "nav1_course_degm" else default

        course = plugin._tune_nav1_for_spawn(dict(SPAWN.DEFAULT_CONFIG))

        self.assertAlmostEqual(course, 62.941)
        self.assertAlmostEqual(writes["nav1_obs_degm"], 62.941)
        self.assertAlmostEqual(writes["nav1_obs_deg_mag_pilot"], 62.941)
        self.assertNotIn("nav1_obs_degt", writes)
        self.assertNotIn("nav1_course_degm", writes)

    def test_spawn_nav_tuning_uses_configured_magnetic_fallback(self) -> None:
        writes: dict[str, float] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._set_datai = lambda name, value: writes.__setitem__(name, value)
        plugin._set_dataf = lambda name, value: writes.__setitem__(name, value)
        plugin._get_dataf = lambda _name, default=math.nan: default

        course = plugin._tune_nav1_for_spawn(dict(SPAWN.DEFAULT_CONFIG))

        self.assertAlmostEqual(course, 62.941)
        self.assertAlmostEqual(writes["nav1_obs_degm"], 62.941)

    def test_seeded_weather_gust_is_repeatable_in_simulation_time(self) -> None:
        cfg = {
            "apply_weather": True,
            "random_seed": 4242,
            "weather": {
                "wind_speed_kt": 12.0,
                "wind_dir_deg": 90.0,
                "gust_kt": 4.0,
                "gust_period_s": 8.0,
                "gust_direction_delta_deg": 3.0,
                "turbulence": 0.0,
            },
        }

        def run_gust_schedule():
            writes: dict[str, list[float]] = {}
            plugin = object.__new__(SPAWN.PythonInterface)
            plugin._active_weather_gust = None
            plugin._set_datavf = lambda name, values: writes.__setitem__(name, list(values))
            plugin._apply_weather(cfg)
            plugin._apply_active_weather_gust(2.0)
            return writes, plugin._active_weather_gust

        first_writes, first_state = run_gust_schedule()
        second_writes, second_state = run_gust_schedule()

        self.assertEqual(first_writes, second_writes)
        self.assertEqual(first_state["sim_time_s"], 2.0)
        self.assertEqual(second_state["sim_time_s"], 2.0)
        self.assertNotEqual(first_writes["weather_region_wind_speed_msc"][0], 12.0 * SPAWN.KT_TO_MPS)

    def test_weather_without_gust_stays_static_and_disables_previous_schedule(self) -> None:
        writes: dict[str, list[float]] = {}
        plugin = object.__new__(SPAWN.PythonInterface)
        plugin._active_weather_gust = {"sim_time_s": 99.0}
        plugin._set_datavf = lambda name, values: writes.__setitem__(name, list(values))

        plugin._apply_weather(
            {
                "apply_weather": True,
                "weather": {"wind_speed_kt": 10.0, "wind_dir_deg": 270.0, "turbulence": 0.0},
            }
        )
        plugin._apply_active_weather_gust(10.0)

        self.assertIsNone(plugin._active_weather_gust)
        self.assertEqual(writes["weather_region_wind_speed_msc"], [10.0 * SPAWN.KT_TO_MPS] * 13)
        self.assertEqual(writes["weather_region_wind_direction_degt"], [270.0] * 13)

    def test_seed_changes_gust_phase_without_changing_bounds(self) -> None:
        def sample(seed: int) -> float:
            writes: dict[str, list[float]] = {}
            plugin = object.__new__(SPAWN.PythonInterface)
            plugin._active_weather_gust = None
            plugin._set_datavf = lambda name, values: writes.__setitem__(name, list(values))
            plugin._apply_weather(
                {
                    "apply_weather": True,
                    "random_seed": seed,
                    "weather": {
                        "wind_speed_kt": 2.0,
                        "wind_dir_deg": 0.0,
                        "gust_kt": 6.0,
                        "gust_period_s": 8.0,
                        "turbulence": 0.0,
                    },
                }
            )
            plugin._apply_active_weather_gust(1.0)
            return writes["weather_region_wind_speed_msc"][0] / SPAWN.KT_TO_MPS

        seed_one = sample(1)
        seed_two = sample(2)

        self.assertNotEqual(seed_one, seed_two)
        self.assertGreaterEqual(seed_one, 0.0)
        self.assertGreaterEqual(seed_two, 0.0)
        self.assertLessEqual(seed_one, 8.0)
        self.assertLessEqual(seed_two, 8.0)
