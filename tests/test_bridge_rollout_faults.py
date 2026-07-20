from __future__ import annotations

import importlib.util
import json
import sys
from tempfile import TemporaryDirectory
import types
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.py"


def load_bridge_module():
    package = types.ModuleType("XPPython3")
    package.xp = types.SimpleNamespace()
    previous = sys.modules.get("XPPython3")
    sys.modules["XPPython3"] = package
    try:
        spec = importlib.util.spec_from_file_location("bridge_rollout_faults_under_test", SOURCE)
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        if previous is None:
            sys.modules.pop("XPPython3", None)
        else:
            sys.modules["XPPython3"] = previous


class BridgeRolloutFaultTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.bridge_module = load_bridge_module()

    def make_interface(self, faults: set[str], params: dict[str, object] | None = None):
        bridge = self.bridge_module.PythonInterface.__new__(self.bridge_module.PythonInterface)
        bridge.config = dict(self.bridge_module.DEFAULT_CONFIG)
        bridge.config.update({"enable_control": True, "managed_reverse": True})
        bridge._nose_gear_override_active = False
        bridge._nose_gear_jam_command_deg = None
        bridge._last_nose_gear_command_deg = None
        bridge._last_reverse_command = [0.0, 0.0]
        bridge._last_wheel_brake_command = 0.0
        bridge._last_ground_spoiler_command = 0.0
        bridge._last_faulted_pitch_command_deg = None
        bridge._last_throttle_command = [None, None]
        bridge._gear_down_command_blocked = False
        bridge._fault_active = lambda name: name in faults
        bridge._fault_param = lambda name, default=None: (params or {}).get(name, default)
        bridge._get = lambda name, default=0.0: {
            "weight_on_wheels": 1,
            "indicated_airspeed_kias": 100.0,
            "ground_speed_mps": 0.0,
            "gear_handle_status": 0.0,
        }.get(name, default)
        bridge._get_float_array = lambda name, count, default=0.0: [0.0] * count if name == "gear_deploy_ratio" else [float(default)] * count
        bridge._set_float = lambda name, value: bridge.float_writes.__setitem__(name, value)
        bridge._set_int = lambda name, value: bridge.int_writes.__setitem__(name, value)
        bridge._set_float_array = lambda name, values: bridge.array_writes.__setitem__(name, list(values))
        bridge.float_writes = {}
        bridge.int_writes = {}
        bridge.array_writes = {}
        return bridge

    def test_startup_marker_records_failure_without_hiding_exception(self) -> None:
        bridge = self.bridge_module.PythonInterface.__new__(self.bridge_module.PythonInterface)
        original_file = self.bridge_module.__file__
        try:
            with TemporaryDirectory() as temporary:
                source = Path(temporary) / "PI_ISMPU_UDP_Bridge.py"
                source.write_text("# marker target\n", encoding="utf-8")
                self.bridge_module.__file__ = str(source)
                bridge._start_plugin = lambda: (_ for _ in ()).throw(RuntimeError("startup probe"))

                with self.assertRaisesRegex(RuntimeError, "startup probe"):
                    bridge.XPluginStart()

                marker = json.loads(source.with_suffix(".runtime.json").read_text(encoding="utf-8"))
                self.assertEqual(marker["status"], "failed")
                self.assertEqual(marker["error"], "startup probe")
        finally:
            self.bridge_module.__file__ = original_file

    def test_flight_loop_marker_records_exception_and_keeps_callback_alive(self) -> None:
        bridge = self.bridge_module.PythonInterface.__new__(self.bridge_module.PythonInterface)
        original_file = self.bridge_module.__file__
        try:
            with TemporaryDirectory() as temporary:
                source = Path(temporary) / "PI_ISMPU_UDP_Bridge.py"
                source.write_text("# marker target\n", encoding="utf-8")
                self.bridge_module.__file__ = str(source)
                bridge.config = {"fault_udp_bind_port": 50112}
                bridge.fault_sock = None
                bridge._flight_loop_seen = False
                bridge._flight_loop = lambda *_args: (_ for _ in ()).throw(RuntimeError("tick probe"))

                self.assertEqual(bridge.flight_loop(0.0, 0.0, 0, None), 1.0)

                marker = json.loads(source.with_suffix(".runtime.json").read_text(encoding="utf-8"))
                self.assertEqual(marker["status"], "flight_loop_failed")
                self.assertEqual(marker["error"], "tick probe")
        finally:
            self.bridge_module.__file__ = original_file

    def test_left_reverse_fault_only_reduces_left_engine(self) -> None:
        bridge = self.make_interface({"reverse_left_fault"}, {"reverse_scale": 0.4})

        bridge._manage_reverse()

        ratios = bridge.array_writes["throttle_jet_rev_ratio"]
        self.assertAlmostEqual(ratios[0], -0.18)
        self.assertAlmostEqual(ratios[1], -0.45)
        self.assertEqual(bridge.float_writes["throttle_jet_rev_ratio_all"], 0.0)

    def test_global_reverse_fault_scales_both_engines(self) -> None:
        bridge = self.make_interface({"reverse_fault"}, {"reverse_scale": 0.4})

        bridge._manage_reverse()

        ratios = bridge.array_writes["throttle_jet_rev_ratio"]
        self.assertAlmostEqual(ratios[0], -0.18)
        self.assertAlmostEqual(ratios[1], -0.18)

    def test_post_touchdown_support_records_brakes_and_ground_spoilers(self) -> None:
        bridge = self.make_interface(set())

        bridge._manage_ground_spoilers()
        bridge._manage_wheel_brakes()

        self.assertEqual(bridge._last_ground_spoiler_command, 1.0)
        self.assertEqual(bridge._last_wheel_brake_command, 0.45)
        self.assertEqual(bridge.float_writes["wheel_brake_ratio"], 0.45)

        bridge._active_fault_names = lambda: set()
        status = bridge._handle_fault_packet(b'{"action":"fault_status"}', ("127.0.0.1", 0))

        self.assertEqual(status["runtime"]["reverse_command_ratio"], [0.0, 0.0])
        self.assertEqual(status["runtime"]["wheel_brake_command_ratio"], 0.45)
        self.assertEqual(status["runtime"]["ground_spoiler_command_ratio"], 1.0)

    def test_touchdown_support_uses_reverse_brakes_and_spoilers_without_steering(self) -> None:
        bridge = self.make_interface(set())

        bridge._manage_ground_spoilers()
        bridge._manage_reverse()
        bridge._manage_autobrake()
        bridge._manage_wheel_brakes()

        self.assertEqual(bridge.array_writes["throttle_jet_rev_ratio"][:2], [-0.45, -0.45])
        self.assertEqual(bridge.float_writes["wheel_brake_ratio"], 0.45)
        self.assertEqual(bridge.float_writes["speedbrake_ratio"], 1.0)
        self.assertEqual(bridge.int_writes["auto_brake_level"], 3)
        self.assertNotIn("override_wheel_steer", bridge.int_writes)

    def test_release_flight_controls_keeps_touchdown_deceleration_and_leaves_steering_unmanaged(self) -> None:
        bridge = self.make_interface(set())

        reply = bridge._handle_fault_packet(b'{"action":"release_flight_controls"}', ("127.0.0.1", 0))

        self.assertTrue(reply["ok"])
        self.assertEqual(reply["action"], "release_flight_controls")
        self.assertTrue(reply["ground_deceleration_managed"])
        self.assertEqual(bridge.int_writes["override_joystick"], 0)
        self.assertEqual(bridge.int_writes["override_joystick_pitch"], 0)
        self.assertEqual(bridge.int_writes["override_joystick_roll"], 0)
        self.assertEqual(bridge.int_writes["override_joystick_heading"], 0)
        self.assertEqual(bridge.array_writes["throttle_jet_rev_ratio"][:2], [-0.45, -0.45])
        self.assertEqual(bridge.float_writes["wheel_brake_ratio"], 0.45)
        self.assertEqual(bridge.float_writes["speedbrake_ratio"], 1.0)
        self.assertNotIn("override_wheel_steer", bridge.int_writes)

    def test_nose_gear_limit_is_held_until_fault_is_cleared(self) -> None:
        bridge = self.make_interface({"nose_gear_jam"}, {"nose_gear_steering_limit_deg": 7.0})
        source = [12.0] + [0.0] * 9
        bridge._get_float_array = lambda _name, _count, default=0.0: list(source)

        bridge._manage_nose_gear_fault()
        source[0] = -4.0
        bridge._manage_nose_gear_fault()

        self.assertEqual(bridge.int_writes["override_wheel_steer"], 1)
        self.assertAlmostEqual(bridge.array_writes["tire_steer_command_deg"][0], 7.0)
        self.assertAlmostEqual(bridge.array_writes["tire_steer_actual_deg"][0], 7.0)

        bridge._fault_active = lambda _name: False
        bridge._manage_nose_gear_fault()

        self.assertEqual(bridge.int_writes["override_wheel_steer"], 0)
        self.assertIsNone(bridge._nose_gear_jam_command_deg)

    def test_external_tiller_is_limited_before_its_first_ground_write(self) -> None:
        bridge = self.make_interface({"nose_gear_jam"}, {"nose_gear_steering_limit_deg": 7.0})
        source = [0.0] * 10
        bridge._get_float_array = lambda _name, _count, default=0.0: list(source)

        bridge._apply_external_tiller(40.0)
        bridge._apply_external_tiller(-40.0)

        self.assertEqual(bridge.int_writes["override_wheel_steer"], 1)
        self.assertAlmostEqual(bridge.array_writes["tire_steer_command_deg"][0], 7.0)
        self.assertAlmostEqual(bridge.array_writes["tire_steer_actual_deg"][0], 7.0)
        self.assertAlmostEqual(bridge._last_nose_gear_command_deg, 7.0)

    def test_external_reverse_fault_scales_the_requested_engine_before_write(self) -> None:
        bridge = self.make_interface({"reverse_left_fault"}, {"reverse_scale": 0.4})

        bridge._apply_external_reverse(True, True)

        self.assertAlmostEqual(bridge.array_writes["throttle_jet_rev_ratio"][0], -0.18)
        self.assertAlmostEqual(bridge.array_writes["throttle_jet_rev_ratio"][1], -0.45)
        self.assertAlmostEqual(bridge._last_reverse_command[0], -0.18)
        self.assertAlmostEqual(bridge._last_reverse_command[1], -0.45)

    def test_engine_failure_records_faulted_throttle_pair(self) -> None:
        bridge = self.make_interface({"engine_fail_left"})

        bridge._apply_throttle_pair(0.7, 0.6)

        self.assertEqual(bridge._last_throttle_command, [0.0, 0.6])
        self.assertEqual(bridge.array_writes["engine_thro_use"][:2], [0.0, 0.6])

    def test_engine_asymmetry_status_marks_only_the_reduced_side(self) -> None:
        bridge = self.make_interface(
            {"engine_asymmetry"},
            {"engine_asymmetry_side": "right"},
        )

        left_status, right_status = bridge._engine_fault_statuses()

        self.assertEqual(left_status, 1)
        self.assertEqual(right_status, 2)

    def test_state_extension_marks_engine_fault_without_callback_error(self) -> None:
        bridge = self.make_interface({"engine_asymmetry"}, {"engine_asymmetry_side": "left"})
        bridge._fault_flags = lambda: 0

        extension = bridge._state_extension(1000.0, 0.0, 0.0)

        self.assertEqual(extension[-11], 1)

    def test_stabilizer_jam_records_faulted_pitch_command(self) -> None:
        bridge = self.make_interface({"stabilizer_jam"}, {"stabilizer_jam_position_deg": -1.25})

        pitch, _roll, _rudder = bridge._faulted_axis_command(3.0, 0.5, 0.0)

        self.assertAlmostEqual(pitch, -1.25)
        self.assertAlmostEqual(bridge._last_faulted_pitch_command_deg, -1.25)

    def test_replacing_or_clearing_fault_profile_resets_stale_stabilizer_feedback(self) -> None:
        bridge = self.make_interface(set())
        self.bridge_module.xp.log = lambda _message: None
        bridge._last_faulted_pitch_command_deg = -1.25

        cleared = bridge._handle_fault_packet(b'{"action":"clear_fault_profile"}', ("127.0.0.1", 0))

        self.assertTrue(cleared["ok"])
        self.assertIsNone(bridge._last_faulted_pitch_command_deg)

        bridge._last_faulted_pitch_command_deg = -1.25
        updated = bridge._handle_fault_packet(
            b'{"action":"set_fault_profile","fault_profile":{"enabled":["engine_asymmetry"]}}',
            ("127.0.0.1", 0),
        )

        self.assertTrue(updated["ok"])
        self.assertEqual(updated["enabled"], ["engine_asymmetry"])
        self.assertIsNone(bridge._last_faulted_pitch_command_deg)

    def test_gear_misconfiguration_records_blocked_down_command(self) -> None:
        bridge = self.make_interface({"gear_misconfig"}, {"gear_fault_mode": "block_down"})
        bridge.config["managed_gear"] = True
        bridge._command_once = lambda _name: self.fail("gear-down command must be blocked")
        observed_counts: list[int] = []
        original_get_float_array = bridge._get_float_array
        bridge._get_float_array = lambda name, count, default=0.0: (
            observed_counts.append(count) or original_get_float_array(name, count, default)
        )

        bridge._manage_gear()

        self.assertTrue(bridge._gear_down_command_blocked)

        bridge._active_fault_names = lambda: {"gear_misconfig"}
        status = bridge._handle_fault_packet(b'{"action":"fault_status"}', ("127.0.0.1", 0))
        self.assertFalse(status["runtime"]["gear_handle_down"])
        self.assertEqual(status["runtime"]["gear_deploy_ratio_max"], 0.0)
        self.assertEqual(observed_counts[-1], 3)

    def test_float_array_uses_only_reported_aircraft_gear_entries(self) -> None:
        bridge = self.make_interface(set())
        delattr(bridge, "_get_float_array")
        bridge.refs = {"gear_deploy_ratio": object()}
        original_get = self.bridge_module.xp.getDatavf if hasattr(self.bridge_module.xp, "getDatavf") else None

        def get_datavf(_ref, values, _offset, _count):
            values[:3] = [0.0, 0.0, 0.0]
            return 3

        self.bridge_module.xp.getDatavf = get_datavf
        try:
            self.assertEqual(bridge._get_float_array("gear_deploy_ratio", 10, 1.0), [0.0, 0.0, 0.0])
        finally:
            if original_get is None:
                delattr(self.bridge_module.xp, "getDatavf")
            else:
                self.bridge_module.xp.getDatavf = original_get


if __name__ == "__main__":
    unittest.main()
