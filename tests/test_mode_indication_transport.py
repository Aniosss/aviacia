from __future__ import annotations

import json
import math
import socket
import tempfile
import threading
import time
import unittest
from pathlib import Path

from xp_pid_bridge.glideslope_controller import run_controller
from xp_pid_bridge.packets import (
    MSG_MODE_INDICATION,
    MSG_SIMULATOR_STATE,
    ModeIndication,
    SimulatorState,
    pack_packet,
    unpack_packet,
)


ROOT = Path(__file__).resolve().parents[1]


def reserve_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


def simulator_state() -> SimulatorState:
    return SimulatorState(
        sim_time_s=10.0,
        flight_phase=1,
        weight_on_wheels=0,
        latitude_deg=55.95,
        longitude_deg=37.3,
        local_x_m=0.0,
        local_y_m=0.0,
        local_z_m=0.0,
        radio_altitude_m=450.0,
        baro_altitude_m=600.0,
        indicated_airspeed_mps=75.0,
        true_airspeed_mps=77.0,
        ground_speed_mps=74.0,
        vertical_speed_mps=-3.0,
        pitch_deg=2.0,
        roll_deg=0.0,
        yaw_deg=75.0,
        p_deg_s=0.0,
        q_deg_s=0.0,
        r_deg_s=0.0,
        normal_accel_g=1.0,
        longitudinal_accel_mps2=0.0,
        lateral_accel_mps2=0.0,
        heading_error_deg=0.1,
        lateral_deviation_m=1.5,
        localizer_deviation_dots=0.1,
        glideslope_deviation_dots=-0.1,
        distance_to_threshold_m=9000.0,
        runway_heading_deg=75.0,
        wind_dir_true_deg=math.nan,
        wind_speed_mps=math.nan,
        crosswind_mps=math.nan,
        headwind_mps=math.nan,
    )


class ModeIndicationTransportTests(unittest.TestCase):
    def test_controller_emits_observational_mode_packet_without_commands(self) -> None:
        state_port = reserve_udp_port()
        mode_port = reserve_udp_port()
        stop_event = threading.Event()
        runner: threading.Thread | None = None
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.settimeout(2.0)
        receiver.bind(("127.0.0.1", mode_port))
        try:
            raw_config = json.loads((ROOT / "config" / "ismpu_bridge_config.json").read_text(encoding="utf-8"))
            raw_config["send_commands"] = False
            raw_config["send_mode_indications"] = True
            raw_config["startup_command_arm_distance_m"] = None
            raw_config["udp"] = {
                "state_bind_ip": "127.0.0.1",
                "state_bind_port": state_port,
                "command_target_ip": "127.0.0.1",
                "command_target_port": reserve_udp_port(),
                "mode_target_ip": "127.0.0.1",
                "mode_target_port": mode_port,
            }
            with tempfile.TemporaryDirectory() as temp_dir:
                config_path = Path(temp_dir) / "mode_transport_config.json"
                config_path.write_text(json.dumps(raw_config), encoding="utf-8")
                runner = threading.Thread(
                    target=run_controller,
                    args=(config_path,),
                    kwargs={"stop_event": stop_event, "log_to_console": False},
                    daemon=True,
                )
                runner.start()
                time.sleep(0.05)
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                    sender.sendto(
                        pack_packet(MSG_SIMULATOR_STATE, simulator_state().to_payload(), 1, 0xACED),
                        ("127.0.0.1", state_port),
                    )
                packet, _address = receiver.recvfrom(2048)

            message_type, _sequence, _source_id, payload = unpack_packet(packet)
            indication = ModeIndication.unpack_payload(payload)
            self.assertEqual(message_type, MSG_MODE_INDICATION)
            self.assertEqual(indication.mode_ii_ready, 1)
            self.assertEqual(indication.mode_loc_capture, 1)
            self.assertEqual(indication.mode_gs_capture, 1)
            self.assertEqual(indication.mode_thrust, 1)
        finally:
            stop_event.set()
            if runner is not None:
                runner.join(timeout=1.5)
            receiver.close()


if __name__ == "__main__":
    unittest.main()
