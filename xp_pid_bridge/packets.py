from __future__ import annotations

import math
import struct
import time
import zlib
from dataclasses import dataclass
from typing import ClassVar


MAGIC = 0x504D5349  # 'ISMP' little-endian
MAJOR_VERSION = 1
MINOR_VERSION = 0

MSG_CONTROL_COMMAND = 1
MSG_SIMULATOR_STATE = 2

HEADER_FORMAT = "<IHHHHIIQIII"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)

CONTROL_FORMAT = "<IB" + ("f" * 12) + "BB14s"
CONTROL_SIZE = struct.calcsize(CONTROL_FORMAT)

SIM_STATE_V1_FORMAT = "<dBBddddd" + ("f" * 25)
SIM_STATE_V1_SIZE = struct.calcsize(SIM_STATE_V1_FORMAT)
# V2 appends actuator feedback to the original state payload.  Receivers that
# only understand V1 can still unpack the leading bytes safely.
SIM_STATE_FORMAT = SIM_STATE_V1_FORMAT + ("f" * 7)
SIM_STATE_SIZE = struct.calcsize(SIM_STATE_FORMAT)

CONTROL_VALID_ELEVATOR = 1 << 0
CONTROL_VALID_AILERON = 1 << 1
CONTROL_VALID_RUDDER = 1 << 2
CONTROL_VALID_THROTTLE_RATE = 1 << 3
CONTROL_VALID_THROTTLE_NORM = 1 << 4
CONTROL_VALID_AIRBRAKE = 1 << 5


def now_us() -> int:
    return time.monotonic_ns() // 1000


def clamp(value: float, lower: float, upper: float) -> float:
    if not math.isfinite(value):
        return math.nan
    return max(lower, min(upper, value))


def pack_packet(
    message_type: int,
    payload: bytes,
    sequence: int,
    source_id: int,
    flags: int = 0,
    timestamp_us: int | None = None,
) -> bytes:
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    header = struct.pack(
        HEADER_FORMAT,
        MAGIC,
        MAJOR_VERSION,
        MINOR_VERSION,
        HEADER_SIZE,
        message_type,
        len(payload),
        sequence,
        now_us() if timestamp_us is None else timestamp_us,
        source_id,
        flags,
        crc,
    )
    return header + payload


def unpack_packet(packet: bytes) -> tuple[int, int, int, bytes]:
    if len(packet) < HEADER_SIZE:
        raise ValueError("packet is shorter than the ISMP header")
    (
        magic,
        major,
        _minor,
        header_size,
        message_type,
        payload_size,
        sequence,
        _timestamp_us,
        source_id,
        _flags,
        crc,
    ) = struct.unpack_from(HEADER_FORMAT, packet)
    if magic != MAGIC:
        raise ValueError(f"bad magic 0x{magic:08x}")
    if major != MAJOR_VERSION:
        raise ValueError(f"unsupported major version {major}")
    if header_size != HEADER_SIZE:
        raise ValueError(f"unexpected header size {header_size}")
    expected_len = header_size + payload_size
    if len(packet) < expected_len:
        raise ValueError("packet payload is truncated")
    payload = packet[header_size:expected_len]
    if crc and (zlib.crc32(payload) & 0xFFFFFFFF) != crc:
        raise ValueError("bad payload CRC32")
    return message_type, sequence, source_id, payload


@dataclass(slots=True)
class ControlCommand:
    control_valid_mask: int = CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON
    control_mode: int = 1
    elevator_cmd_g: float = math.nan
    aileron_cmd_deg: float = math.nan
    rudder_cmd_deg: float = math.nan
    throttle_left_rate_deg_s: float = math.nan
    throttle_right_rate_deg_s: float = math.nan
    throttle_left_norm: float = math.nan
    throttle_right_norm: float = math.nan
    nose_wheel_tiller_cmd_mm: float = math.nan
    rudder_pedal_cmd_mm: float = math.nan
    brake_left_cmd_mm: float = math.nan
    brake_right_cmd_mm: float = math.nan
    airbrake_cmd_mm: float = math.nan
    reverse_left_cmd: int = 0
    reverse_right_cmd: int = 0

    FORMAT: ClassVar[str] = CONTROL_FORMAT

    def pack_payload(self) -> bytes:
        return struct.pack(
            self.FORMAT,
            self.control_valid_mask,
            self.control_mode,
            self.elevator_cmd_g,
            self.aileron_cmd_deg,
            self.rudder_cmd_deg,
            self.throttle_left_rate_deg_s,
            self.throttle_right_rate_deg_s,
            self.throttle_left_norm,
            self.throttle_right_norm,
            self.nose_wheel_tiller_cmd_mm,
            self.rudder_pedal_cmd_mm,
            self.brake_left_cmd_mm,
            self.brake_right_cmd_mm,
            self.airbrake_cmd_mm,
            self.reverse_left_cmd,
            self.reverse_right_cmd,
            b"\x00" * 14,
        )

    @classmethod
    def unpack_payload(cls, payload: bytes) -> "ControlCommand":
        if len(payload) < CONTROL_SIZE:
            raise ValueError("control payload is truncated")
        values = struct.unpack_from(cls.FORMAT, payload)
        return cls(*values[:-1])


@dataclass(slots=True)
class SimulatorState:
    sim_time_s: float
    flight_phase: int
    weight_on_wheels: int
    latitude_deg: float
    longitude_deg: float
    local_x_m: float
    local_y_m: float
    local_z_m: float
    radio_altitude_m: float
    baro_altitude_m: float
    indicated_airspeed_mps: float
    true_airspeed_mps: float
    ground_speed_mps: float
    vertical_speed_mps: float
    pitch_deg: float
    roll_deg: float
    yaw_deg: float
    p_deg_s: float
    q_deg_s: float
    r_deg_s: float
    normal_accel_g: float
    longitudinal_accel_mps2: float
    lateral_accel_mps2: float
    heading_error_deg: float
    lateral_deviation_m: float
    localizer_deviation_dots: float
    glideslope_deviation_dots: float
    distance_to_threshold_m: float
    runway_heading_deg: float
    wind_dir_true_deg: float
    wind_speed_mps: float
    crosswind_mps: float
    headwind_mps: float
    yoke_pitch_ratio: float = math.nan
    cockpit_yoke_pitch_ratio: float = math.nan
    elevator_trim_ratio: float = math.nan
    override_joystick: float = math.nan
    override_joystick_pitch: float = math.nan
    override_joystick_roll: float = math.nan
    override_joystick_heading: float = math.nan

    FORMAT: ClassVar[str] = SIM_STATE_FORMAT

    def pack_payload(self) -> bytes:
        return self.to_payload()

    def as_tuple(self) -> tuple[float | int, ...]:
        return tuple(getattr(self, field) for field in self.__dataclass_fields__ if field != "FORMAT")

    def to_payload(self) -> bytes:
        return struct.pack(self.FORMAT, *self.as_tuple())

    @classmethod
    def from_payload(cls, payload: bytes) -> "SimulatorState":
        if len(payload) < SIM_STATE_V1_SIZE:
            raise ValueError("simulator state payload is truncated")
        if len(payload) >= SIM_STATE_SIZE:
            return cls(*struct.unpack_from(cls.FORMAT, payload))
        return cls(*struct.unpack_from(SIM_STATE_V1_FORMAT, payload))
