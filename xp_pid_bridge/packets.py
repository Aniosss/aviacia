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
MSG_MODE_INDICATION = 3
MSG_DATAREF_MAP_STATUS = 8

HEADER_FORMAT = "<IHHHHIIQIII"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)

CONTROL_FORMAT = "<IB" + ("f" * 12) + "BB14s"
CONTROL_SIZE = struct.calcsize(CONTROL_FORMAT)

MODE_INDICATION_FORMAT = "<11BI3f5s"
MODE_INDICATION_SIZE = struct.calcsize(MODE_INDICATION_FORMAT)

SIM_STATE_V1_FORMAT = "<dBBddddd" + ("f" * 25)
SIM_STATE_V1_SIZE = struct.calcsize(SIM_STATE_V1_FORMAT)
# V2 appends actuator feedback to the original state payload.  Receivers that
# only understand V1 can still unpack the leading bytes safely.
SIM_STATE_FORMAT = SIM_STATE_V1_FORMAT + ("f" * 7)
SIM_STATE_SIZE = struct.calcsize(SIM_STATE_FORMAT)
# V3 is append-only.  It carries the configuration, feedback, environment,
# validity and adapter-status groups required by the current ISMPU ICD.  V1
# and V2 readers can keep consuming their fixed prefixes unchanged.
SIM_STATE_V3_EXTENSION_FORMAT = (
    "QHfffBBBBfffBffffffBBffBBffffffBfBffffBBBBBBBQQQI"
)
SIM_STATE_V3_FORMAT = SIM_STATE_FORMAT + SIM_STATE_V3_EXTENSION_FORMAT
SIM_STATE_V3_SIZE = struct.calcsize(SIM_STATE_V3_FORMAT)

DATAREF_MAP_STATUS_FORMAT = "<IHHHHII"
DATAREF_MAP_STATUS_SIZE = struct.calcsize(DATAREF_MAP_STATUS_FORMAT)

ADAPTER_STATUS_XPLANE_CONNECTED = 1 << 0
ADAPTER_STATUS_PAUSED = 1 << 1
ADAPTER_STATUS_DATAREF_MISSING = 1 << 2
ADAPTER_STATUS_COMMAND_MISSING = 1 << 3
ADAPTER_STATUS_DEGRADED_RATE = 1 << 4

CONTROL_VALID_ELEVATOR = 1 << 0
CONTROL_VALID_AILERON = 1 << 1
CONTROL_VALID_RUDDER = 1 << 2
CONTROL_VALID_THROTTLE_RATE = 1 << 3
CONTROL_VALID_THROTTLE_NORM = 1 << 4
CONTROL_VALID_AIRBRAKE = 1 << 5
CONTROL_VALID_NOSE_WHEEL_TILLER = 1 << 6
CONTROL_VALID_RUDDER_PEDAL = 1 << 7
CONTROL_VALID_WHEEL_BRAKES = 1 << 8
CONTROL_VALID_REVERSE = 1 << 9

# Section 7 of the ISMPU specification.  The mode travels with every command
# so external stands can use the same binary contract across approach and
# ground phases.  Channel-level safety is still enforced by the bridge.
CONTROL_MODE_OFF = 0
CONTROL_MODE_APPROACH = 1
CONTROL_MODE_LANDING = 2
CONTROL_MODE_ROLLOUT = 3
CONTROL_MODE_TAXI = 4
CONTROL_MODE_MANUAL_TEST = 5
CONTROL_MODE_KNOWN = frozenset(
    {
        CONTROL_MODE_OFF,
        CONTROL_MODE_APPROACH,
        CONTROL_MODE_LANDING,
        CONTROL_MODE_ROLLOUT,
        CONTROL_MODE_TAXI,
        CONTROL_MODE_MANUAL_TEST,
    }
)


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


def unpack_packet_with_flags(packet: bytes) -> tuple[int, int, int, int, bytes]:
    """Unpack an ISMP packet while preserving its transport flags.

    ``unpack_packet`` remains the compatibility API for existing consumers.
    Controllers that must react to an active simulator fault use this richer
    form, because fault state is carried in the authenticated header rather
    than the fixed simulator-state payload.
    """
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
        flags,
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
    return message_type, sequence, source_id, flags, payload


def unpack_packet(packet: bytes) -> tuple[int, int, int, bytes]:
    """Unpack an ISMP packet using the legacy four-value return contract."""
    message_type, sequence, source_id, _flags, payload = unpack_packet_with_flags(packet)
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
class ModeIndication:
    """Wire-compatible controller mode and quality indication for an external stand."""

    mode_ii_ready: int = 0
    mode_loc_capture: int = 0
    mode_loc_track: int = 0
    mode_gs_capture: int = 0
    mode_gs_track: int = 0
    mode_flare: int = 0
    mode_align: int = 0
    mode_rollout: int = 0
    mode_taxi: int = 0
    mode_speed: int = 0
    mode_thrust: int = 0
    warning_flags: int = 0
    quality_lateral_error_m: float = math.nan
    quality_heading_error_deg: float = math.nan
    quality_speed_error_mps: float = math.nan

    FORMAT: ClassVar[str] = MODE_INDICATION_FORMAT

    def pack_payload(self) -> bytes:
        modes = (
            self.mode_ii_ready,
            self.mode_loc_capture,
            self.mode_loc_track,
            self.mode_gs_capture,
            self.mode_gs_track,
            self.mode_flare,
            self.mode_align,
            self.mode_rollout,
            self.mode_taxi,
            self.mode_speed,
            self.mode_thrust,
        )
        if any(value not in (0, 1, False, True) for value in modes):
            raise ValueError("mode indication flags must be binary")
        return struct.pack(
            self.FORMAT,
            *(int(value) for value in modes),
            int(self.warning_flags) & 0xFFFFFFFF,
            self.quality_lateral_error_m,
            self.quality_heading_error_deg,
            self.quality_speed_error_mps,
            b"\x00" * 5,
        )

    @classmethod
    def unpack_payload(cls, payload: bytes) -> "ModeIndication":
        if len(payload) < MODE_INDICATION_SIZE:
            raise ValueError("mode indication payload is truncated")
        values = struct.unpack_from(cls.FORMAT, payload)
        return cls(*values[:-1])


@dataclass(slots=True)
class DataRefMapStatus:
    """Compact status of the DataRef/Command map resolved for this session."""

    map_revision: int = 1
    dataref_total: int = 0
    dataref_missing: int = 0
    command_total: int = 0
    command_missing: int = 0
    adapter_status: int = 0
    map_checksum: int = 0

    FORMAT: ClassVar[str] = DATAREF_MAP_STATUS_FORMAT

    def pack_payload(self) -> bytes:
        return struct.pack(
            self.FORMAT,
            int(self.map_revision) & 0xFFFFFFFF,
            int(self.dataref_total) & 0xFFFF,
            int(self.dataref_missing) & 0xFFFF,
            int(self.command_total) & 0xFFFF,
            int(self.command_missing) & 0xFFFF,
            int(self.adapter_status) & 0xFFFFFFFF,
            int(self.map_checksum) & 0xFFFFFFFF,
        )

    @classmethod
    def unpack_payload(cls, payload: bytes) -> "DataRefMapStatus":
        if len(payload) < DATAREF_MAP_STATUS_SIZE:
            raise ValueError("DataRef-map status payload is truncated")
        return cls(*struct.unpack_from(cls.FORMAT, payload))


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
    # Fault state travels in the ISMP header, not this wire payload.  It is
    # populated by the UDP receiver so the live controller can fail closed.
    # V3 also mirrors it as uint64 so stored state records retain the full ICD
    # fault mask even when the header is truncated by a legacy relay.
    fault_flags: int = 0
    runway_id_index: int = 0
    runway_width_m: float = math.nan
    runway_length_m: float = math.nan
    touchdown_distance_m: float = math.nan
    gear_status: int = 0
    gear_left_status: int = 0
    gear_nose_status: int = 0
    gear_right_status: int = 0
    nose_wheel_angle_deg: float = math.nan
    flap_position_pct: float = math.nan
    stabilizer_position_deg: float = math.nan
    stabilizer_status: int = 0
    elevator_position_deg: float = math.nan
    aileron_left_deg: float = math.nan
    aileron_right_deg: float = math.nan
    rudder_position_deg: float = math.nan
    engine_left_thrust_norm: float = math.nan
    engine_right_thrust_norm: float = math.nan
    engine_left_status: int = 0
    engine_right_status: int = 0
    throttle_left_position_norm: float = math.nan
    throttle_right_position_norm: float = math.nan
    reverse_left_status: int = 0
    reverse_right_status: int = 0
    brake_left_feedback_pct: float = math.nan
    brake_right_feedback_pct: float = math.nan
    airbrake_position_pct: float = math.nan
    wind_gust_mps: float = math.nan
    turbulence_ratio: float = math.nan
    visibility_m: float = math.nan
    precipitation_type: int = 4
    precipitation_ratio: float = math.nan
    runway_condition_code: int = 0
    runway_friction_coeff: float = math.nan
    water_depth_mm: float = math.nan
    aquaplaning_risk: float = math.nan
    surface_temperature_c: float = math.nan
    fault_engine_asymmetry: int = 0
    fault_gear_misconfig: int = 0
    fault_stabilizer: int = 0
    fault_nose_gear_jam: int = 0
    fault_reverse: int = 0
    ils_localizer_valid: int = 0
    ils_glideslope_valid: int = 0
    valid_flags_nav: int = 0
    valid_flags_actuators: int = 0
    valid_flags_environment: int = 0
    adapter_status: int = 0

    FORMAT: ClassVar[str] = SIM_STATE_V3_FORMAT

    def pack_payload(self) -> bytes:
        return self.to_payload()

    def as_tuple(self) -> tuple[float | int, ...]:
        return (
            self.sim_time_s,
            self.flight_phase,
            self.weight_on_wheels,
            self.latitude_deg,
            self.longitude_deg,
            self.local_x_m,
            self.local_y_m,
            self.local_z_m,
            self.radio_altitude_m,
            self.baro_altitude_m,
            self.indicated_airspeed_mps,
            self.true_airspeed_mps,
            self.ground_speed_mps,
            self.vertical_speed_mps,
            self.pitch_deg,
            self.roll_deg,
            self.yaw_deg,
            self.p_deg_s,
            self.q_deg_s,
            self.r_deg_s,
            self.normal_accel_g,
            self.longitudinal_accel_mps2,
            self.lateral_accel_mps2,
            self.heading_error_deg,
            self.lateral_deviation_m,
            self.localizer_deviation_dots,
            self.glideslope_deviation_dots,
            self.distance_to_threshold_m,
            self.runway_heading_deg,
            self.wind_dir_true_deg,
            self.wind_speed_mps,
            self.crosswind_mps,
            self.headwind_mps,
            self.yoke_pitch_ratio,
            self.cockpit_yoke_pitch_ratio,
            self.elevator_trim_ratio,
            self.override_joystick,
            self.override_joystick_pitch,
            self.override_joystick_roll,
            self.override_joystick_heading,
            self.fault_flags,
            self.runway_id_index,
            self.runway_width_m,
            self.runway_length_m,
            self.touchdown_distance_m,
            self.gear_status,
            self.gear_left_status,
            self.gear_nose_status,
            self.gear_right_status,
            self.nose_wheel_angle_deg,
            self.flap_position_pct,
            self.stabilizer_position_deg,
            self.stabilizer_status,
            self.elevator_position_deg,
            self.aileron_left_deg,
            self.aileron_right_deg,
            self.rudder_position_deg,
            self.engine_left_thrust_norm,
            self.engine_right_thrust_norm,
            self.engine_left_status,
            self.engine_right_status,
            self.throttle_left_position_norm,
            self.throttle_right_position_norm,
            self.reverse_left_status,
            self.reverse_right_status,
            self.brake_left_feedback_pct,
            self.brake_right_feedback_pct,
            self.airbrake_position_pct,
            self.wind_gust_mps,
            self.turbulence_ratio,
            self.visibility_m,
            self.precipitation_type,
            self.precipitation_ratio,
            self.runway_condition_code,
            self.runway_friction_coeff,
            self.water_depth_mm,
            self.aquaplaning_risk,
            self.surface_temperature_c,
            self.fault_engine_asymmetry,
            self.fault_gear_misconfig,
            self.fault_stabilizer,
            self.fault_nose_gear_jam,
            self.fault_reverse,
            self.ils_localizer_valid,
            self.ils_glideslope_valid,
            self.valid_flags_nav,
            self.valid_flags_actuators,
            self.valid_flags_environment,
            self.adapter_status,
        )

    def to_payload(self) -> bytes:
        return struct.pack(self.FORMAT, *self.as_tuple())

    @classmethod
    def from_payload(cls, payload: bytes) -> "SimulatorState":
        if len(payload) < SIM_STATE_V1_SIZE:
            raise ValueError("simulator state payload is truncated")
        if len(payload) >= SIM_STATE_V3_SIZE:
            return cls(*struct.unpack_from(SIM_STATE_V3_FORMAT, payload))
        if len(payload) >= SIM_STATE_SIZE:
            return cls(*struct.unpack_from(SIM_STATE_FORMAT, payload))
        return cls(*struct.unpack_from(SIM_STATE_V1_FORMAT, payload))
