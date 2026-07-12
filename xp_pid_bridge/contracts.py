from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from .approach import ApproachProfile, VappEstimator
from .faults import FAULT_BITS


@dataclass(slots=True)
class WeatherConfig:
    wind_dir_deg: float = 0.0
    wind_speed_kt: float = 0.0
    gust_kt: float = 0.0
    turbulence: float = 0.0


@dataclass(slots=True)
class FaultProfile:
    enabled: list[str] = field(default_factory=list)
    events: list[dict[str, Any]] = field(default_factory=list)
    engine_asymmetry_ratio: float = 0.0
    engine_asymmetry_side: str = "left"
    engine_left_scale: float = 1.0
    engine_right_scale: float = 1.0
    stabilizer_bias_deg: float = 0.0
    stabilizer_jam_position_deg: float = 0.0
    control_effectiveness: float = 1.0
    pitch_effectiveness: float = 1.0
    roll_effectiveness: float = 1.0
    sensor_noise_std: float = 0.0
    sensor_delay_s: float = 0.0
    sensor_biases: dict[str, float] = field(default_factory=dict)
    flap_limit_ratio: float = 0.5
    gear_fault_mode: str = "block_down"
    reverse_scale: float = 0.0
    left_brake_scale: float = 1.0
    right_brake_scale: float = 1.0
    brake_scale: float = 1.0
    runway_friction_coeff: float | None = None
    water_depth_mm: float | None = None
    loc_invalid_after_s: float | None = None
    gs_invalid_after_s: float | None = None

    def flags(self) -> int:
        flags = 0
        for name in self.enabled:
            flags |= FAULT_BITS.get(name, 0)
        for event in self.events:
            if isinstance(event, dict):
                flags |= FAULT_BITS.get(str(event.get("type") or event.get("id") or event.get("name") or ""), 0)
        return flags


@dataclass(slots=True)
class ScenarioConfig:
    name: str = "uuee06c_a330_xpcx_baseline"
    random_seed: int = 1
    aircraft_path: str | None = None
    target_endpoint: str = "threshold"
    spawn_lat_deg: float | None = None
    spawn_lon_deg: float | None = None
    spawn_alt_m: float | None = None
    spawn_heading_deg: float | None = None
    spawn_distance_nm: float = 12.0
    lateral_offset_nm: float = 1.5
    intercept_angle_deg: float = 20.0
    altitude_error_m: float = 0.0
    initial_speed_kt: float = 150.0
    gross_weight_kg: float = 180000.0
    fuel_total_kg: float = 35000.0
    cg_offset_m: float = 0.0
    gear_down: bool = True
    flaps_ratio: float = 0.75
    speedbrake_ratio: float = 0.0
    settle_after_load_s: float = 10.0
    settle_throttle_norm: float = 0.28
    require_engines_ready_before_load: bool = False
    weather: WeatherConfig = field(default_factory=WeatherConfig)
    faults: FaultProfile = field(default_factory=FaultProfile)
    approach: ApproachProfile = field(default_factory=ApproachProfile)
    vapp: VappEstimator = field(default_factory=VappEstimator)

    @classmethod
    def from_json(cls, path: str | Path) -> "ScenarioConfig":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "ScenarioConfig":
        data = dict(raw)
        if "weather" in data and isinstance(data["weather"], dict):
            data["weather"] = WeatherConfig(**data["weather"])
        if "faults" in data and isinstance(data["faults"], dict):
            data["faults"] = FaultProfile(**data["faults"])
        if "approach" in data and isinstance(data["approach"], dict):
            data["approach"] = ApproachProfile(**data["approach"])
        if "vapp" in data and isinstance(data["vapp"], dict):
            data["vapp"] = VappEstimator(**data["vapp"])
        return cls(**data)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(slots=True)
class ApproachState:
    sim_time_s: float
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    radio_altitude_m: float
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
    localizer_deviation_dots: float
    glideslope_deviation_dots: float
    distance_to_threshold_m: float
    lateral_deviation_m: float
    reference_altitude_m: float
    vertical_error_m: float
    runway_heading_deg: float
    heading_error_deg: float
    gross_weight_kg: float
    fuel_total_kg: float
    flap_ratio: float
    flap_config: int
    gear_down: bool
    throttle_norm: float
    speedbrake_ratio: float
    stall_warning: bool
    overspeed_warning: bool
    vapp_mps: float
    vapp_kt: float
    fault_flags: int = 0
    valid_flags: int = 0xFFFFFFFF
    raw: dict[str, Any] = field(default_factory=dict)

    def finite_or_nan(self, name: str) -> float:
        value = getattr(self, name)
        return value if isinstance(value, float) and math.isfinite(value) else math.nan


@dataclass(slots=True)
class ApproachCommand:
    pitch_cmd_deg: float = 0.0
    roll_cmd_deg: float = 0.0
    throttle_norm: float = 0.0
    speedbrake_ratio: float = 0.0
    gear_cmd: int = 1
    flaps_cmd: float = 1.0
    autothrottle_override: bool = True
    command_age_ms: float = 0.0
    valid: bool = True
    mode: str = "approach"

    def saturated(self) -> bool:
        return (
            abs(self.pitch_cmd_deg) >= 11.0
            or abs(self.roll_cmd_deg) >= 25.0
            or self.throttle_norm <= 0.001
            or self.throttle_norm >= 0.999
            or self.speedbrake_ratio >= 0.64
        )


@dataclass(slots=True)
class ReferenceState:
    phase: str
    target_heading_deg: float
    reference_altitude_m: float
    vertical_error_m: float
    lateral_error_m: float
    vapp_mps: float
    stabilized: bool
    abort_reason: str | None = None


def json_safe(value: Any) -> Any:
    if isinstance(value, float):
        if math.isnan(value) or math.isinf(value):
            return None
        return value
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    return value
