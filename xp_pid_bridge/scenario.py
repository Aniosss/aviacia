from __future__ import annotations

import json
import random
from dataclasses import asdict, dataclass
from pathlib import Path

from .contracts import FaultProfile, ScenarioConfig, WeatherConfig, json_safe


APPROACH_FAULTS = [
    "engine_asymmetry",
    "engine_fail_left",
    "engine_fail_right",
    "gear_misconfig",
    "flap_misconfig",
    "stabilizer_bias",
    "stabilizer_jam",
    "loc_invalid",
    "gs_invalid",
    "loc_bias",
    "gs_bias",
    "sensor_noise",
    "sensor_bias",
    "sensor_delay",
    "control_degradation",
    "wind_gust",
    "runway_low_friction",
    "brake_degradation",
    "brake_asymmetry",
    "reverse_fault",
    "command_link_timeout",
]

GLIDESLOPE_TUNING_FAULTS = [
    "engine_asymmetry",
    "gear_misconfig",
    "flap_misconfig",
    "stabilizer_bias",
    "sensor_noise",
    "sensor_bias",
    "sensor_delay",
    "control_degradation",
    "wind_gust",
]


@dataclass(slots=True)
class ScenarioSamplerConfig:
    count: int = 10
    seed: int = 1
    name_prefix: str = "uuee06c_a330"
    allowed_faults: tuple[str, ...] = tuple(APPROACH_FAULTS)
    include_fault_probability: float = 0.55
    max_faults_per_run: int = 2
    min_distance_nm: float = 8.0
    max_distance_nm: float = 15.0
    max_lateral_offset_nm: float = 2.0
    max_altitude_error_m: float = 120.0
    min_speed_kt: float = 135.0
    max_speed_kt: float = 170.0


def sample_scenarios(config: ScenarioSamplerConfig) -> list[ScenarioConfig]:
    rng = random.Random(config.seed)
    allowed_faults = tuple(config.allowed_faults)
    scenarios: list[ScenarioConfig] = []
    for index in range(config.count):
        fault_count = 0
        if rng.random() < config.include_fault_probability:
            fault_count = rng.randint(1, config.max_faults_per_run)
        enabled = rng.sample(allowed_faults, min(fault_count, len(allowed_faults)))
        scenario = ScenarioConfig(
            name=f"{config.name_prefix}_{index:04d}",
            random_seed=config.seed + index,
            spawn_distance_nm=rng.uniform(config.min_distance_nm, config.max_distance_nm),
            lateral_offset_nm=rng.uniform(-config.max_lateral_offset_nm, config.max_lateral_offset_nm),
            intercept_angle_deg=rng.uniform(12.0, 28.0),
            altitude_error_m=rng.uniform(-config.max_altitude_error_m, config.max_altitude_error_m),
            initial_speed_kt=rng.uniform(config.min_speed_kt, config.max_speed_kt),
            gross_weight_kg=rng.uniform(145000.0, 215000.0),
            fuel_total_kg=rng.uniform(18000.0, 55000.0),
            cg_offset_m=rng.uniform(-0.4, 0.4),
            flaps_ratio=rng.choice([0.5, 0.75, 1.0]),
            weather=WeatherConfig(
                wind_dir_deg=rng.uniform(0.0, 360.0),
                wind_speed_kt=rng.uniform(0.0, 24.0),
                gust_kt=rng.uniform(0.0, 12.0),
                turbulence=rng.uniform(0.0, 0.35),
            ),
            faults=FaultProfile(
                enabled=enabled,
                engine_asymmetry_ratio=rng.uniform(0.0, 0.45),
                engine_asymmetry_side=rng.choice(["left", "right"]),
                engine_left_scale=rng.uniform(0.45, 1.0),
                engine_right_scale=rng.uniform(0.45, 1.0),
                stabilizer_bias_deg=rng.uniform(-2.0, 2.0),
                stabilizer_jam_position_deg=rng.uniform(-1.5, 1.5),
                control_effectiveness=rng.uniform(0.55, 1.0),
                pitch_effectiveness=rng.uniform(0.55, 1.0),
                roll_effectiveness=rng.uniform(0.55, 1.0),
                sensor_noise_std=rng.uniform(0.0, 0.08),
                sensor_delay_s=rng.uniform(0.0, 0.25),
                sensor_biases={
                    "hdef_dots": rng.uniform(-0.2, 0.2),
                    "vdef_dots": rng.uniform(-0.2, 0.2),
                    "ias_mps": rng.uniform(-2.0, 2.0),
                    "altitude_m": rng.uniform(-12.0, 12.0),
                },
                flap_limit_ratio=rng.choice([0.25, 0.5, 0.75]),
                reverse_scale=rng.uniform(0.0, 0.6),
                left_brake_scale=rng.uniform(0.45, 1.0),
                right_brake_scale=rng.uniform(0.45, 1.0),
                brake_scale=rng.uniform(0.45, 1.0),
                runway_friction_coeff=rng.uniform(0.25, 0.75),
                water_depth_mm=rng.uniform(0.0, 8.0),
            ),
        )
        scenarios.append(scenario)
    return scenarios


def write_scenarios(scenarios: list[ScenarioConfig], path: str | Path) -> None:
    payload = [json_safe(asdict(scenario)) for scenario in scenarios]
    Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def load_scenarios(path: str | Path) -> list[ScenarioConfig]:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if isinstance(raw, dict):
        return [ScenarioConfig.from_dict(raw)]
    return [ScenarioConfig.from_dict(item) for item in raw]
