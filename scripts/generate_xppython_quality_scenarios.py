from __future__ import annotations

import argparse
import json
import random
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable


ROOT = Path(__file__).resolve().parents[1]


APPROACH_06R = {
    "airport": "UUEE",
    "runway": "06R",
    "ils_ident": "INL",
    "nav1_freq_hz_10khz": 10910,
    "runway_heading_deg": 75.079,
    "threshold_lat_deg": 55.96715,
    "threshold_lon_deg": 37.3865417,
    "runway_elevation_ft_msl": 600.0,
    "runway_length_m": 3700.0,
    "runway_width_m": 60.0,
    "glideslope_deg": 3.0,
    "threshold_crossing_height_ft": 50.0,
}


LAYER_COUNTS = {
    "clean_baseline": 15,
    "weather_mass_speed_offset": 30,
    "single_approach_faults": 45,
    "combined_approach_faults": 15,
    "holdout_unseen": 15,
    "weather_mass_speed_offset_refined": 90,
    "weather_mass_speed_offset_stable_refill": 60,
}

SCENARIO_PREFIX = "xppython_06r_quality_v1"


def _weather(rng: random.Random, wind_kt: tuple[float, float], gust_kt: tuple[float, float], turbulence: tuple[float, float]) -> dict[str, float]:
    return {
        "wind_dir_deg": rng.uniform(0.0, 360.0),
        "wind_speed_kt": rng.uniform(*wind_kt),
        "gust_kt": rng.uniform(*gust_kt),
        "turbulence": rng.uniform(*turbulence),
    }


def _base_scenario(
    rng: random.Random,
    name: str,
    seed: int,
    layer: str,
    *,
    distance_nm: tuple[float, float],
    lateral_nm: tuple[float, float],
    intercept_deg: tuple[float, float],
    altitude_error_m: tuple[float, float],
    speed_kt: tuple[float, float],
    weight_kg: tuple[float, float],
    weather: dict[str, float],
    flaps_ratio: float = 0.75,
) -> dict[str, Any]:
    return {
        "name": name,
        "random_seed": seed,
        "dataset_layer": layer,
        "target_endpoint": "threshold",
        "spawn_distance_nm": rng.uniform(*distance_nm),
        "lateral_offset_nm": rng.uniform(*lateral_nm),
        "intercept_angle_deg": rng.uniform(*intercept_deg),
        "altitude_error_m": rng.uniform(*altitude_error_m),
        "initial_speed_kt": rng.uniform(*speed_kt),
        "gross_weight_kg": rng.uniform(*weight_kg),
        "fuel_total_kg": rng.uniform(28000.0, 42000.0),
        "cg_offset_m": rng.uniform(-0.15, 0.15),
        "gear_down": True,
        "flaps_ratio": flaps_ratio,
        "speedbrake_ratio": -0.5,
        "settle_after_load_s": 10.0,
        "settle_throttle_norm": rng.uniform(0.18, 0.24),
        "weather": weather,
        "faults": {"enabled": [], "events": []},
        "approach": dict(APPROACH_06R),
    }


def _engine_asymmetry(rng: random.Random) -> dict[str, Any]:
    return {
        "enabled": ["engine_asymmetry"],
        "engine_asymmetry_side": rng.choice(["left", "right"]),
        "engine_asymmetry_ratio": rng.uniform(0.12, 0.32),
    }


def _sensor_bias_noise(rng: random.Random) -> dict[str, Any]:
    return {
        "enabled": ["sensor_bias", "sensor_noise"],
        "sensor_noise_std": rng.uniform(0.015, 0.055),
        "sensor_biases": {
            "hdef_dots": rng.uniform(-0.15, 0.15),
            "vdef_dots": rng.uniform(-0.18, 0.18),
            "ias_mps": rng.uniform(-1.5, 1.5),
            "altitude_m": rng.uniform(-9.0, 9.0),
        },
    }


def _stabilizer_bias(rng: random.Random) -> dict[str, Any]:
    return {
        "enabled": ["stabilizer_bias"],
        "stabilizer_bias_deg": rng.uniform(-0.9, 0.9),
        "pitch_effectiveness": rng.uniform(0.72, 0.95),
    }


def _control_degradation(rng: random.Random) -> dict[str, Any]:
    return {
        "enabled": ["control_degradation"],
        "control_effectiveness": rng.uniform(0.72, 0.92),
        "pitch_effectiveness": rng.uniform(0.70, 0.95),
        "roll_effectiveness": rng.uniform(0.70, 0.95),
    }


def _flap_gear_config(rng: random.Random) -> dict[str, Any]:
    return {
        "enabled": rng.choice([["flap_misconfig"], ["gear_misconfig"], ["flap_misconfig", "gear_misconfig"]]),
        "flap_limit_ratio": rng.choice([0.5, 0.75]),
        "gear_fault_mode": "block_down",
    }


def _wind_gust(rng: random.Random) -> dict[str, Any]:
    return {
        "enabled": ["wind_gust"],
        "gust_kt": rng.uniform(8.0, 18.0),
        "gust_dir_delta_deg": rng.uniform(-35.0, 35.0),
    }


def _ils_degraded(rng: random.Random) -> dict[str, Any]:
    enabled = rng.choice([["loc_bias"], ["gs_bias"], ["loc_bias", "gs_bias"], ["loc_invalid"], ["gs_invalid"]])
    faults: dict[str, Any] = {"enabled": enabled}
    if "loc_bias" in enabled:
        faults["loc_bias_dots"] = rng.uniform(-0.25, 0.25)
    if "gs_bias" in enabled:
        faults["gs_bias_dots"] = rng.uniform(-0.30, 0.30)
    if "loc_invalid" in enabled:
        faults["loc_invalid_after_s"] = rng.uniform(35.0, 120.0)
    if "gs_invalid" in enabled:
        faults["gs_invalid_after_s"] = rng.uniform(35.0, 120.0)
    return faults


SINGLE_FAULT_SAMPLERS: list[tuple[str, Callable[[random.Random], dict[str, Any]]]] = [
    ("engine_asymmetry", _engine_asymmetry),
    ("sensor_bias_noise", _sensor_bias_noise),
    ("stabilizer_bias", _stabilizer_bias),
    ("control_degradation", _control_degradation),
    ("flap_gear_config", _flap_gear_config),
    ("wind_gust", _wind_gust),
    ("ils_degraded", _ils_degraded),
]


def _merge_faults(items: list[dict[str, Any]]) -> dict[str, Any]:
    merged: dict[str, Any] = {"enabled": [], "events": []}
    for item in items:
        enabled = item.get("enabled", [])
        merged["enabled"] = sorted(set(merged["enabled"]) | set(enabled))
        for key, value in item.items():
            if key == "enabled":
                continue
            merged[key] = value
    return merged


def _scenario_for_layer(rng: random.Random, index: int, layer: str, seed: int) -> dict[str, Any]:
    name = f"{SCENARIO_PREFIX}_{layer}_{index:04d}"
    if layer == "clean_baseline":
        scenario = _base_scenario(
            rng,
            name,
            seed,
            layer,
            distance_nm=(10.5, 13.8),
            lateral_nm=(-1.25, 1.25),
            intercept_deg=(-10.0, 10.0),
            altitude_error_m=(-15.0, 30.0),
            speed_kt=(154.0, 164.0),
            weight_kg=(168000.0, 193000.0),
            weather=_weather(rng, (0.0, 7.0), (0.0, 4.0), (0.0, 0.06)),
        )
    elif layer == "weather_mass_speed_offset":
        scenario = _base_scenario(
            rng,
            name,
            seed,
            layer,
            distance_nm=(10.0, 14.5),
            lateral_nm=(-1.65, 1.65),
            intercept_deg=(-14.0, 14.0),
            altitude_error_m=(-35.0, 45.0),
            speed_kt=(150.0, 168.0),
            weight_kg=(158000.0, 205000.0),
            weather=_weather(rng, (0.0, 18.0), (0.0, 9.0), (0.0, 0.18)),
        )
    elif layer == "weather_mass_speed_offset_refined":
        scenario = _base_scenario(
            rng,
            name,
            seed,
            layer,
            distance_nm=(12.0, 15.0),
            lateral_nm=(-0.65, 0.65),
            intercept_deg=(-7.0, 7.0),
            altitude_error_m=(-15.0, 30.0),
            speed_kt=(150.0, 162.0),
            weight_kg=(165000.0, 195000.0),
            weather=_weather(rng, (0.0, 10.0), (0.0, 4.0), (0.0, 0.08)),
        )
    elif layer == "weather_mass_speed_offset_stable_refill":
        scenario = _base_scenario(
            rng,
            name,
            seed,
            layer,
            distance_nm=(12.4, 14.8),
            lateral_nm=(-0.45, 0.45),
            intercept_deg=(-5.0, 5.0),
            altitude_error_m=(-18.0, 6.0),
            speed_kt=(150.0, 158.0),
            weight_kg=(165000.0, 185000.0),
            weather=_weather(rng, (0.0, 7.0), (0.0, 3.0), (0.0, 0.05)),
        )
    elif layer == "holdout_unseen":
        scenario = _base_scenario(
            rng,
            name,
            seed,
            layer,
            distance_nm=(9.5, 15.0),
            lateral_nm=(-1.85, 1.85),
            intercept_deg=(-16.0, 16.0),
            altitude_error_m=(-60.0, 60.0),
            speed_kt=(148.0, 170.0),
            weight_kg=(155000.0, 212000.0),
            weather=_weather(rng, (4.0, 22.0), (2.0, 12.0), (0.03, 0.25)),
        )
        _, sampler_a = rng.choice(SINGLE_FAULT_SAMPLERS)
        _, sampler_b = rng.choice(SINGLE_FAULT_SAMPLERS)
        scenario["faults"] = _merge_faults([sampler_a(rng), sampler_b(rng)])
    else:
        scenario = _base_scenario(
            rng,
            name,
            seed,
            layer,
            distance_nm=(10.0, 14.5),
            lateral_nm=(-1.55, 1.55),
            intercept_deg=(-14.0, 14.0),
            altitude_error_m=(-45.0, 45.0),
            speed_kt=(150.0, 168.0),
            weight_kg=(160000.0, 205000.0),
            weather=_weather(rng, (0.0, 16.0), (0.0, 8.0), (0.0, 0.16)),
        )
        if layer == "single_approach_faults":
            _, sampler = SINGLE_FAULT_SAMPLERS[index % len(SINGLE_FAULT_SAMPLERS)]
            scenario["faults"] = sampler(rng)
        elif layer == "combined_approach_faults":
            samplers = rng.sample(SINGLE_FAULT_SAMPLERS, 2)
            scenario["faults"] = _merge_faults([sampler(rng) for _, sampler in samplers])
        else:
            raise ValueError(f"Unknown layer: {layer}")
    return scenario


def generate(out_dir: Path, seed: int) -> dict[str, Any]:
    rng = random.Random(seed)
    out_dir.mkdir(parents=True, exist_ok=True)
    all_scenarios: list[dict[str, Any]] = []
    splits: dict[str, dict[str, Any]] = {}
    global_index = 0
    for layer, count in LAYER_COUNTS.items():
        scenarios: list[dict[str, Any]] = []
        for local_index in range(count):
            scenario_seed = seed + global_index
            scenario = _scenario_for_layer(rng, local_index, layer, scenario_seed)
            scenarios.append(scenario)
            all_scenarios.append(scenario)
            global_index += 1
        layer_path = out_dir / f"{layer}.json"
        layer_path.write_text(json.dumps(scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        splits[layer] = {"file": layer_path.name, "count": len(scenarios)}

    all_path = out_dir / "all.json"
    all_path.write_text(json.dumps(all_scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    manifest = {
        "name": out_dir.name,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "seed": seed,
        "airport": "UUEE",
        "runway": "06R",
        "target_accepted_runs": sum(LAYER_COUNTS.values()),
        "splits": splits,
        "all": {"file": all_path.name, "count": len(all_scenarios)},
        "approach": APPROACH_06R,
        "notes": [
            "Generated for XPPython UDP collection with quality gates.",
            "v1 keeps nominal scenarios in landing configuration; flap/gear misconfiguration is sampled only as a fault.",
            "Collect in small batches and reject failed quality reports from the accepted dataset.",
            "Reverse/brake/runway-friction faults are intentionally excluded from this glideslope-focused pool.",
        ],
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate XPPython 06R quality-gated dataset scenarios.")
    parser.add_argument("--out-dir", default=str(ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1"))
    parser.add_argument("--seed", type=int, default=2026063001)
    args = parser.parse_args()
    manifest = generate(Path(args.out_dir), args.seed)
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
