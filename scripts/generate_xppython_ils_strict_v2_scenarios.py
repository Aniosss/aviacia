from __future__ import annotations

import argparse
import hashlib
import json
import random
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
BASELINE_DIR = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710"
BASELINE_MANIFEST = BASELINE_DIR / "manifest.json"
BASELINE_SCENARIO = BASELINE_DIR / "scenario" / "live_nominal_direct_glidepath_probe.json"
BASELINE_CONFIG = BASELINE_DIR / "config" / "pid_ils_strict.json"

SPLIT_COUNTS = {"train": 100, "validation": 25, "holdout": 25}
TRAIN_VALIDATION_CATEGORIES = (
    "nominal",
    "weather_energy",
    "engine_asymmetry",
    "sensor_bias_noise",
    "sensor_delay",
    "stabilizer_bias",
    "control_degradation",
    "gear_flap_misconfig",
    "ils_bias",
    "combined_seen",
)
HOLDOUT_CATEGORIES = (
    "engine_failure_unseen",
    "ils_invalid_unseen",
    "stabilizer_jam_unseen",
    "combined_engine_stabilizer_unseen",
    "severe_sensor_weather_unseen",
    "config_control_wind_unseen",
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _base_scenario() -> dict[str, Any]:
    payload = json.loads(BASELINE_SCENARIO.read_text(encoding="utf-8"))
    if not isinstance(payload, list) or not payload or not isinstance(payload[0], dict):
        raise ValueError(f"Expected a non-empty scenario list in {BASELINE_SCENARIO}")
    return payload[0]


def _weather(rng: random.Random, severity: str) -> dict[str, float]:
    bounds = {
        "nominal": ((0.0, 4.0), (0.0, 2.0), (0.0, 0.03)),
        "moderate": ((3.0, 14.0), (1.0, 8.0), (0.02, 0.12)),
        "stress": ((10.0, 22.0), (6.0, 15.0), (0.08, 0.22)),
    }
    wind, gust, turbulence = bounds[severity]
    return {
        "wind_dir_deg": rng.uniform(0.0, 360.0),
        "wind_speed_kt": rng.uniform(*wind),
        "gust_kt": rng.uniform(*gust),
        "turbulence": rng.uniform(*turbulence),
    }


def _faults_for(category: str, rng: random.Random) -> tuple[dict[str, Any], str]:
    if category in {"nominal", "weather_energy"}:
        return {"enabled": [], "events": []}, "track_to_threshold"
    if category == "engine_asymmetry":
        return {
            "enabled": ["engine_asymmetry"],
            "engine_asymmetry_side": rng.choice(["left", "right"]),
            "engine_asymmetry_ratio": rng.uniform(0.12, 0.28),
        }, "track_to_threshold"
    if category == "sensor_bias_noise":
        return {
            "enabled": ["sensor_bias", "sensor_noise"],
            "sensor_noise_std": rng.uniform(0.015, 0.045),
            "sensor_biases": {
                "hdef_dots": rng.uniform(-0.12, 0.12),
                "vdef_dots": rng.uniform(-0.15, 0.15),
                "ias_mps": rng.uniform(-1.2, 1.2),
                "altitude_m": rng.uniform(-7.0, 7.0),
            },
        }, "track_to_threshold"
    if category == "sensor_delay":
        return {
            "enabled": ["sensor_delay"],
            "sensor_delay_s": rng.uniform(0.08, 0.30),
        }, "track_to_threshold"
    if category == "stabilizer_bias":
        return {
            "enabled": ["stabilizer_bias"],
            "stabilizer_bias_deg": rng.uniform(-0.75, 0.75),
            "pitch_effectiveness": rng.uniform(0.78, 0.95),
        }, "track_to_threshold"
    if category == "control_degradation":
        return {
            "enabled": ["control_degradation"],
            "control_effectiveness": rng.uniform(0.78, 0.93),
            "pitch_effectiveness": rng.uniform(0.75, 0.93),
            "roll_effectiveness": rng.uniform(0.75, 0.93),
        }, "track_to_threshold"
    if category == "gear_flap_misconfig":
        return {
            "enabled": ["gear_misconfig", "flap_misconfig"],
            "gear_fault_mode": "block_down",
            "flap_limit_ratio": rng.choice([0.5, 0.75]),
        }, "abort_or_safe_degrade"
    if category == "ils_bias":
        return {
            "enabled": ["loc_bias", "gs_bias"],
            "loc_bias_dots": rng.uniform(-0.18, 0.18),
            "gs_bias_dots": rng.uniform(-0.22, 0.22),
        }, "track_to_threshold"
    if category == "combined_seen":
        return {
            "enabled": ["engine_asymmetry", "wind_gust"],
            "engine_asymmetry_side": rng.choice(["left", "right"]),
            "engine_asymmetry_ratio": rng.uniform(0.10, 0.22),
            "gust_kt": rng.uniform(7.0, 12.0),
            "gust_dir_delta_deg": rng.uniform(-25.0, 25.0),
        }, "track_to_threshold"
    if category == "engine_failure_unseen":
        return {"enabled": [rng.choice(["engine_fail_left", "engine_fail_right"])], "events": []}, "abort_or_safe_degrade"
    if category == "ils_invalid_unseen":
        name = rng.choice(["loc_invalid", "gs_invalid"])
        return {"enabled": [name], f"{name}_after_s": rng.uniform(35.0, 100.0)}, "abort_or_safe_degrade"
    if category == "stabilizer_jam_unseen":
        return {
            "enabled": ["stabilizer_jam"],
            "stabilizer_jam_position_deg": rng.choice([-1.0, 1.0]),
            "pitch_effectiveness": rng.uniform(0.55, 0.72),
        }, "abort_or_safe_degrade"
    if category == "combined_engine_stabilizer_unseen":
        return {
            "enabled": ["engine_asymmetry", "stabilizer_bias"],
            "engine_asymmetry_side": rng.choice(["left", "right"]),
            "engine_asymmetry_ratio": rng.uniform(0.25, 0.38),
            "stabilizer_bias_deg": rng.uniform(-1.0, 1.0),
            "pitch_effectiveness": rng.uniform(0.68, 0.85),
        }, "abort_or_safe_degrade"
    if category == "severe_sensor_weather_unseen":
        return {
            "enabled": ["sensor_bias", "sensor_noise", "sensor_delay", "wind_gust"],
            "sensor_noise_std": rng.uniform(0.05, 0.09),
            "sensor_delay_s": rng.uniform(0.30, 0.55),
            "sensor_biases": {"hdef_dots": rng.uniform(-0.25, 0.25), "vdef_dots": rng.uniform(-0.30, 0.30)},
            "gust_kt": rng.uniform(12.0, 18.0),
            "gust_dir_delta_deg": rng.uniform(-40.0, 40.0),
        }, "abort_or_safe_degrade"
    if category == "config_control_wind_unseen":
        return {
            "enabled": ["gear_misconfig", "flap_misconfig", "control_degradation", "wind_gust"],
            "gear_fault_mode": "block_down",
            "flap_limit_ratio": 0.5,
            "control_effectiveness": rng.uniform(0.65, 0.78),
            "pitch_effectiveness": rng.uniform(0.65, 0.78),
            "roll_effectiveness": rng.uniform(0.65, 0.78),
            "gust_kt": rng.uniform(10.0, 16.0),
            "gust_dir_delta_deg": rng.uniform(-35.0, 35.0),
        }, "abort_or_safe_degrade"
    raise ValueError(f"Unknown scenario category: {category}")


def _category_for(split: str, index: int) -> str:
    categories = HOLDOUT_CATEGORIES if split == "holdout" else TRAIN_VALIDATION_CATEGORIES
    return categories[index % len(categories)]


def _scenario(split: str, index: int, seed: int, baseline: dict[str, Any]) -> dict[str, Any]:
    rng = random.Random(seed)
    category = _category_for(split, index)
    scenario = deepcopy(baseline)
    scenario["name"] = f"xppython_06r_ils_strict_v2_{split}_{index:04d}"
    scenario["random_seed"] = seed
    scenario["dataset_split"] = split
    scenario["fault_category"] = category
    scenario["dataset_role"] = "blind_holdout" if split == "holdout" else "optimization_label"
    scenario["initial_pitch_deg"] = rng.uniform(2.5, 4.5)
    scenario["initial_vertical_speed_mps"] = rng.uniform(-2.8, -1.4)
    scenario["settle_after_load_s"] = 30.0
    scenario["settle_throttle_norm"] = rng.uniform(0.20, 0.24)

    is_holdout = split == "holdout"
    is_nominal = category == "nominal"
    scenario["spawn_distance_nm"] = rng.uniform(10.8, 14.4 if not is_holdout else 15.0)
    scenario["lateral_offset_nm"] = rng.uniform(-0.65 if is_nominal else -1.2, 0.65 if is_nominal else 1.2)
    scenario["intercept_angle_deg"] = rng.uniform(-7.0 if is_nominal else -12.0, 7.0 if is_nominal else 12.0)
    scenario["altitude_error_m"] = rng.uniform(-12.0 if is_nominal else -35.0, 20.0 if is_nominal else 45.0)
    scenario["initial_speed_kt"] = rng.uniform(156.0, 162.0) if is_nominal else rng.uniform(150.0, 168.0)
    scenario["gross_weight_kg"] = rng.uniform(165000.0, 185000.0) if is_nominal else rng.uniform(158000.0, 202000.0)
    scenario["fuel_total_kg"] = rng.uniform(28000.0, 42000.0)
    scenario["cg_offset_m"] = rng.uniform(-0.15, 0.15)
    scenario["weather"] = _weather(rng, "nominal" if is_nominal else ("stress" if is_holdout else "moderate"))
    faults, expected = _faults_for(category, rng)
    scenario["faults"] = faults
    scenario["expected_controller_response"] = expected
    return scenario


def validate_scenario_set(splits: dict[str, list[dict[str, Any]]]) -> None:
    if set(splits) != set(SPLIT_COUNTS):
        raise ValueError("Scenario splits do not match the v2 contract")
    names: set[str] = set()
    holdout_only = {"engine_fail_left", "engine_fail_right", "loc_invalid", "gs_invalid", "stabilizer_jam"}
    for split, expected_count in SPLIT_COUNTS.items():
        scenarios = splits[split]
        if len(scenarios) != expected_count:
            raise ValueError(f"{split}: expected {expected_count} scenarios, got {len(scenarios)}")
        for scenario in scenarios:
            name = str(scenario.get("name") or "")
            if not name or name in names:
                raise ValueError(f"Scenario names must be unique: {name!r}")
            names.add(name)
            faults = scenario.get("faults") if isinstance(scenario.get("faults"), dict) else {}
            enabled = set(faults.get("enabled") or [])
            if split != "holdout" and enabled & holdout_only:
                raise ValueError(f"{name}: unseen fault leaked into {split}")
            approach = scenario.get("approach") if isinstance(scenario.get("approach"), dict) else {}
            if approach.get("runway") != "06R" or approach.get("nav1_freq_hz_10khz") != 10910:
                raise ValueError(f"{name}: must retain the frozen UUEE 06R ILS definition")


def generate(out_dir: Path, seed: int) -> dict[str, Any]:
    baseline = _base_scenario()
    splits: dict[str, list[dict[str, Any]]] = {}
    global_index = 0
    for split, count in SPLIT_COUNTS.items():
        scenarios = [_scenario(split, index, seed + global_index + index, baseline) for index in range(count)]
        splits[split] = scenarios
        global_index += count
    validate_scenario_set(splits)

    out_dir.mkdir(parents=True, exist_ok=True)
    for split, scenarios in splits.items():
        (out_dir / f"{split}.json").write_text(json.dumps(scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    all_scenarios = [scenario for split in ("train", "validation", "holdout") for scenario in splits[split]]
    (out_dir / "all.json").write_text(json.dumps(all_scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    manifest = {
        "name": out_dir.name,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "seed": seed,
        "target_accepted_runs": len(all_scenarios),
        "approach": deepcopy(baseline["approach"]),
        "baseline": {
            "snapshot": str(BASELINE_DIR.relative_to(ROOT)),
            "manifest": str(BASELINE_MANIFEST.relative_to(ROOT)),
            "scenario": str(BASELINE_SCENARIO.relative_to(ROOT)),
            "controller_config": str(BASELINE_CONFIG.relative_to(ROOT)),
            "sha256": {
                "baseline_manifest": _sha256(BASELINE_MANIFEST),
                "scenario": _sha256(BASELINE_SCENARIO),
                "controller_config": _sha256(BASELINE_CONFIG),
            },
        },
        "splits": {split: {"file": f"{split}.json", "count": len(items)} for split, items in splits.items()},
        "all": {"file": "all.json", "count": len(all_scenarios)},
        "training_contract": {
            "classical_pid_is_live_controller": True,
            "neural_output": "bounded_pid_correction_only",
            "holdout_is_excluded_from_optimizer_and_training": True,
            "safe_degrade_rows_are_not_positive_tuning_labels": True,
        },
        "notes": [
            "The 06R 109.10 ILS approach definition is copied from the accepted strict baseline.",
            "Train and validation contain only tunable approach conditions and seen fault families.",
            "Holdout contains unseen severe faults and combinations; expected safe degradation is a valid outcome.",
            "Runway friction, braking and reverse remain rollout-only and are excluded from this pre-threshold package.",
        ],
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate strict-baseline XPPython UUEE 06R Neural-PID v2 scenarios.")
    parser.add_argument("--out-dir", default=str(ROOT / "config" / "scenario_sets" / "xppython_06r_ils_strict_v2"))
    parser.add_argument("--seed", type=int, default=2026071002)
    args = parser.parse_args()
    manifest = generate(Path(args.out_dir), args.seed)
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
