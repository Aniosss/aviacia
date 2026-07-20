"""Build independent multi-condition training cases for one shared stabilizer PID screen."""

from __future__ import annotations

import argparse
import json
from copy import deepcopy
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SOURCE = ROOT / "config" / "scenario_sets" / "g011_stabilizer_headwind_repair_train_v1" / "suite.json"
DEFAULT_OUTPUT = ROOT / "config" / "scenario_sets" / "g011_stabilizer_capture_damping_train_v2" / "suite.json"


TRAINING_VARIANTS: tuple[dict[str, Any], ...] = (
    {
        "name": "g011_stabilizer_capture_damping_train_calm_nose_up_mild",
        "seed": 2026071621,
        "spawn_distance_nm": 10.5,
        "lateral_offset_nm": 0.45,
        "intercept_angle_deg": -6.0,
        "spawn_altitude_bias_m": 0.0,
        "initial_speed_kt": 158.0,
        "gross_weight_kg": 164000.0,
        "fuel_total_kg": 30000.0,
        "cg_offset_m": 0.01,
        "weather": {"wind_dir_deg": 75.079, "wind_speed_kt": 0.0, "gust_kt": 0.0, "turbulence": 0.0},
        "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": 0.4125, "pitch_effectiveness": 0.955},
        "fault_severity_level": "mild",
    },
    {
        "name": "g011_stabilizer_capture_damping_train_headwind_nose_down_moderate",
        "seed": 2026071622,
        "spawn_distance_nm": 11.35,
        "lateral_offset_nm": 0.55,
        "intercept_angle_deg": -7.5,
        "spawn_altitude_bias_m": 0.0,
        "initial_speed_kt": 159.5,
        "gross_weight_kg": 169000.0,
        "fuel_total_kg": 33500.0,
        "cg_offset_m": -0.01,
        "weather": {"wind_dir_deg": 75.079, "wind_speed_kt": 12.0, "gust_kt": 3.0, "turbulence": 0.02},
        "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": -0.5825, "pitch_effectiveness": 0.919},
        "fault_severity_level": "moderate",
    },
    {
        "name": "g011_stabilizer_capture_damping_train_left_crosswind_nose_up_severe",
        "seed": 2026071623,
        "spawn_distance_nm": 12.0,
        "lateral_offset_nm": -0.55,
        "intercept_angle_deg": 8.0,
        "spawn_altitude_bias_m": 40.0,
        "initial_speed_kt": 162.0,
        "gross_weight_kg": 176000.0,
        "fuel_total_kg": 38000.0,
        "cg_offset_m": -0.02,
        "weather": {"wind_dir_deg": 345.079, "wind_speed_kt": 10.0, "gust_kt": 4.0, "turbulence": 0.02},
        "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": 0.7525, "pitch_effectiveness": 0.883},
        "fault_severity_level": "severe",
    },
)


def build_training_suite(source: list[dict[str, Any]]) -> list[dict[str, Any]]:
    if len(source) != 1 or not isinstance(source[0], dict):
        raise ValueError("source must contain exactly one stabilizer training template")
    template = source[0]
    enabled = (template.get("faults") or {}).get("enabled")
    if enabled != ["stabilizer_bias"]:
        raise ValueError("source template must be a single stabilizer_bias scenario")

    output: list[dict[str, Any]] = []
    for variant in TRAINING_VARIANTS:
        scenario = deepcopy(template)
        scenario.update(
            {
                "name": variant["name"],
                "random_seed": variant["seed"],
                "spawn_distance_nm": variant["spawn_distance_nm"],
                "lateral_offset_nm": variant["lateral_offset_nm"],
                "intercept_angle_deg": variant["intercept_angle_deg"],
                "spawn_altitude_bias_m": variant["spawn_altitude_bias_m"],
                "initial_speed_kt": variant["initial_speed_kt"],
                "gross_weight_kg": variant["gross_weight_kg"],
                "fuel_total_kg": variant["fuel_total_kg"],
                "cg_offset_m": variant["cg_offset_m"],
                "weather": deepcopy(variant["weather"]),
                "faults": deepcopy(variant["faults"]),
                "fault_category": "stabilizer_bias",
                "fault_severity_level": variant["fault_severity_level"],
                "dataset_split": "train",
                "dataset_role": "shared_profile_training_screen",
                "dataset_layer": "diagnostic_only",
                "diagnostic_only": True,
                "supervision_role": "pid_correction",
                "expected_controller_response": "track_to_threshold",
                "training_suite": "g011_stabilizer_capture_damping_train_v2",
            }
        )
        output.append(scenario)
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    source = json.loads(args.source.read_text(encoding="utf-8"))
    if not isinstance(source, list):
        raise ValueError("source must be a JSON list")
    suite = build_training_suite(source)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(suite, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"generated={len(suite)}")
    print(f"output={args.output}")


if __name__ == "__main__":
    main()
