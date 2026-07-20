from __future__ import annotations

import argparse
import json
import sys
from copy import deepcopy
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


FAULT_CASES: list[dict[str, Any]] = [
    {
        "name": "engine_asymmetry_25",
        "stage": "smoke",
        "description": "Right engine normal, left engine commanded 25% weaker by the adapter.",
        "faults": {"enabled": ["engine_asymmetry"], "engine_asymmetry_side": "left", "engine_asymmetry_ratio": 0.25},
    },
    {
        "name": "engine_asymmetry_right_35",
        "stage": "smoke",
        "description": "Left engine normal, right engine commanded 35% weaker by the adapter.",
        "faults": {"enabled": ["engine_asymmetry"], "engine_asymmetry_side": "right", "engine_asymmetry_ratio": 0.35},
    },
    {
        "name": "control_degradation_80",
        "stage": "smoke",
        "description": "Pitch/roll command effectiveness reduced to 80%.",
        "faults": {"enabled": ["control_degradation"], "control_effectiveness": 0.8},
    },
    {
        "name": "stabilizer_bias_up_0p7",
        "stage": "smoke",
        "description": "Small stabilizer/elevator bias for longitudinal robustness check.",
        "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": 0.7},
    },
    {
        "name": "stabilizer_jam_down",
        "stage": "stress",
        "description": "Longitudinal stabilizer jam/bias toward nose-down.",
        "faults": {"enabled": ["stabilizer_jam"], "stabilizer_jam_position_deg": -1.0, "pitch_effectiveness": 0.65},
    },
    {
        "name": "gear_flap_misconfig",
        "stage": "stress",
        "description": "Gear-down command blocked and flaps limited to CONF-like partial deployment.",
        "faults": {"enabled": ["gear_misconfig", "flap_misconfig"], "gear_fault_mode": "block_down", "flap_limit_ratio": 0.5},
    },
    {
        "name": "left_engine_fail",
        "stage": "stress",
        "description": "Left engine failure via X-Plane failure DataRef; expected to need retuning or neural correction.",
        "faults": {"enabled": ["engine_fail_left"]},
    },
    {
        "name": "loc_invalid",
        "stage": "diagnostic",
        "description": "Localizer invalid from scenario start; expected to test geometry fallback behavior.",
        "faults": {"enabled": ["loc_invalid"]},
    },
    {
        "name": "gs_invalid",
        "stage": "diagnostic",
        "description": "Glideslope invalid from scenario start; geometric 3-degree path should remain available.",
        "faults": {"enabled": ["gs_invalid"]},
    },
    {
        "name": "ils_sensor_bias_noise",
        "stage": "diagnostic",
        "description": "Biased LOC/GS and noisy speed/altitude sensors.",
        "faults": {
            "enabled": ["loc_bias", "gs_bias", "sensor_bias", "sensor_noise"],
            "loc_bias_dots": 0.2,
            "gs_bias_dots": -0.25,
            "sensor_noise_std": 0.04,
            "sensor_biases": {"ias_mps": 1.5, "altitude_m": -8.0},
        },
    },
    {
        "name": "crosswind_gust",
        "stage": "smoke",
        "description": "Approach with gust disturbance recorded by the adapter fault profile.",
        "faults": {"enabled": ["wind_gust"], "gust_kt": 14.0, "gust_dir_delta_deg": 25.0},
    },
    {
        "name": "rollout_reverse_brake_low_friction",
        "stage": "stress",
        "description": "Rollout reverse unavailable with degraded/asymmetric braking and low runway friction.",
        "faults": {
            "enabled": ["reverse_fault", "brake_degradation", "brake_asymmetry", "runway_low_friction", "hydroplaning_risk"],
            "reverse_scale": 0.0,
            "brake_scale": 0.65,
            "left_brake_scale": 0.55,
            "right_brake_scale": 1.0,
            "runway_friction_coeff": 0.38,
            "water_depth_mm": 5.0,
        },
    },
    {
        "name": "command_link_timeout",
        "stage": "diagnostic",
        "description": "Command link timeout flag for transport-level safety behavior.",
        "faults": {"enabled": ["command_link_timeout"]},
    },
]


def _merge_faults(base_faults: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    result = dict(base_faults)
    result.update(override)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Create single-fault A330 UUEE 06C scenarios from a frozen baseline.")
    parser.add_argument("--baseline-scenario", default=str(ROOT / "baselines" / "a330_uuee06c_v1" / "scenario.json"))
    parser.add_argument("--out-dir", default=str(ROOT / "config" / "fault_scenarios"))
    parser.add_argument("--suite", default=str(ROOT / "config" / "fault_scenarios" / "uuee06c_a330_single_fault_suite.json"))
    args = parser.parse_args()

    baseline_path = Path(args.baseline_scenario)
    out_dir = Path(args.out_dir)
    suite_path = Path(args.suite)
    out_dir.mkdir(parents=True, exist_ok=True)

    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    suite: list[dict[str, Any]] = []
    for index, case in enumerate(FAULT_CASES, start=1):
        scenario = deepcopy(baseline)
        scenario["name"] = f"uuee06c_a330_fault_{case['name']}"
        scenario["random_seed"] = int(baseline.get("random_seed", 1)) + index * 100
        scenario["faults"] = _merge_faults(scenario.get("faults", {}), case["faults"])
        scenario_path = out_dir / f"{scenario['name']}.json"
        scenario_path.write_text(json.dumps(scenario, ensure_ascii=False, indent=2), encoding="utf-8")
        suite.append(
            {
                "name": scenario["name"],
                "stage": case["stage"],
                "description": case["description"],
                "scenario": str(scenario_path.relative_to(ROOT)),
                "expected": "collect_metrics",
            }
        )

    suite_path.write_text(json.dumps({"scenarios": suite}, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"generated={len(suite)}")
    print(f"suite={suite_path}")


if __name__ == "__main__":
    main()
