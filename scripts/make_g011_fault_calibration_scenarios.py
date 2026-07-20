"""Build deterministic one-fault calibration scenarios from the accepted nominal case."""

from __future__ import annotations

import argparse
import json
from copy import deepcopy
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SOURCE = ROOT / "config" / "scenario_sets" / "tz_three_group_v1" / "all.json"
DEFAULT_OUTPUT = ROOT / "config" / "scenario_sets" / "g011_fault_calibration_v1" / "suite.json"


CALIBRATION_CASES: tuple[dict[str, Any], ...] = (
    {
        "name": "gear_block_down",
        "category": "gear",
        "expected_controller_response": "abort_or_safe_degrade",
        "faults": {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"},
    },
    {
        "name": "stabilizer_bias_nose_up_mild",
        "category": "stabilizer",
        "expected_controller_response": "track_to_threshold",
        "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": 0.2},
    },
    {
        "name": "stabilizer_bias_nose_down_mild",
        "category": "stabilizer",
        "expected_controller_response": "track_to_threshold",
        "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": -0.2},
    },
    {
        "name": "engine_asymmetry_left_mild",
        "category": "engine",
        "expected_controller_response": "track_to_threshold",
        "faults": {
            "enabled": ["engine_asymmetry"],
            "engine_asymmetry_side": "left",
            "engine_asymmetry_ratio": 0.08,
        },
    },
)


def build_calibration_scenarios(source: list[dict[str, Any]]) -> list[dict[str, Any]]:
    if not source:
        raise ValueError("source scenario set is empty")
    nominal = next((item for item in source if item.get("name") == "tz_three_group_v1_train_0000"), None)
    if not isinstance(nominal, dict):
        raise ValueError("accepted nominal tz_three_group_v1_train_0000 is required")

    output: list[dict[str, Any]] = []
    base_seed = int(nominal.get("random_seed", 0))
    for index, case in enumerate(CALIBRATION_CASES, start=1):
        scenario = deepcopy(nominal)
        scenario["name"] = f"g011_calibration_{case['name']}"
        scenario["random_seed"] = base_seed + 10_000 + index
        scenario["faults"] = deepcopy(case["faults"])
        scenario["fault_category"] = case["category"]
        scenario["dataset_split"] = "calibration"
        scenario["dataset_role"] = "calibration_diagnostic"
        scenario["dataset_layer"] = "diagnostic_only"
        scenario["diagnostic_only"] = True
        scenario["expected_controller_response"] = case["expected_controller_response"]
        scenario["calibration_of"] = nominal["name"]
        scenario["calibration_scope"] = "single_fault_nominal_replay"
        output.append(scenario)
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate deterministic one-fault G011 calibration scenarios.")
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()

    source = json.loads(args.source.read_text(encoding="utf-8"))
    if not isinstance(source, list):
        raise ValueError("source scenario set must be a JSON list")
    scenarios = build_calibration_scenarios(source)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"generated={len(scenarios)}")
    print(f"output={args.output}")


if __name__ == "__main__":
    main()
