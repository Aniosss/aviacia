from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
from typing import Any


def _load_scenarios(path: Path) -> list[dict[str, Any]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(payload, dict):
        return [payload]
    if isinstance(payload, list) and all(isinstance(item, dict) for item in payload):
        return payload
    raise ValueError("scenario file must contain an object or an array of objects")


def make_fault_off_counterfactual(source: dict[str, Any]) -> dict[str, Any]:
    """Return a diagnostic clone whose only changed variable is fault injection."""
    scenario = copy.deepcopy(source)
    source_name = str(scenario.get("name", "scenario"))
    scenario["name"] = f"{source_name}_fault_off_counterfactual"
    scenario["faults"] = {"enabled": [], "events": []}
    scenario["fault_category"] = "nominal_counterfactual"
    scenario["dataset_role"] = "diagnostic_only"
    scenario["expected_controller_response"] = "track_to_threshold"
    scenario["counterfactual_of"] = {
        "name": source_name,
        "random_seed": source.get("random_seed"),
        "faults": copy.deepcopy(source.get("faults", {})),
        "changed_fields": [
            "name",
            "faults",
            "fault_category",
            "dataset_role",
            "expected_controller_response",
            "counterfactual_of",
        ],
    }
    return scenario


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Create a fault-off counterfactual while preserving all scenario conditions."
    )
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--name", required=True, help="Exact scenario name to clone")
    args = parser.parse_args()

    matches = [scenario for scenario in _load_scenarios(args.source) if scenario.get("name") == args.name]
    if len(matches) != 1:
        raise SystemExit(f"expected exactly one scenario named {args.name!r}, found {len(matches)}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(make_fault_off_counterfactual(matches[0]), ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
