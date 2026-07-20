"""Generate the immutable five-group, 40-flight pilot protocol for UUEE 06R."""

from __future__ import annotations

import argparse
import hashlib
import json
import random
import sys
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.flight_envelope import RUNWAY_HEADING_DEG, violations as flight_envelope_violations


BASELINE_DIR = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710"
BASELINE_MANIFEST = BASELINE_DIR / "manifest.json"
BASELINE_SCENARIO = BASELINE_DIR / "scenario" / "live_nominal_direct_glidepath_probe.json"
BASELINE_CONFIG = BASELINE_DIR / "config" / "pid_ils_strict.json"
BASELINE_RUNTIME_PROFILE = BASELINE_DIR / "plugin" / "PI_ISMPU_UDP_Bridge.runtime_compat.json"

SPLIT_COUNTS = {"train": 27, "validation": 6, "test": 7}
FAULT_GROUPS = ("gear", "stabilizer", "engine", "nose_gear", "reverse")
WEATHER_MODES = ("calm", "headwind", "headwind_gust", "crosswind_left", "crosswind_right")


def _cells(category: str, entries: list[tuple[str, str]]) -> list[dict[str, str]]:
    return [{"category": category, "severity": severity, "weather": weather} for severity, weather in entries]


PILOT_CELLS = {
    "train": [
        *_cells("nominal", [("baseline", mode) for mode in WEATHER_MODES]),
        *_cells(
            "engine",
            [
                ("mild", "calm"),
                ("mild", "headwind"),
                ("mild", "crosswind_left"),
                ("severe", "headwind_gust"),
                ("severe", "crosswind_right"),
                ("severe", "calm"),
            ],
        ),
        *_cells(
            "stabilizer",
            [
                ("mild", "calm"),
                ("mild", "headwind"),
                ("mild", "crosswind_right"),
                ("severe", "headwind_gust"),
                ("severe", "crosswind_left"),
                ("severe", "calm"),
            ],
        ),
        *_cells("gear", [("low", "calm"), ("medium", "headwind"), ("high", "crosswind_left"), ("high", "crosswind_right")]),
        *_cells("nose_gear", [("low", "calm"), ("medium", "headwind_gust"), ("high", "crosswind_right")]),
        *_cells("reverse", [("low", "calm"), ("medium", "headwind"), ("high", "crosswind_left")]),
    ],
    "validation": [
        *_cells("nominal", [("baseline", "crosswind_left")]),
        *_cells("engine", [("mild", "crosswind_right"), ("severe", "headwind_gust")]),
        *_cells("stabilizer", [("mild", "crosswind_left"), ("severe", "headwind")]),
        *_cells("gear", [("medium", "crosswind_right")]),
    ],
    "test": [
        *_cells("engine", [("unseen_mild", "headwind"), ("unseen_severe", "crosswind_left")]),
        *_cells("stabilizer", [("unseen_mild", "crosswind_right"), ("unseen_severe", "headwind_gust")]),
        *_cells("gear", [("unseen_high", "headwind")]),
        *_cells("nose_gear", [("unseen_high", "crosswind_left")]),
        *_cells("reverse", [("unseen_high", "crosswind_right")]),
    ],
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _base_scenario() -> dict[str, Any]:
    payload = json.loads(BASELINE_SCENARIO.read_text(encoding="utf-8"))
    if not isinstance(payload, list) or not payload or not isinstance(payload[0], dict):
        raise ValueError(f"invalid baseline scenario: {BASELINE_SCENARIO}")
    return payload[0]


def _weather(mode: str) -> dict[str, float]:
    if mode == "calm":
        return {"wind_dir_deg": RUNWAY_HEADING_DEG, "wind_speed_kt": 0.0, "gust_kt": 0.0, "turbulence": 0.0}
    if mode == "headwind":
        return {"wind_dir_deg": RUNWAY_HEADING_DEG, "wind_speed_kt": 12.0, "gust_kt": 0.0, "turbulence": 0.02}
    if mode == "headwind_gust":
        return {"wind_dir_deg": RUNWAY_HEADING_DEG, "wind_speed_kt": 12.0, "gust_kt": 4.0, "turbulence": 0.04}
    if mode == "crosswind_left":
        return {"wind_dir_deg": (RUNWAY_HEADING_DEG - 90.0) % 360.0, "wind_speed_kt": 10.0, "gust_kt": 3.0, "turbulence": 0.04}
    if mode == "crosswind_right":
        return {"wind_dir_deg": (RUNWAY_HEADING_DEG + 90.0) % 360.0, "wind_speed_kt": 10.0, "gust_kt": 3.0, "turbulence": 0.04}
    raise ValueError(f"unsupported weather mode: {mode}")


def _severity_value(name: str) -> float:
    return {
        "baseline": 0.0,
        "low": 0.25,
        "mild": 0.35,
        "medium": 0.50,
        "high": 0.70,
        "severe": 0.70,
        "unseen_mild": 0.45,
        "unseen_severe": 0.82,
        "unseen_high": 0.86,
    }[name]


def _profile_severity_band(category: str, severity: str) -> str:
    """Map every scenario to a compact, predeclared controller profile band."""
    if category == "nominal":
        return "baseline"
    if category == "engine":
        return "mild" if severity in {"mild", "unseen_mild"} else "severe"
    if category == "stabilizer":
        return "all"
    if category == "gear":
        return "shield"
    if category in {"nose_gear", "reverse"}:
        return "rollout_safety"
    raise ValueError(f"unsupported profile category: {category}")


def _fault(category: str, severity: str, ordinal: int) -> tuple[dict[str, Any], str, str, list[str]]:
    value = _severity_value(severity)
    if category == "nominal":
        return {"enabled": [], "events": []}, "track_to_threshold", "pid_correction", []
    if category == "gear":
        return {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"}, "abort_or_safe_degrade", "shield_safety_only", ["gear"]
    if category == "stabilizer":
        sign = 1.0 if ordinal % 2 == 0 else -1.0
        return (
            {
                "enabled": ["stabilizer_bias"],
                "stabilizer_bias_deg": sign * (0.20 + 0.70 * value),
                "pitch_effectiveness": max(0.78, 1.0 - 0.14 * value),
            },
            "track_to_threshold",
            "pid_correction",
            ["stabilizer"],
        )
    if category == "engine":
        return (
            {
                "enabled": ["engine_asymmetry"],
                "engine_asymmetry_side": "left" if ordinal % 2 == 0 else "right",
                "engine_asymmetry_ratio": 0.04 + 0.16 * value,
            },
            "track_to_threshold",
            "pid_correction",
            ["engine"],
        )
    if category == "nose_gear":
        return (
            {
                "enabled": ["nose_gear_jam"],
                "nose_gear_steering_limit_deg": max(0.0, 10.0 - 9.0 * value),
            },
            "rollout_safety_measurement",
            "rollout_safety_only",
            ["nose_gear"],
        )
    if category == "reverse":
        return (
            {
                "enabled": ["reverse_left_fault" if ordinal % 2 == 0 else "reverse_right_fault"],
                "reverse_scale": max(0.10, 1.0 - value),
            },
            "rollout_safety_measurement",
            "rollout_safety_only",
            ["reverse"],
        )
    raise ValueError(f"unsupported category: {category}")


def _conditioned_aircraft(scenario: dict[str, Any], rng: random.Random) -> None:
    scenario["spawn_distance_nm"] = rng.uniform(10.8, 11.3)
    scenario["lateral_offset_nm"] = rng.uniform(0.55, 0.75)
    scenario["intercept_angle_deg"] = rng.uniform(-10.0, -8.0)
    scenario["altitude_error_m"] = rng.uniform(-5.0, 5.0)
    scenario["initial_speed_kt"] = rng.uniform(158.0, 162.0)
    scenario["gross_weight_kg"] = rng.uniform(166000.0, 174000.0)
    scenario["fuel_total_kg"] = rng.uniform(32000.0, 36000.0)
    scenario["cg_offset_m"] = rng.uniform(-0.04, 0.04)


def _scenario(split: str, ordinal: int, seed: int, cell: dict[str, str], baseline: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any]]:
    rng = random.Random(seed)
    category = cell["category"]
    scenario = deepcopy(baseline)
    faults, expected, role, groups = _fault(category, cell["severity"], ordinal)
    scenario.update(
        {
            "name": f"tz_five_group_pilot40_v1_{split}_{ordinal:04d}",
            "random_seed": seed,
            "dataset_split": split,
            "dataset_role": "frozen_test" if split == "test" else "pilot_validation",
            "fault_category": category,
            "fault_groups": groups,
            "fault_severity_level": cell["severity"],
            "fault_severity": _severity_value(cell["severity"]),
            "profile_severity_band": _profile_severity_band(category, cell["severity"]),
            "weather_mode": cell["weather"],
            "expected_controller_response": expected,
            "supervision_role": role,
            "evaluation_scope": "rollout" if category in {"nose_gear", "reverse"} else "approach_to_threshold",
            "faults": faults,
            "weather": _weather(cell["weather"]),
        }
    )
    _conditioned_aircraft(scenario, rng)
    if category == "gear":
        scenario["gear_down"] = False
    provenance = {
        "scenario_name": scenario["name"],
        "random_seed": seed,
        "split": split,
        "fault_groups": groups,
        "fault_category": category,
        "fault_severity_level": cell["severity"],
        "fault_severity": _severity_value(cell["severity"]),
        "profile_severity_band": scenario["profile_severity_band"],
        "weather_mode": cell["weather"],
        "evaluation_scope": scenario["evaluation_scope"],
        "supervision_role": role,
        "expected_controller_response": expected,
        "domain_randomization": {
            key: scenario[key]
            for key in (
                "spawn_distance_nm",
                "lateral_offset_nm",
                "intercept_angle_deg",
                "altitude_error_m",
                "initial_speed_kt",
                "gross_weight_kg",
                "fuel_total_kg",
                "cg_offset_m",
                "weather",
            )
        },
    }
    return scenario, provenance


def validate(splits: dict[str, list[dict[str, Any]]], provenance: list[dict[str, Any]]) -> None:
    if set(splits) != set(SPLIT_COUNTS):
        raise ValueError("pilot splits do not match the 27/6/7 contract")
    names: set[str] = set()
    seeds: set[int] = set()
    for split, count in SPLIT_COUNTS.items():
        rows = splits[split]
        if len(rows) != count:
            raise ValueError(f"{split}: expected {count}, got {len(rows)}")
        for row in rows:
            if row["name"] in names or row["random_seed"] in seeds:
                raise ValueError("scenario names and seeds must be unique")
            names.add(row["name"])
            seeds.add(row["random_seed"])
            enabled = set((row.get("faults") or {}).get("enabled") or [])
            if any(token in {"loc_invalid", "gs_invalid", "loc_bias", "gs_bias"} for token in enabled):
                raise ValueError(f"{row['name']}: ILS failure is out of scope")
            if row["fault_category"] == "gear" and row.get("gear_down") is not False:
                raise ValueError(f"{row['name']}: gear fault must start gear-up")
            expected_band = _profile_severity_band(row["fault_category"], row["fault_severity_level"])
            if row.get("profile_severity_band") != expected_band:
                raise ValueError(f"{row['name']}: profile band does not match fault class")
            problems = flight_envelope_violations(row)
            if problems:
                raise ValueError("; ".join(problems))
    if {row["scenario_name"] for row in provenance} != names:
        raise ValueError("provenance does not match scenario names")
    all_rows = [row for split in ("train", "validation", "test") for row in splits[split]]
    groups = {group for row in all_rows for group in row["fault_groups"]}
    if groups != set(FAULT_GROUPS):
        raise ValueError(f"missing pilot fault group: {sorted(set(FAULT_GROUPS) - groups)}")


def generate(out_dir: Path, seed: int = 2026071601) -> dict[str, Any]:
    if {split: len(cells) for split, cells in PILOT_CELLS.items()} != SPLIT_COUNTS:
        raise ValueError("pilot cells do not match split counts")
    baseline = _base_scenario()
    splits: dict[str, list[dict[str, Any]]] = {}
    provenance: list[dict[str, Any]] = []
    index = 0
    for split in ("train", "validation", "test"):
        rows: list[dict[str, Any]] = []
        for ordinal, cell in enumerate(PILOT_CELLS[split]):
            row, record = _scenario(split, ordinal, seed + index, cell, baseline)
            rows.append(row)
            provenance.append(record)
            index += 1
        splits[split] = rows
    validate(splits, provenance)

    all_rows = [row for split in ("train", "validation", "test") for row in splits[split]]
    manifest = {
        "name": out_dir.name,
        "dataset_tier": "pilot_validation",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "generation_seed": seed,
        "target_measured_outcomes": 40,
        "scope": {
            "fault_groups": list(FAULT_GROUPS),
            "excluded": ["ILS validity failures", "LOC/GS bias or invalidity", "sensor fault labels"],
            "ils_role": "guidance_only",
        },
        "weather_envelope": {
            "steady_wind_kt": [0, 15],
            "crosswind_kt_max": 12,
            "gust_kt_max": 5,
            "allowed_directions": ["headwind", "left_crosswind", "right_crosswind"],
            "tailwind": "excluded",
        },
        "baseline": {
            "snapshot": str(BASELINE_DIR.relative_to(ROOT)),
            "controller_config": str(BASELINE_CONFIG.relative_to(ROOT)),
            "bridge_runtime_profile": str(BASELINE_RUNTIME_PROFILE.relative_to(ROOT)),
            "sha256": {
                "manifest": _sha256(BASELINE_MANIFEST),
                "scenario": _sha256(BASELINE_SCENARIO),
                "controller_config": _sha256(BASELINE_CONFIG),
                "bridge_runtime_profile": _sha256(BASELINE_RUNTIME_PROFILE),
            },
        },
        "runtime_contract": {
            "required_for_live_collection": True,
            "runtime_profile_application_requires_explicit_reload_authorization": True,
            "xplane_reboot_allowed": False,
        },
        "splits": {split: {"file": f"{split}.json", "count": len(rows)} for split, rows in splits.items()},
        "all": {"file": "all.json", "count": len(all_rows)},
        "provenance": {"file": "provenance.json", "count": len(provenance)},
        "profile_contract": {
            "routing_manifest": "config/pid_profiles/tz_five_group_pilot40_v1/profile_routing.json",
            "candidate_library": "config/pid_profiles/tz_five_group_pilot40_v1/candidate_library.json",
            "unique_pid_profile_count": 4,
            "nominal": "baseline_frozen_identity",
            "engine": "one bounded engine profile or mild/severe pair after staged selection",
            "stabilizer": "one bounded stabilizer profile after staged selection",
            "gear": "shield_only_before_touchdown",
            "nose_gear": "rollout_safety_only",
            "reverse": "rollout_safety_only",
        },
        "admission_contract": {
            "classical_pid_is_live_controller": True,
            "positive_pid_labels_only_for": ["nominal", "engine", "stabilizer"],
            "final_profile_promotion": "three independent strict 1x replicas",
            "test_is_frozen_from_optimizer_and_training": True,
            "planned_is_not_measured": True,
        },
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    for split, rows in splits.items():
        (out_dir / f"{split}.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "all.json").write_text(json.dumps(all_rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "provenance.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=ROOT / "config" / "scenario_sets" / "tz_five_group_pilot40_v1")
    parser.add_argument("--seed", type=int, default=2026071601)
    args = parser.parse_args()
    print(json.dumps(generate(args.out_dir, args.seed), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
