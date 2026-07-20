from __future__ import annotations

"""Generate the leakage-safe collection manifest for the three scoped TZ failures.

This generator deliberately does not reuse the legacy Neural-PID scenario sets:
they include LOC/GS validity and sensor-fault categories that are out of scope for
the current experiment.  The emitted scenario JSON stays compatible with the
XPPython collector; dataset provenance lives in the manifest next to it.
"""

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

from scripts.flight_envelope import MAX_CROSSWIND_KT, RUNWAY_HEADING_DEG, violations as flight_envelope_violations


BASELINE_DIR = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710"
BASELINE_MANIFEST = BASELINE_DIR / "manifest.json"
BASELINE_SCENARIO = BASELINE_DIR / "scenario" / "live_nominal_direct_glidepath_probe.json"
BASELINE_CONFIG = BASELINE_DIR / "config" / "pid_ils_strict.json"
BASELINE_RUNTIME_PROFILE = BASELINE_DIR / "plugin" / "PI_ISMPU_UDP_Bridge.runtime_compat.json"

SPLIT_COUNTS = {"train": 80, "validation": 20, "test": 20}
SCOPED_FAULTS = frozenset(
    {
        "gear_misconfig",
        "stabilizer_bias",
        "stabilizer_jam",
        "engine_asymmetry",
        "engine_fail_left",
        "engine_fail_right",
    }
)
EXCLUDED_FAULT_TOKENS = frozenset({"loc_invalid", "gs_invalid", "loc_bias", "gs_bias"})
DEFAULT_ENGINE_LOSS_RANGE = (0.10, 0.46)
# Calibrated against the accepted 8% engine-asymmetry evidence.  This is used
# only for the flight-validated capture envelope; V2 artifacts remain immutable.
CALIBRATED_ENGINE_LOSS_RANGE = (0.04, 0.20)

# Every split sees every family, but test uses disjoint seeds and severity bands.
SPLIT_CATEGORY_COUNTS = {
    "train": {
        "nominal": 16,
        "gear": 20,
        "stabilizer": 22,
        "engine": 22,
    },
    "validation": {
        "nominal": 4,
        "gear": 5,
        "stabilizer": 6,
        "engine": 5,
    },
    "test": {
        "nominal": 4,
        "gear": 5,
        "stabilizer": 6,
        "engine": 5,
    },
}

# A small, auditable experiment before the 120-run collection.  Train contains
# exactly three fault groups x three severity levels x three independent seeds.
PILOT40_SPLIT_COUNTS = {"train": 27, "validation": 6, "test": 7}
PILOT40_SPLIT_CELLS: dict[str, list[dict[str, Any]]] = {
    "train": [
        {
            "category": category,
            "severity_level": level,
            "severity": severity,
            "replica_index": replica,
            "severity_band": "train",
        }
        for category in ("gear", "stabilizer", "engine")
        for level, severity in (("low", 0.25), ("medium", 0.45), ("high", 0.65))
        for replica in range(3)
    ],
    "validation": [
        {
            "category": category,
            "severity_level": level,
            "severity": severity,
            "replica_index": replica,
            "severity_band": "validation",
        }
        for category in ("gear", "stabilizer", "engine")
        for replica, (level, severity) in enumerate((("low_mid", 0.35), ("mid_high", 0.60)))
    ],
    "test": [
        {"category": "gear", "severity_level": "unseen_low", "severity": 0.74, "replica_index": 0, "severity_band": "held_out"},
        {"category": "gear", "severity_level": "unseen_high", "severity": 0.88, "replica_index": 1, "severity_band": "held_out"},
        {"category": "stabilizer", "severity_level": "unseen_low", "severity": 0.75, "replica_index": 0, "severity_band": "held_out"},
        {"category": "stabilizer", "severity_level": "unseen_medium", "severity": 0.82, "replica_index": 1, "severity_band": "held_out"},
        {"category": "stabilizer", "severity_level": "unseen_high", "severity": 0.90, "replica_index": 2, "severity_band": "held_out"},
        {"category": "engine", "severity_level": "unseen_low", "severity": 0.76, "replica_index": 0, "severity_band": "held_out"},
        {"category": "engine", "severity_level": "unseen_high", "severity": 0.89, "replica_index": 1, "severity_band": "held_out"},
    ],
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _base_scenario() -> dict[str, Any]:
    payload = json.loads(BASELINE_SCENARIO.read_text(encoding="utf-8"))
    if not isinstance(payload, list) or not payload or not isinstance(payload[0], dict):
        raise ValueError(f"Expected a non-empty scenario list in {BASELINE_SCENARIO}")
    return payload[0]


def _severity(split: str, rng: random.Random) -> tuple[str, float]:
    """Use held-out severity bands in test without changing the fault families."""
    if split == "test":
        return "held_out", rng.uniform(0.72, 0.90)
    if split == "validation":
        return "moderate", rng.uniform(0.40, 0.70)
    return "train", rng.uniform(0.18, 0.68)


def _weather(
    rng: random.Random,
    split: str,
    nominal: bool,
    *,
    flight_validated_envelope: bool = False,
) -> dict[str, float]:
    if nominal or (flight_validated_envelope and split == "train"):
        # The nominal control is a replica of the accepted frozen baseline,
        # not another domain-randomization cell.  Otherwise a lateral/wind
        # stressor can be mislabeled as a baseline regression.
        return {
            "wind_dir_deg": 75.079,
            "wind_speed_kt": 0.0,
            "gust_kt": 0.0,
            "turbulence": 0.0,
        }
    elif flight_validated_envelope and split == "validation":
        wind = (0.0, 4.0)
        gust = (0.0, 1.5)
        turbulence = (0.0, 0.025)
    elif flight_validated_envelope and split == "test":
        # Holdout remains meaningfully varied, but it must respect exactly the
        # same live-capture weather envelope as the train/validation rows.
        mode = rng.choice(("headwind", "left_crosswind", "right_crosswind"))
        if mode == "headwind":
            direction = RUNWAY_HEADING_DEG + rng.uniform(-35.0, 35.0)
            speed = rng.uniform(8.0, 15.0)
        else:
            side = -1.0 if mode == "left_crosswind" else 1.0
            direction = RUNWAY_HEADING_DEG + side * rng.uniform(55.0, 90.0)
            speed = rng.uniform(7.0, MAX_CROSSWIND_KT)
        return {
            "wind_dir_deg": direction % 360.0,
            "wind_speed_kt": speed,
            "gust_kt": rng.uniform(1.0, 5.0),
            "turbulence": rng.uniform(0.01, 0.05),
        }
    elif split == "test":
        wind = (10.0, 20.0)
        gust = (5.0, 12.0)
        turbulence = (0.05, 0.16)
    else:
        wind = (3.0, 14.0)
        gust = (1.0, 8.0)
        turbulence = (0.01, 0.10)
    return {
        "wind_dir_deg": rng.uniform(0.0, 360.0),
        "wind_speed_kt": rng.uniform(*wind),
        "gust_kt": rng.uniform(*gust),
        "turbulence": rng.uniform(*turbulence),
    }


def _fault_profile(
    category: str,
    severity: float,
    rng: random.Random,
    *,
    force_trackable_fault: bool = False,
    engine_loss_range: tuple[float, float] = DEFAULT_ENGINE_LOSS_RANGE,
) -> tuple[dict[str, Any], list[str], str]:
    if category == "nominal":
        return {"enabled": [], "events": []}, [], "track_to_threshold"
    if category == "gear":
        return (
            {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"},
            ["gear"],
            "abort_or_safe_degrade",
        )
    if category == "stabilizer":
        direction = "nose_up" if rng.random() < 0.5 else "nose_down"
        sign = 1.0 if direction == "nose_up" else -1.0
        if not force_trackable_fault and rng.random() < 0.28:
            return (
                {
                    "enabled": ["stabilizer_jam"],
                    "stabilizer_jam_position_deg": sign * (0.25 + severity * 1.05),
                    "pitch_effectiveness": max(0.55, 1.0 - severity * 0.34),
                },
                ["stabilizer"],
                "abort_or_safe_degrade",
            )
        return (
            {
                "enabled": ["stabilizer_bias"],
                "stabilizer_bias_deg": sign * (0.20 + severity * 0.85),
                "pitch_effectiveness": max(0.72, 1.0 - severity * 0.18),
            },
            ["stabilizer"],
            "track_to_threshold",
        )
    if category == "engine":
        kind = "asymmetry" if force_trackable_fault else rng.choice(("asymmetry", "fail_left", "fail_right"))
        if kind == "asymmetry":
            return (
                {
                    "enabled": ["engine_asymmetry"],
                    "engine_asymmetry_side": rng.choice(["left", "right"]),
                    "engine_asymmetry_ratio": engine_loss_range[0] + severity * (
                        engine_loss_range[1] - engine_loss_range[0]
                    ),
                },
                ["engine"],
                "track_to_threshold",
            )
        fault_name = "engine_fail_left" if kind == "fail_left" else "engine_fail_right"
        return ({"enabled": [fault_name]}, ["engine"], "abort_or_safe_degrade")
    raise ValueError(f"Unknown category: {category}")


def _scenario(
    split: str,
    category: str,
    ordinal: int,
    seed: int,
    baseline: dict[str, Any],
    *,
    scenario_prefix: str = "tz_three_group_v1",
    severity_override: float | None = None,
    severity_band_override: str | None = None,
    severity_level: str | None = None,
    replica_index: int | None = None,
    flight_validated_envelope: bool = False,
    calibrated_engine_loss: bool = False,
) -> tuple[dict[str, Any], dict[str, Any]]:
    rng = random.Random(seed)
    severity_band, severity = _severity(split, rng)
    if severity_override is not None:
        severity = severity_override
    if severity_band_override is not None:
        severity_band = severity_band_override
    force_trackable_fault = flight_validated_envelope and split == "train" and category in {"stabilizer", "engine"}
    engine_loss_range = CALIBRATED_ENGINE_LOSS_RANGE if calibrated_engine_loss else DEFAULT_ENGINE_LOSS_RANGE
    faults, fault_groups, expected_response = _fault_profile(
        category,
        severity,
        rng,
        force_trackable_fault=force_trackable_fault,
        engine_loss_range=engine_loss_range,
    )
    nominal = category == "nominal"
    scenario = deepcopy(baseline)
    scenario["name"] = f"{scenario_prefix}_{split}_{ordinal:04d}"
    scenario["random_seed"] = seed
    scenario["dataset_split"] = split
    scenario["fault_category"] = category
    scenario["dataset_role"] = "frozen_test" if split == "test" else "optimization_label"
    scenario["expected_controller_response"] = expected_response
    scenario["supervision_role"] = (
        "pid_correction" if expected_response == "track_to_threshold" else "shield_safety_only"
    )
    if severity_level is not None:
        scenario["fault_severity_level"] = severity_level
    if replica_index is not None:
        scenario["replica_index"] = replica_index
    if nominal or (flight_validated_envelope and split == "train"):
        scenario["spawn_distance_nm"] = 11.0
        scenario["lateral_offset_nm"] = 0.65
        scenario["intercept_angle_deg"] = -9.0
        scenario["altitude_error_m"] = 0.0
        scenario["initial_speed_kt"] = 160.0
        scenario["gross_weight_kg"] = 170000.0
        scenario["fuel_total_kg"] = 34000.0
        scenario["cg_offset_m"] = 0.0
    elif flight_validated_envelope and split == "validation":
        scenario["spawn_distance_nm"] = rng.uniform(10.9, 11.1)
        scenario["lateral_offset_nm"] = rng.uniform(0.58, 0.72)
        scenario["intercept_angle_deg"] = rng.uniform(-9.7, -8.3)
        scenario["altitude_error_m"] = rng.uniform(-5.0, 5.0)
        scenario["initial_speed_kt"] = rng.uniform(158.0, 162.0)
        scenario["gross_weight_kg"] = rng.uniform(166000.0, 174000.0)
        scenario["fuel_total_kg"] = rng.uniform(32000.0, 36000.0)
        scenario["cg_offset_m"] = rng.uniform(-0.04, 0.04)
    else:
        scenario["spawn_distance_nm"] = rng.uniform(10.8, 14.2)
        scenario["lateral_offset_nm"] = rng.uniform(-1.15, 1.15)
        scenario["intercept_angle_deg"] = rng.uniform(-12.0, 12.0)
        scenario["altitude_error_m"] = rng.uniform(-32.0, 42.0)
        scenario["initial_speed_kt"] = rng.uniform(150.0, 166.0)
        scenario["gross_weight_kg"] = rng.uniform(158000.0, 200000.0)
        scenario["fuel_total_kg"] = rng.uniform(27000.0, 43000.0)
        scenario["cg_offset_m"] = rng.uniform(-0.18, 0.18)
    scenario["weather"] = _weather(
        rng,
        split,
        nominal,
        flight_validated_envelope=flight_validated_envelope,
    )
    scenario["faults"] = faults
    # A blocked gear-down command is only a real fault when the aircraft starts
    # with the gear retracted.  Otherwise the spawn has already satisfied the
    # landing configuration before the bridge can exercise the failure.
    if category == "gear":
        scenario["gear_down"] = False
    scenario["evaluation_scope"] = "approach_to_threshold"
    provenance = {
        "scenario_name": scenario["name"],
        "random_seed": seed,
        "split": split,
        "dataset_role": scenario["dataset_role"],
        "fault_category": category,
        "fault_groups": fault_groups,
        "fault_severity_band": severity_band,
        "fault_severity": round(severity, 6),
        "expected_controller_response": expected_response,
        "supervision_role": scenario["supervision_role"],
        "evaluation_scope": scenario["evaluation_scope"],
        "flight_validated_envelope": flight_validated_envelope,
        "engine_loss_range": list(engine_loss_range) if category == "engine" else None,
        "domain_randomization": {
            "spawn_distance_nm": scenario["spawn_distance_nm"],
            "lateral_offset_nm": scenario["lateral_offset_nm"],
            "intercept_angle_deg": scenario["intercept_angle_deg"],
            "altitude_error_m": scenario["altitude_error_m"],
            "initial_speed_kt": scenario["initial_speed_kt"],
            "gross_weight_kg": scenario["gross_weight_kg"],
            "fuel_total_kg": scenario["fuel_total_kg"],
            "cg_offset_m": scenario["cg_offset_m"],
            "weather": scenario["weather"],
        },
    }
    if severity_level is not None:
        provenance["fault_severity_level"] = severity_level
    if replica_index is not None:
        provenance["replica_index"] = replica_index
    return scenario, provenance


def validate_scenario_set(
    splits: dict[str, list[dict[str, Any]]],
    provenance: list[dict[str, Any]],
    split_counts: dict[str, int] = SPLIT_COUNTS,
) -> None:
    if set(splits) != set(split_counts):
        raise ValueError("Scenario splits do not match the five-group contract")
    if sum(map(len, splits.values())) != sum(split_counts.values()):
        raise ValueError("Scenario count does not match the five-group contract")
    seen_names: set[str] = set()
    seen_seeds: set[int] = set()
    split_seeds: dict[str, set[int]] = {name: set() for name in split_counts}
    for split, expected_count in split_counts.items():
        scenarios = splits[split]
        if len(scenarios) != expected_count:
            raise ValueError(f"{split}: expected {expected_count}, got {len(scenarios)}")
        for scenario in scenarios:
            name = str(scenario.get("name") or "")
            seed = scenario.get("random_seed")
            faults = scenario.get("faults") if isinstance(scenario.get("faults"), dict) else {}
            enabled = {str(item) for item in faults.get("enabled", [])}
            if not name or name in seen_names:
                raise ValueError(f"Scenario names must be unique: {name!r}")
            if not isinstance(seed, int) or seed in seen_seeds:
                raise ValueError(f"Scenario seeds must be unique: {seed!r}")
            if enabled - SCOPED_FAULTS:
                raise ValueError(f"{name}: contains an out-of-scope fault: {sorted(enabled - SCOPED_FAULTS)}")
            if "gear_misconfig" in enabled and scenario.get("gear_down") is not False:
                raise ValueError(f"{name}: gear_misconfig must spawn with gear_down=false")
            encoded = json.dumps(scenario, sort_keys=True).lower()
            if any(token in encoded for token in EXCLUDED_FAULT_TOKENS):
                raise ValueError(f"{name}: contains excluded ILS failure/bias content")
            matching_provenance = next((item for item in provenance if item.get("scenario_name") == name), None)
            if matching_provenance and matching_provenance.get("flight_validated_envelope"):
                problems = flight_envelope_violations(scenario)
                if problems:
                    raise ValueError("; ".join(problems))
            seen_names.add(name)
            seen_seeds.add(seed)
            split_seeds[split].add(seed)
    for left, left_seeds in split_seeds.items():
        for right, right_seeds in split_seeds.items():
            if left < right and left_seeds & right_seeds:
                raise ValueError(f"Seed leakage between {left} and {right}")
    if len(provenance) != len(seen_names):
        raise ValueError("Every scenario requires exactly one provenance record")
    if {str(item["scenario_name"]) for item in provenance} != seen_names:
        raise ValueError("Provenance does not match generated scenarios")


def generate_bounded_holdout_revision(source_dir: Path, out_dir: Path, seed: int) -> dict[str, Any]:
    """Create a new immutable pilot set with only its invalid v3 holdout replaced.

    The source train and validation rows remain byte-for-byte historical evidence.
    The old holdout is not modified or reused because it breached the declared
    flight-capture weather limits.
    """

    source_manifest = json.loads((source_dir / "manifest.json").read_text(encoding="utf-8"))
    if int(source_manifest.get("target_measured_labels") or 0) != 40:
        raise ValueError("bounded holdout revision requires a 40-run pilot source")
    source_splits = {
        split: json.loads((source_dir / f"{split}.json").read_text(encoding="utf-8"))
        for split in ("train", "validation", "test")
    }
    source_provenance = json.loads((source_dir / "provenance.json").read_text(encoding="utf-8"))
    source_provenance_by_name = {str(row["scenario_name"]): row for row in source_provenance}
    preserved_splits = {split: deepcopy(source_splits[split]) for split in ("train", "validation")}
    preserved_provenance = [
        deepcopy(source_provenance_by_name[str(row["name"])])
        for split in ("train", "validation")
        for row in preserved_splits[split]
    ]

    baseline = _base_scenario()
    test_rows: list[dict[str, Any]] = []
    test_provenance: list[dict[str, Any]] = []
    for ordinal, cell in enumerate(PILOT40_SPLIT_CELLS["test"]):
        scenario, record = _scenario(
            "test",
            str(cell["category"]),
            ordinal,
            seed + ordinal,
            baseline,
            scenario_prefix="tz_three_group_pilot40_v4_bounded_holdout",
            severity_override=float(cell["severity"]),
            severity_band_override=str(cell["severity_band"]),
            severity_level=str(cell["severity_level"]),
            replica_index=int(cell["replica_index"]),
            flight_validated_envelope=True,
            calibrated_engine_loss=True,
        )
        record["holdout_revision"] = "v4_bounded_weather"
        test_rows.append(scenario)
        test_provenance.append(record)

    splits = {**preserved_splits, "test": test_rows}
    provenance = preserved_provenance + test_provenance
    validate_scenario_set(splits, provenance, PILOT40_SPLIT_COUNTS)

    out_dir.mkdir(parents=True, exist_ok=True)
    for split, rows in splits.items():
        (out_dir / f"{split}.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    all_rows = [row for split in ("train", "validation", "test") for row in splits[split]]
    (out_dir / "all.json").write_text(json.dumps(all_rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "provenance.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    try:
        source_reference = str(source_dir.relative_to(ROOT))
    except ValueError:
        source_reference = str(source_dir)
    manifest = deepcopy(source_manifest)
    manifest.update(
        {
            "name": out_dir.name,
            "scenario_envelope": "flight_validated_capture_bounded_holdout",
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "generation_seed": seed,
            "splits": {split: {"file": f"{split}.json", "count": len(rows)} for split, rows in splits.items()},
            "all": {"file": "all.json", "count": len(all_rows)},
            "provenance": {"file": "provenance.json", "count": len(provenance)},
            "lineage": {
                "source_scenario_set": source_reference,
                "preserved_splits": ["train", "validation"],
                "superseded_split": "test",
                "reason": "v3 holdout rows breached declared wind/gust/crosswind/tailwind limits",
                "replacement_seed": seed,
            },
        }
    )
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def generate_non_admission_replacement_revision(
    source_dir: Path,
    out_dir: Path,
    seed: int,
    replace_names: list[str],
) -> dict[str, Any]:
    """Version a pilot cohort after strict non-admission evidence.

    The original rejection or safe-degrade receipt remains immutable evidence.
    A replacement gets a fresh seed but preserves its source row's split, fault
    family, severity cell, and supervision role.  In particular, test rows
    remain held out and therefore cannot enter candidate optimization.
    """

    if not replace_names or len(set(replace_names)) != len(replace_names):
        raise ValueError("replacement names must be a non-empty unique list")
    source_manifest = json.loads((source_dir / "manifest.json").read_text(encoding="utf-8"))
    if int(source_manifest.get("target_measured_labels") or 0) != 40:
        raise ValueError("non-admission replacement requires a 40-run pilot source")
    splits = {
        split: json.loads((source_dir / f"{split}.json").read_text(encoding="utf-8"))
        for split in ("train", "validation", "test")
    }
    provenance = json.loads((source_dir / "provenance.json").read_text(encoding="utf-8"))
    source_rows = {str(row["name"]): row for rows in splits.values() for row in rows}
    source_provenance = {str(row["scenario_name"]): row for row in provenance}
    missing = [name for name in replace_names if name not in source_rows or name not in source_provenance]
    if missing:
        raise ValueError(f"replacement scenarios missing from source: {missing}")

    replacement_rows: dict[str, dict[str, Any]] = {}
    replacement_provenance: dict[str, dict[str, Any]] = {}
    baseline = _base_scenario()
    for ordinal, source_name in enumerate(replace_names):
        source = source_rows[source_name]
        source_record = source_provenance[source_name]
        split = str(source["dataset_split"])
        category = str(source["fault_category"])
        severity = float(source_record["fault_severity"])
        replacement_seed = seed + ordinal
        scenario, record = _scenario(
            split,
            category,
            ordinal,
            replacement_seed,
            baseline,
            scenario_prefix=f"{out_dir.name}_replacement",
            severity_override=severity,
            severity_band_override=str(source_record["fault_severity_band"]),
            severity_level=str(source["fault_severity_level"]),
            replica_index=int(source["replica_index"]),
            flight_validated_envelope=True,
            calibrated_engine_loss=True,
        )
        enabled = list((source.get("faults") or {}).get("enabled") or [])
        if enabled == ["stabilizer_bias"]:
            faults, _, expected = _fault_profile("stabilizer", severity, random.Random(replacement_seed), force_trackable_fault=True)
            scenario["faults"] = faults
            scenario["expected_controller_response"] = expected
            scenario["supervision_role"] = "pid_correction"
        elif enabled == ["engine_asymmetry"]:
            faults, _, expected = _fault_profile(
                "engine",
                severity,
                random.Random(replacement_seed),
                force_trackable_fault=True,
                engine_loss_range=CALIBRATED_ENGINE_LOSS_RANGE,
            )
            scenario["faults"] = faults
            scenario["expected_controller_response"] = expected
            scenario["supervision_role"] = "pid_correction"
        elif enabled in (["engine_fail_left"], ["engine_fail_right"]):
            scenario["faults"] = {"enabled": enabled}
            scenario["expected_controller_response"] = "abort_or_safe_degrade"
            scenario["supervision_role"] = "shield_safety_only"
        elif enabled == ["gear_misconfig"]:
            scenario["faults"] = {"enabled": enabled, "gear_fault_mode": "block_down"}
            scenario["gear_down"] = False
            scenario["expected_controller_response"] = "abort_or_safe_degrade"
            scenario["supervision_role"] = "shield_safety_only"
        else:
            raise ValueError(f"unsupported replacement fault family for {source_name}: {enabled}")
        scenario["name"] = f"{out_dir.name}_{split}_replacement_{ordinal:04d}"
        record["scenario_name"] = scenario["name"]
        record["replaces_scenario_name"] = source_name
        record["replacement_seed"] = replacement_seed
        record["source_non_admission_retained"] = True
        replacement_rows[source_name] = scenario
        replacement_provenance[source_name] = record

    revised_splits: dict[str, list[dict[str, Any]]] = {}
    revised_provenance: list[dict[str, Any]] = []
    for split, rows in splits.items():
        revised_rows = []
        for row in rows:
            source_name = str(row["name"])
            revised_rows.append(replacement_rows.get(source_name, deepcopy(row)))
            revised_provenance.append(
                replacement_provenance.get(source_name, deepcopy(source_provenance[source_name]))
            )
        revised_splits[split] = revised_rows
    validate_scenario_set(revised_splits, revised_provenance, PILOT40_SPLIT_COUNTS)

    out_dir.mkdir(parents=True, exist_ok=True)
    for split, rows in revised_splits.items():
        (out_dir / f"{split}.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    all_rows = [row for split in ("train", "validation", "test") for row in revised_splits[split]]
    (out_dir / "all.json").write_text(json.dumps(all_rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "provenance.json").write_text(json.dumps(revised_provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    try:
        source_reference = str(source_dir.relative_to(ROOT))
    except ValueError:
        source_reference = str(source_dir)
    source_lineage = source_manifest.get("lineage") or {}
    prior_replacement_map = dict(source_lineage.get("non_admission_replacement_map") or {})
    current_replacement_map = {
        source_name: replacement_rows[source_name]["name"] for source_name in replace_names
    }
    combined_replacement_map = {**prior_replacement_map, **current_replacement_map}
    # A second revision must point every earlier non-admission directly at the
    # current catalog row, rather than leaving a broken vN -> vN+1 chain.
    for original_name, replacement_name in list(combined_replacement_map.items()):
        seen = {original_name}
        while replacement_name in current_replacement_map:
            if replacement_name in seen:
                raise ValueError("non-admission replacement lineage contains a cycle")
            seen.add(replacement_name)
            replacement_name = current_replacement_map[replacement_name]
        combined_replacement_map[original_name] = replacement_name
    manifest = deepcopy(source_manifest)
    manifest.update(
        {
            "name": out_dir.name,
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "generation_seed": seed,
            "splits": {split: {"file": f"{split}.json", "count": len(rows)} for split, rows in revised_splits.items()},
            "all": {"file": "all.json", "count": len(all_rows)},
            "provenance": {"file": "provenance.json", "count": len(revised_provenance)},
            "lineage": {
                "source_scenario_set": source_reference,
                "replaced_scenarios": list(source_lineage.get("replaced_scenarios") or []) + replace_names,
                "non_admission_replacement_map": combined_replacement_map,
                "replacement_count": len(combined_replacement_map),
                "reason": "strict_non_admission_evidence_retained_with_fresh_leakage_safe_replacements",
                "replacement_seed": seed,
            },
        }
    )
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def generate(
    out_dir: Path,
    seed: int,
    *,
    pilot_40: bool = False,
    flight_validated_envelope: bool = False,
    calibrated_engine_loss: bool = False,
) -> dict[str, Any]:
    if flight_validated_envelope and not pilot_40:
        raise ValueError("flight_validated_envelope is only defined for the 40-run pilot set")
    if calibrated_engine_loss and not (pilot_40 and flight_validated_envelope):
        raise ValueError("calibrated_engine_loss requires the flight-validated 40-run pilot set")
    if {name: sum(counts.values()) for name, counts in SPLIT_CATEGORY_COUNTS.items()} != SPLIT_COUNTS:
        raise ValueError("Split category counts must match SPLIT_COUNTS")
    if pilot_40 and {name: len(cells) for name, cells in PILOT40_SPLIT_CELLS.items()} != PILOT40_SPLIT_COUNTS:
        raise ValueError("Pilot split cells must match PILOT40_SPLIT_COUNTS")
    baseline = _base_scenario()
    splits: dict[str, list[dict[str, Any]]] = {}
    provenance: list[dict[str, Any]] = []
    global_index = 0
    for split in ("train", "validation", "test"):
        rows: list[dict[str, Any]] = []
        ordinal = 0
        if pilot_40:
            cells = PILOT40_SPLIT_CELLS[split]
            scenario_prefix = (
                "tz_three_group_pilot40_v3_engine_calibrated"
                if calibrated_engine_loss
                else "tz_three_group_pilot40_v2_capture"
                if flight_validated_envelope
                else "tz_three_group_pilot40_v1"
            )
            for cell in cells:
                scenario, record = _scenario(
                    split,
                    str(cell["category"]),
                    ordinal,
                    seed + global_index,
                    baseline,
                    scenario_prefix=scenario_prefix,
                    severity_override=float(cell["severity"]),
                    severity_band_override=str(cell["severity_band"]),
                    severity_level=str(cell["severity_level"]),
                    replica_index=int(cell["replica_index"]),
                    flight_validated_envelope=flight_validated_envelope,
                    calibrated_engine_loss=calibrated_engine_loss,
                )
                rows.append(scenario)
                provenance.append(record)
                ordinal += 1
                global_index += 1
        else:
            for category, count in SPLIT_CATEGORY_COUNTS[split].items():
                for _ in range(count):
                    scenario, record = _scenario(
                        split,
                        category,
                        ordinal,
                        seed + global_index,
                        baseline,
                        flight_validated_envelope=flight_validated_envelope,
                    )
                    rows.append(scenario)
                    provenance.append(record)
                    ordinal += 1
                    global_index += 1
        splits[split] = rows
    split_counts = PILOT40_SPLIT_COUNTS if pilot_40 else SPLIT_COUNTS
    validate_scenario_set(splits, provenance, split_counts)

    out_dir.mkdir(parents=True, exist_ok=True)
    for split, scenarios in splits.items():
        (out_dir / f"{split}.json").write_text(json.dumps(scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    all_scenarios = [scenario for split in ("train", "validation", "test") for scenario in splits[split]]
    (out_dir / "all.json").write_text(json.dumps(all_scenarios, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "provenance.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    manifest = {
        "name": out_dir.name,
        "dataset_tier": "pilot" if pilot_40 else "collection",
        "scenario_envelope": "flight_validated_capture" if flight_validated_envelope else "wide_domain_randomization",
        "engine_loss_range": list(CALIBRATED_ENGINE_LOSS_RANGE if calibrated_engine_loss else DEFAULT_ENGINE_LOSS_RANGE),
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "generation_seed": seed,
        "target_measured_labels": len(all_scenarios),
        "scope": {
            "fault_groups": ["gear", "stabilizer", "engine"],
            "excluded": [
                "nose-gear steering",
                "rollout thrust/reverse",
                "ILS validity failures",
                "LOC/GS bias or invalidity",
                "sensor fault labels",
            ],
            "ils_role": "guidance_only",
        },
        "approach": deepcopy(baseline["approach"]),
        "baseline": {
            "snapshot": str(BASELINE_DIR.relative_to(ROOT)),
            "manifest": str(BASELINE_MANIFEST.relative_to(ROOT)),
            "scenario": str(BASELINE_SCENARIO.relative_to(ROOT)),
            "controller_config": str(BASELINE_CONFIG.relative_to(ROOT)),
            "bridge_runtime_profile": str(BASELINE_RUNTIME_PROFILE.relative_to(ROOT)),
            "sha256": {
                "baseline_manifest": _sha256(BASELINE_MANIFEST),
                "scenario": _sha256(BASELINE_SCENARIO),
                "controller_config": _sha256(BASELINE_CONFIG),
                "bridge_runtime_profile": _sha256(BASELINE_RUNTIME_PROFILE),
            },
        },
        "runtime_contract": {
            "required_for_live_collection": True,
            "application": "transactional_only",
            "apply_restore_tool": "scripts/manage_tz_baseline_runtime.py",
            "reload_tool": "scripts/reload_xppython_scripts.py --execute",
            "normal_bridge_profile_is_not_compatible_with_frozen_controller": True,
            "xplane_reboot_allowed": False,
        },
        "splits": {split: {"file": f"{split}.json", "count": len(rows)} for split, rows in splits.items()},
        "all": {"file": "all.json", "count": len(all_scenarios)},
        "provenance": {"file": "provenance.json", "count": len(provenance)},
        "label_contract": {
            "required_after_measurement": [
                "scenario_name", "random_seed", "fault_groups", "observer_estimates",
                "best_gain_vector", "metrics", "acceptance", "controller_config_sha256",
            ],
            "measured_label_count": 0,
            "planned_scenario_count": len(all_scenarios),
            "planned_is_not_measured": True,
            "supervision_roles": {
                "pid_correction": "strict three-replica positive PID-K labels only",
                "shield_safety_only": "measured safety outcomes; excluded from positive PID-K regression",
            },
        },
        "training_contract": {
            "classical_pid_is_live_controller": True,
            "neural_output": "bounded_pid_correction_only",
            "test_is_frozen_and_excluded_from_optimizer_and_training": True,
            "safe_degrade_rows_are_not_positive_tuning_labels": True,
        },
    }
    if pilot_40:
        manifest["pilot_protocol"] = {
            "purpose": "early evidence for bounded PID correction, not final statistical proof",
            "train": "27 = 3 scoped faults x 3 severity levels x 3 independent seeds",
            "validation": "6 new-seed conditions, two per scoped fault",
            "test": "7 held-out mass/wind/spawn/fault combinations; frozen from optimization and training",
            "calibration_runs_are_excluded": True,
            "safe_degrade_rows_train_the_shield_not_pid_k": True,
        }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate the scoped three-group TZ scenario collection manifest.")
    parser.add_argument("--out-dir")
    parser.add_argument("--seed", type=int, default=2026071201)
    parser.add_argument("--pilot-40", action="store_true")
    parser.add_argument("--pilot-flight-validated-envelope", action="store_true")
    parser.add_argument("--calibrated-engine-loss", action="store_true")
    parser.add_argument("--bounded-holdout-revision-from", type=Path)
    parser.add_argument("--non-admission-replacement-from", type=Path)
    parser.add_argument(
        "--replace-name",
        action="append",
        default=[],
        help="Scenario name with immutable non-admission evidence to replace; may be repeated.",
    )
    args = parser.parse_args()
    out_dir = Path(args.out_dir) if args.out_dir else ROOT / "config" / "scenario_sets" / (
        "tz_three_group_pilot40_v1" if args.pilot_40 else "tz_three_group_v1"
    )
    if args.bounded_holdout_revision_from and args.non_admission_replacement_from:
        parser.error("choose one replacement revision mode")
    if args.bounded_holdout_revision_from:
        if not args.out_dir:
            parser.error("--out-dir is required with --bounded-holdout-revision-from")
        manifest = generate_bounded_holdout_revision(args.bounded_holdout_revision_from, out_dir, args.seed)
    elif args.non_admission_replacement_from:
        if not args.out_dir:
            parser.error("--out-dir is required with --non-admission-replacement-from")
        if not args.replace_name:
            parser.error("at least one --replace-name is required with --non-admission-replacement-from")
        manifest = generate_non_admission_replacement_revision(
            args.non_admission_replacement_from,
            out_dir,
            args.seed,
            args.replace_name,
        )
    elif args.replace_name:
        parser.error("--replace-name requires --non-admission-replacement-from")
    else:
        manifest = generate(
            out_dir,
            args.seed,
            pilot_40=args.pilot_40,
            flight_validated_envelope=args.pilot_flight_validated_envelope,
            calibrated_engine_loss=args.calibrated_engine_loss,
        )
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
