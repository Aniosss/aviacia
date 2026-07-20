"""Render the active five-group, 40-flight pilot protocol and evidence state."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ROOT = ROOT / "config" / "scenario_sets" / "tz_five_group_pilot40_v1"
DEFAULT_DATASET = ROOT / "datasets" / "tz_five_group_pilot40_v1" / "measured_outcomes.jsonl"
GROUPS = ("gear", "stabilizer", "engine", "nose_gear", "reverse")
FAULT_GROUP_ALIASES = {
    "gear_misconfig": "gear",
    "stabilizer_bias": "stabilizer",
    "stabilizer_jam": "stabilizer",
    "engine_asymmetry": "engine",
    "engine_fail_left": "engine",
    "engine_fail_right": "engine",
    "nose_gear_jam": "nose_gear",
    "reverse_left_fault": "reverse",
    "reverse_right_fault": "reverse",
}


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _groups(row: dict[str, Any]) -> tuple[str, ...]:
    values = row.get("fault_groups") or ((row.get("conditions") or {}).get("fault_groups")) or []
    if not isinstance(values, list):
        return ()
    return tuple(sorted(FAULT_GROUP_ALIASES.get(str(value), str(value)) for value in values))


def build_status(manifest: dict[str, Any], catalog: list[dict[str, Any]], outcomes: list[dict[str, Any]]) -> dict[str, Any]:
    scope = tuple(str(value) for value in ((manifest.get("scope") or {}).get("fault_groups") or []))
    if scope != GROUPS:
        raise ValueError(f"pilot manifest must declare {GROUPS}, received {scope}")
    names = {str(row.get("name") or "") for row in catalog}
    if len(names) != len(catalog) or "" in names:
        raise ValueError("catalog scenario names must be unique and non-empty")
    foreign = sorted(str(row.get("scenario_name") or "") for row in outcomes if str(row.get("scenario_name") or "") not in names)
    if foreign:
        raise ValueError(f"outcomes outside pilot catalog: {foreign}")
    foreign_groups = sorted(
        {
            group
            for row in outcomes
            for group in _groups(row)
            if group not in GROUPS
        }
    )
    if foreign_groups:
        raise ValueError(f"outcomes outside five-group fault scope: {foreign_groups}")
    catalog_groups = Counter(group for row in catalog for group in _groups(row))
    outcome_groups = Counter(group for row in outcomes for group in _groups(row))
    nominal_outcomes = sum(
        1
        for row in outcomes
        if not _groups(row)
        and str((row.get("conditions") or {}).get("fault_category") or "") == "nominal"
    )
    weather_modes = Counter(
        str(row.get("weather_mode") or ((row.get("provenance") or {}).get("weather_mode")) or "unknown")
        for row in catalog
    )
    return {
        "schema_version": 1,
        "kind": "tz_five_group_pilot40_status",
        "manifest_name": manifest.get("name"),
        "target_measured_outcomes": manifest.get("target_measured_outcomes"),
        "measured_outcome_count": len(outcomes),
        "remaining_outcomes": max(0, int(manifest.get("target_measured_outcomes") or 0) - len(outcomes)),
        "splits": manifest.get("splits"),
        "scope": manifest.get("scope"),
        "weather_envelope": manifest.get("weather_envelope"),
        "catalog_by_fault_group": {group: int(catalog_groups[group]) for group in GROUPS},
        "outcomes_by_fault_group": {group: int(outcome_groups[group]) for group in GROUPS},
        "nominal_outcome_count": nominal_outcomes,
        "catalog_by_weather_mode": dict(sorted(weather_modes.items())),
        "profile_contract": manifest.get("profile_contract"),
        "admission_contract": manifest.get("admission_contract"),
        "invariants": [
            "ILS remains guidance; ILS/LOC/GS invalidity is excluded.",
            "Only engine and stabilizer can select bounded airborne PID profiles.",
            "Gear is shield-only; nose-gear and reverse are rollout-safety outcomes.",
            "A measured outcome is not a promoted profile without three strict 1x replicas.",
        ],
    }


def render_markdown(status: dict[str, Any]) -> str:
    route = status["profile_contract"] or {}
    lines = [
        "# Five-Group Pilot40 Status",
        "",
        "This is the active 40-flight pilot protocol. Legacy 120-row and G011 artifacts are not counted here.",
        "",
        "## Progress",
        "",
        f"Measured outcomes: `{status['measured_outcome_count']}/{status['target_measured_outcomes']}`. Remaining: `{status['remaining_outcomes']}`.",
        "",
        "| Split | Planned flights |",
        "| --- | ---: |",
    ]
    for split in ("train", "validation", "test"):
        lines.append(f"| {split} | {((status['splits'] or {}).get(split) or {}).get('count', 0)} |")
    lines.extend(["", "## Conditions And Control Treatment", "", "| Group | Planned | Measured | Control treatment |", "| --- | ---: | ---: | --- |"])
    for group in ("nominal", *GROUPS):
        planned = (
            sum((entry or {}).get("count", 0) for entry in (status["splits"] or {}).values())
            - sum(status["catalog_by_fault_group"].values())
            if group == "nominal"
            else status["catalog_by_fault_group"][group]
        )
        measured = status["nominal_outcome_count"] if group == "nominal" else status["outcomes_by_fault_group"][group]
        lines.append(f"| {group} | {planned} | {measured} | {route.get(group, 'missing')} |")
    lines.extend(["", "## Weather Coverage", "", "| Mode | Planned flights |", "| --- | ---: |"])
    for mode, count in status["catalog_by_weather_mode"].items():
        lines.append(f"| {mode} | {count} |")
    envelope = status["weather_envelope"] or {}
    lines.extend(
        [
            "",
            "## Gates",
            "",
            f"Wind: steady `{envelope.get('steady_wind_kt')}` kt, crosswind <= `{envelope.get('crosswind_kt_max')}` kt, gust <= `{envelope.get('gust_kt_max')}` kt; tailwind is `{envelope.get('tailwind')}`.",
            f"PID library: `{route.get('unique_pid_profile_count')}` configs; routing manifest: `{route.get('routing_manifest')}`.",
            "Engine/stabilizer profile promotion requires three independent strict 1x replicas. Gear remains shield-only; nose-gear and reverse remain rollout-safety-only.",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario-root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--outcomes", type=Path, default=DEFAULT_DATASET)
    parser.add_argument("--out-json", type=Path, default=ROOT / "datasets" / "tz_five_group_pilot40_v1" / "status.json")
    parser.add_argument("--out-md", type=Path, default=ROOT / "docs" / "tz_five_group_pilot40_status.md")
    args = parser.parse_args()
    status = build_status(
        _read_json(args.scenario_root / "manifest.json"),
        _read_json(args.scenario_root / "all.json"),
        _read_jsonl(args.outcomes),
    )
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_md.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(status, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    args.out_md.write_text(render_markdown(status) + "\n", encoding="utf-8")
    print(json.dumps(status, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
