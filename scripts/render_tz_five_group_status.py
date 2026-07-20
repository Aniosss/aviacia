"""Render the current five-group TZ scope without mixing legacy evidence sets."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "config" / "scenario_sets" / "tz_five_group_v1" / "manifest.json"
DEFAULT_CATALOG = ROOT / "config" / "scenario_sets" / "tz_five_group_v1" / "all.json"
DEFAULT_LABELS = ROOT / "datasets" / "g006_tz_five_group_v1" / "measured_labels.jsonl"
DEFAULT_LEGACY_SUMMARY = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "summary.json"
DEFAULT_PROFILE_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "coverage_profile_manifest.current.json"
GROUPS = ("gear", "stabilizer", "engine", "nose_gear", "reverse")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _fault_groups(row: dict[str, Any]) -> tuple[str, ...]:
    groups = row.get("fault_groups")
    if isinstance(groups, list):
        return tuple(str(value) for value in groups)
    enabled = (
        ((row.get("conditions") or {}).get("faults") or {}).get("enabled")
        or ((row.get("faults") or {}).get("enabled"))
        or []
    )
    result: set[str] = set()
    for fault in enabled:
        name = str(fault)
        if name.startswith("gear_"):
            result.add("gear")
        elif name.startswith("stabilizer_"):
            result.add("stabilizer")
        elif name.startswith("engine_"):
            result.add("engine")
        elif name.startswith("nose_gear_"):
            result.add("nose_gear")
        elif name.startswith("reverse_"):
            result.add("reverse")
    return tuple(sorted(result))


def build_status(
    manifest: dict[str, Any],
    catalog: list[dict[str, Any]],
    labels: list[dict[str, Any]],
    legacy_summary: dict[str, Any],
    profile_manifest: dict[str, Any],
) -> dict[str, Any]:
    declared = tuple(str(item) for item in ((manifest.get("scope") or {}).get("fault_groups") or []))
    if declared != GROUPS:
        raise ValueError(f"five-group manifest must declare {GROUPS}, received {declared}")
    catalog_counts = Counter(group for row in catalog for group in _fault_groups(row))
    label_counts = Counter(group for row in labels for group in _fault_groups(row))
    profile_rows = [
        {
            "profile": str(row.get("name")),
            "config": str(row.get("config")),
            "status": str(row.get("library_status")),
        }
        for row in profile_manifest.get("profiles", [])
    ]
    return {
        "schema_version": 1,
        "kind": "tz_five_group_status",
        "scope": {"fault_groups": list(declared), "ils_role": (manifest.get("scope") or {}).get("ils_role")},
        "catalog": {
            "name": manifest.get("name"),
            "planned_rows": len(catalog),
            "by_fault_group": {group: int(catalog_counts[group]) for group in GROUPS},
            "nominal_rows": sum(1 for row in catalog if not _fault_groups(row)),
            "compound_rows": sum(1 for row in catalog if len(_fault_groups(row)) > 1),
        },
        "five_group_measured_labels": {
            "count": len(labels),
            "nominal_count": sum(1 for row in labels if not _fault_groups(row)),
            "by_fault_group": {group: int(label_counts[group]) for group in GROUPS},
        },
        "frozen_airborne_profile_library": profile_rows,
        "safety_routing": {
            "gear": "shield_only_before_touchdown",
            "nose_gear": "rollout_safety_only_no_airborne_pid_tuning",
            "reverse": "rollout_safety_only_no_airborne_pid_tuning",
        },
        "legacy_g011_evidence": {
            "namespace": "g011_three_group_pilot40_v3_engine_calibrated",
            "measured_outcome_count": int(legacy_summary.get("measured_outcome_count") or 0),
            "measured_pid_label_count": int(legacy_summary.get("measured_pid_label_count") or 0),
            "by_fault_group": legacy_summary.get("measured_labels_by_fault_group") or {},
            "not_counted_toward_tz_five_group_v1": True,
        },
        "invariants": [
            "ILS remains guidance; ILS/LOC/GS invalidity is excluded.",
            "Only nominal, engine, and stabilizer approach rows may use PID profiles.",
            "Gear uses shield-only handling; nose-gear and reverse are rollout-safety outcomes.",
            "Legacy G011 evidence can support profile provenance but never inflates the immutable five-group catalog count.",
        ],
    }


def render_markdown(status: dict[str, Any]) -> str:
    catalog = status["catalog"]
    labels = status["five_group_measured_labels"]
    legacy = status["legacy_g011_evidence"]
    lines = [
        "# Five-Group TZ Status",
        "",
        "The active contract contains five TZ groups. ILS is guidance only; ILS validity failure is excluded.",
        "",
        "## Immutable Catalog",
        "",
        "| Group | Planned rows | Five-group positive PID labels | Control treatment |",
        "| --- | ---: | ---: | --- |",
    ]
    treatments = {
        "gear": "Shield-only before touchdown",
        "stabilizer": "Frozen airborne PID profile candidate",
        "engine": "Frozen airborne PID profile candidate",
        "nose_gear": "Rollout-safety outcome only",
        "reverse": "Rollout-safety outcome only",
    }
    for group in GROUPS:
        lines.append(
            f"| {group} | {catalog['by_fault_group'][group]} | {labels['by_fault_group'][group]} | {treatments[group]} |"
        )
    lines.extend(
        [
            "",
            f"Five-group label set: `{labels['count']}` total, `{labels['nominal_count']}` nominal. "
            "A nominal label is baseline evidence and does not count as a fault-group label.",
            f"Catalog composition: `{catalog['nominal_rows']}` nominal rows and `{catalog['compound_rows']}` compound rows; "
            "per-group counts are coverage counts and are not intended to sum to the catalog total.",
            "",
            "## Frozen Airborne Profiles",
            "",
            "| Profile | Status |",
            "| --- | --- |",
        ]
    )
    for profile in status["frozen_airborne_profile_library"]:
        lines.append(f"| `{profile['profile']}` | {profile['status']} |")
    lines.extend(
        [
            "",
            "## Legacy Evidence Boundary",
            "",
            f"The earlier G011 three-group pilot dataset has `{legacy['measured_outcome_count']}` outcomes and "
            f"`{legacy['measured_pid_label_count']}` PID labels. It remains profile-provenance evidence for engine/stabilizer, "
            "but is not counted toward the immutable five-group catalog or its collection denominator.",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--catalog", type=Path, default=DEFAULT_CATALOG)
    parser.add_argument("--labels", type=Path, default=DEFAULT_LABELS)
    parser.add_argument("--legacy-summary", type=Path, default=DEFAULT_LEGACY_SUMMARY)
    parser.add_argument("--profile-manifest", type=Path, default=DEFAULT_PROFILE_MANIFEST)
    parser.add_argument("--out-json", type=Path, default=ROOT / "datasets" / "g006_tz_five_group_v1" / "status.json")
    parser.add_argument("--out-md", type=Path, default=ROOT / "docs" / "tz_five_group_status.md")
    args = parser.parse_args()
    status = build_status(
        _read_json(args.manifest),
        _read_json(args.catalog),
        _read_jsonl(args.labels),
        _read_json(args.legacy_summary),
        _read_json(args.profile_manifest),
    )
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_md.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(status, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    args.out_md.write_text(render_markdown(status) + "\n", encoding="utf-8")
    print(json.dumps(status, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
