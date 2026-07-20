from __future__ import annotations

from scripts.audit_tz_three_group_pilot40 import DATASET_ROOT, SCENARIO_ROOT, _read_json, _read_jsonl, build_audit


def _row(name: str, split: str, group: str, role: str = "pid_correction") -> dict[str, object]:
    return {
        "name": name,
        "random_seed": 1,
        "dataset_split": split,
        "fault_category": group,
        "fault_severity_level": "low",
        "supervision_role": role,
    }


def test_three_group_audit_rejects_incomplete_collection_without_expanding_scope() -> None:
    manifest = {
        "target_measured_labels": 40,
        "scope": {
            "fault_groups": ["gear", "stabilizer", "engine"],
            "excluded": ["nose-gear steering", "rollout thrust/reverse", "ILS validity failures"],
        },
    }
    catalog = [
        _row("gear", "train", "gear", "shield_safety_only"),
        _row("stabilizer", "validation", "stabilizer"),
        _row("engine", "test", "engine"),
    ]
    audit = build_audit(manifest, catalog, [], [], [], [])

    checks = {item["requirement"]: item["passed"] for item in audit["checks"]}
    assert audit["complete"] is False
    assert checks["Active scope is exactly gear, stabilizer, and engine"] is True
    assert checks["Rollout faults and ILS invalidity are excluded"] is True
    assert checks["Pilot40 has all required measured outcomes and no exhausted holdout"] is False


def test_default_audit_catalog_is_the_current_v13_lineage() -> None:
    assert SCENARIO_ROOT.name == "tz_three_group_pilot40_v13_fresh_holdout_replacements"


def test_current_v13_lineage_has_no_exhausted_replacement_rows() -> None:
    audit = build_audit(
        _read_json(SCENARIO_ROOT / "manifest.json"),
        _read_json(SCENARIO_ROOT / "all.json"),
        _read_jsonl(DATASET_ROOT / "measured_labels.jsonl"),
        _read_jsonl(DATASET_ROOT / "safety_outcomes.jsonl"),
        _read_jsonl(DATASET_ROOT / "coverage_outcomes.jsonl"),
        _read_jsonl(DATASET_ROOT / "non_admissions.jsonl"),
    )
    assert audit["plan"]["remaining_to_target"] == 4
    assert audit["plan"]["exhausted_non_admissions"] == []
