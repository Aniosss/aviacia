from __future__ import annotations

import argparse
import copy
import hashlib
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


SUITE_DIR = ROOT / "config" / "scenario_sets" / "xppython_06r_tz_acceptance_v1"
SUITE_PATH = SUITE_DIR / "suite.json"
MANIFEST_PATH = SUITE_DIR / "manifest.json"
REQUIRED_CASES = frozenset({"nominal", "gear", "stabilizer", "engine_asymmetry", "unseen"})
FROZEN_BASELINE_CONFIG = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"
FROZEN_BASELINE_CONFIG_RELATIVE = FROZEN_BASELINE_CONFIG.relative_to(ROOT).as_posix()
FROZEN_BASELINE_CONFIG_SHA256 = "ca38d20b4ba90c5cd88410da66efa762e14a8304c748bafecb527e6e606d0f6d"
CASE_SOURCES = (
    (
        "nominal",
        ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "clean_baseline.json",
        "xppython_06r_quality_v1_clean_baseline_0000",
        frozenset(),
    ),
    (
        "gear",
        ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "single_approach_faults.json",
        "xppython_06r_quality_v1_single_approach_faults_0039",
        frozenset({"gear_misconfig"}),
    ),
    (
        "stabilizer",
        ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "single_approach_faults.json",
        "xppython_06r_quality_v1_single_approach_faults_0037",
        frozenset({"stabilizer_bias"}),
    ),
    (
        "engine_asymmetry",
        ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "single_approach_faults.json",
        "xppython_06r_quality_v1_single_approach_faults_0042",
        frozenset({"engine_asymmetry"}),
    ),
    (
        "unseen",
        ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "holdout_unseen.json",
        "xppython_06r_quality_v1_holdout_unseen_0012",
        frozenset({"sensor_bias", "sensor_noise", "wind_gust"}),
    ),
)


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _find_scenario(path: Path, name: str) -> dict[str, Any]:
    payload = _load_json(path)
    items = payload if isinstance(payload, list) else [payload]
    for item in items:
        if isinstance(item, dict) and item.get("name") == name:
            return item
    raise ValueError(f"Scenario {name!r} not found in {path}")


def build_suite() -> list[dict[str, Any]]:
    suite: list[dict[str, Any]] = []
    for case, source_path, source_name, _expected_faults in CASE_SOURCES:
        scenario = copy.deepcopy(_find_scenario(source_path, source_name))
        scenario["name"] = f"tz_v1_{case}__{source_name}"
        scenario["tz_case"] = case
        scenario["validation_category"] = f"tz_{case}"
        scenario["source_scenario_name"] = source_name
        scenario["source_scenario_set"] = str(source_path.relative_to(ROOT))
        scenario["source_dataset_layer"] = scenario.get("dataset_layer")
        scenario["dataset_layer"] = "tz_acceptance_v1"
        suite.append(scenario)
    validate_suite(suite)
    return suite


def _faults_enabled(scenario: dict[str, Any]) -> set[str]:
    faults = scenario.get("faults")
    enabled = faults.get("enabled") if isinstance(faults, dict) else []
    return {str(item) for item in enabled} if isinstance(enabled, list) else set()


def validate_suite(suite: list[dict[str, Any]]) -> dict[str, Any]:
    cases = {str(item.get("tz_case")) for item in suite if isinstance(item, dict)}
    names = [str(item.get("name")) for item in suite if isinstance(item, dict)]
    errors: list[str] = []
    missing = sorted(REQUIRED_CASES - cases)
    extra = sorted(cases - REQUIRED_CASES)
    if missing:
        errors.append("missing_cases:" + ",".join(missing))
    if extra:
        errors.append("unexpected_cases:" + ",".join(extra))
    if len(names) != len(set(names)):
        errors.append("duplicate_scenario_names")
    by_case = {str(item.get("tz_case")): item for item in suite if isinstance(item, dict)}
    for case, _source_path, _source_name, expected_faults in CASE_SOURCES:
        scenario = by_case.get(case)
        if scenario is None:
            continue
        actual_faults = _faults_enabled(scenario)
        if not expected_faults.issubset(actual_faults):
            errors.append(f"{case}_fault_contract_mismatch")
        if case == "nominal" and actual_faults:
            errors.append("nominal_has_faults")
        if case == "unseen" and scenario.get("source_dataset_layer") != "holdout_unseen":
            errors.append("unseen_not_from_holdout")
    return {
        "ok": not errors,
        "required_cases": sorted(REQUIRED_CASES),
        "present_cases": sorted(cases),
        "scenario_count": len(suite),
        "errors": errors,
    }


def build_manifest(suite: list[dict[str, Any]]) -> dict[str, Any]:
    """Return the immutable baseline contract for the mandatory TZ suite."""
    return {
        "name": "xppython_06r_tz_acceptance_v1",
        "controller_config": FROZEN_BASELINE_CONFIG_RELATIVE,
        "controller_config_sha256": FROZEN_BASELINE_CONFIG_SHA256,
        "required_cases": sorted(REQUIRED_CASES),
        "scenario_count": len(suite),
        "scenario_names": [item["name"] for item in suite],
        "validation": validate_suite(suite),
    }


def validate_manifest(manifest: Any, suite: list[dict[str, Any]]) -> dict[str, Any]:
    """Fail closed when a TZ suite is detached from its frozen PID baseline."""
    errors: list[str] = []
    if not isinstance(manifest, dict):
        return {"ok": False, "errors": ["manifest_not_an_object"]}

    expected = build_manifest(suite)
    for key in ("name", "controller_config", "controller_config_sha256", "required_cases", "scenario_count", "scenario_names"):
        if manifest.get(key) != expected[key]:
            errors.append(f"manifest_{key}_mismatch")
    if not FROZEN_BASELINE_CONFIG.exists():
        errors.append("frozen_baseline_missing")
    elif _sha256(FROZEN_BASELINE_CONFIG) != FROZEN_BASELINE_CONFIG_SHA256:
        errors.append("frozen_baseline_sha256_mismatch")
    return {
        "ok": not errors,
        "errors": errors,
        "controller_config": FROZEN_BASELINE_CONFIG_RELATIVE,
        "controller_config_sha256": FROZEN_BASELINE_CONFIG_SHA256,
    }


def write_suite() -> dict[str, Any]:
    suite = build_suite()
    validation = validate_suite(suite)
    _write_json(SUITE_PATH, suite)
    _write_json(MANIFEST_PATH, build_manifest(suite))
    return {
        "ok": validation["ok"],
        "suite": validation,
        "manifest": validate_manifest(_load_json(MANIFEST_PATH), suite),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Build or validate the fixed mandatory TZ acceptance scenario suite.")
    parser.add_argument("--write", action="store_true", help="Regenerate suite.json and manifest.json from fixed source scenarios.")
    parser.add_argument("--suite", default=str(SUITE_PATH))
    parser.add_argument("--manifest", default=str(MANIFEST_PATH))
    parser.add_argument("--fail-on-invalid", action="store_true")
    args = parser.parse_args()
    if args.write:
        result = write_suite()
    else:
        payload = _load_json(Path(args.suite))
        if not isinstance(payload, list):
            raise SystemExit("Suite JSON must contain a list")
        suite_validation = validate_suite(payload)
        manifest_validation = validate_manifest(_load_json(Path(args.manifest)), payload)
        result = {
            "ok": suite_validation["ok"] and manifest_validation["ok"],
            "suite": suite_validation,
            "manifest": manifest_validation,
        }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.fail_on_invalid and not result["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
