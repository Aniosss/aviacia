from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "config" / "pid_profiles" / "ils_strict_v2_tuning_manifest.json"


def _path(value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate_manifest(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    errors: list[str] = []
    warnings: list[str] = []
    baseline = payload.get("baseline") if isinstance(payload.get("baseline"), dict) else {}
    baseline_config = _path(str(baseline.get("config") or ""))
    expected_hash = str(baseline.get("sha256") or "")
    if not baseline_config.is_file():
        errors.append(f"baseline config is missing: {baseline_config}")
    elif _sha256(baseline_config) != expected_hash:
        errors.append("baseline config hash does not match the frozen strict baseline")

    bounds = payload.get("tunable_bounds") if isinstance(payload.get("tunable_bounds"), dict) else {}
    profiles = payload.get("profiles") if isinstance(payload.get("profiles"), list) else []
    names: set[str] = set()
    checked_overrides = 0
    for index, profile in enumerate(profiles):
        if not isinstance(profile, dict):
            errors.append(f"profile #{index} is not an object")
            continue
        name = str(profile.get("name") or "")
        if not name or name in names:
            errors.append(f"profile #{index} has a missing or duplicate name")
        names.add(name)
        overrides = profile.get("overrides") if isinstance(profile.get("overrides"), dict) else {}
        for key, raw_value in overrides.items():
            checked_overrides += 1
            raw_bounds = bounds.get(key)
            if not isinstance(raw_bounds, list) or len(raw_bounds) != 2:
                errors.append(f"{name}: {key} is not an approved v2 tuning key")
                continue
            if not isinstance(raw_value, (int, float)) or isinstance(raw_value, bool) or not math.isfinite(float(raw_value)):
                errors.append(f"{name}: {key} must be finite")
                continue
            lower, upper = raw_bounds
            if not isinstance(lower, (int, float)) or not isinstance(upper, (int, float)) or float(lower) > float(upper):
                errors.append(f"invalid bounds for {key}")
                continue
            if not float(lower) <= float(raw_value) <= float(upper):
                errors.append(f"{name}: {key}={raw_value} is outside [{lower}, {upper}]")
    if not profiles:
        errors.append("manifest has no profiles")
    if not checked_overrides:
        warnings.append("manifest contains no candidate overrides")

    return {
        "ok": not errors,
        "manifest": str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path),
        "baseline_config": str(baseline_config.relative_to(ROOT) if baseline_config.is_relative_to(ROOT) else baseline_config),
        "profile_count": len(profiles),
        "checked_overrides": checked_overrides,
        "errors": errors,
        "warnings": warnings,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate bounded PID candidates against the frozen ILS strict baseline.")
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    args = parser.parse_args()
    report = validate_manifest(Path(args.manifest))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
