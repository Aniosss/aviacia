"""Materialize diagnostic-only candidate entries from the frozen G011 library."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LIBRARY = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "profile_library.current.json"


def build_manifest(library: dict[str, Any]) -> dict[str, Any]:
    profiles = []
    for profile in library.get("profiles", []):
        if profile.get("fault_group") not in {"nominal", "stabilizer_bias", "engine_asymmetry"}:
            continue
        profiles.append({
            "name": profile["profile_id"],
            "config": profile["config"],
            "diagnostic_only": True,
            "requires_reference_agreement": True,
            "library_status": profile["status"],
            "notes": "Frozen-library coverage only; result cannot create a PID-K training label or alter profile selection.",
        })
    if not profiles:
        raise ValueError("library has no approach profiles")
    return {
        "schema_version": 1,
        "purpose": "G011 frozen-profile coverage execution only.",
        "base_profile": profiles[0]["name"],
        "selection_contract": {"requires_reference_agreement": True, "coverage_only": True},
        "profiles": profiles,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile-library", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    library = json.loads(args.profile_library.read_text(encoding="utf-8"))
    manifest = build_manifest(library)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "profiles": [item["name"] for item in manifest["profiles"]]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
